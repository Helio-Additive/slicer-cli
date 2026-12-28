//! The pipeline that turns the layers of a print into the text of the G-code file (GCode.cpp:3827-4108).
//!
//! The C++ runs the steps as filters of a parallel pipeline, each of them serial and in order. Here one layer goes
//! through all of them before the next one is generated, which is the order a pipeline with one thread takes.

use super::gcode_class::{GCode, LayerResult, LayerToPrint};
use super::placeholder_parser_integration::ExportResult;
use super::process_layer::{labeled_id, PrintInstanceAt};
use crate::config_access::ConfigAccess;
use crate::gcode::cooling::{build_node_postproc, calculate_layer_slowdown, recaculate_layer_time, PostProcAdjustments};
use crate::gcode::smoothing::{OutwallCollection, SmoothCalculator};
use crate::gcode::tool_ordering::ToolOrdering;

/// The layers of one call of `process_layers` and which instances print on them.
pub(super) struct LayersToPrint<'l, 'a> {
    /// The z the tools of a layer are looked up with, and the layers of the objects at that z.
    pub layers: &'l [(f64, Vec<LayerToPrint<'a>>)],
    /// The order of the instances in a print by layer.
    pub ordering: Option<&'l [PrintInstanceAt]>,
    /// The instance that prints alone in a print by object.
    pub single_object_idx: Option<usize>,
}

impl LayersToPrint<'_, '_> {
    /// The label id of every instance in a print by layer (GCode.cpp:3839-3842). In a print by object the id of the
    /// one instance, once for every layer (GCode.cpp:3988-3990).
    fn object_label(&self, print: &crate::print::faithful::Print) -> Vec<i32> {
        match (self.ordering, self.single_object_idx) {
            (Some(ordering), _) => ordering.iter().map(|&at| labeled_id(print, at) as i32).collect(),
            (None, Some(instance)) => self
                .layers
                .iter()
                .filter_map(|(_, layers)| layers.first()?.original_object)
                .map(|object| labeled_id(print, (object, instance)) as i32)
                .collect(),
            (None, None) => Vec::new(),
        }
    }
}

impl<'a> GCode<'a> {
    /// GCode.cpp:3830-3968, 3973-4108 `void GCode::process_layers(...)`, of a print by layer and of one object
    /// instance.
    pub(super) fn process_layers(&mut self, tool_ordering: &ToolOrdering, to_print: &LayersToPrint<'_, 'a>) -> ExportResult<()> {
        let print = self.print();
        let object_label = to_print.object_label(print);
        let by_layer = to_print.ordering.is_some();
        let skip_early_end = by_layer && self._is_object_skip_early_end_enabled();
        if skip_early_end {
            self._precompute_object_last_layers(to_print.layers, &|object| {
                (0..print.m_objects[object].instances().len()).map(|instance| labeled_id(print, (object, instance))).collect()
            });
        }
        if self.m_spiral_vase.is_some() {
            let nozzle_diameter = self.m_config.float_at("nozzle_diameter", self.current_extruder_id()) as f32;
            let max_xy_smoothing =
                self.m_config.float_or_percent("spiral_mode_max_xy_smoothing").get_abs_value(nozzle_diameter as f64) as f32;
            if let Some(spiral_vase) = self.m_spiral_vase.as_mut() {
                spiral_vase.set_max_xy_smoothing(max_xy_smoothing);
            }
        }
        // The z smoothing needs the speeds of every layer before the first one is written.
        let smoothing = self.m_spiral_vase.is_none() && self.m_config.boolean("z_direction_outwall_speed_continuous");

        let mut editor = self.m_gcode_editer.take().ok_or("the G-code editor is missing")?;
        let mut kept: Vec<(LayerResult, Vec<PostProcAdjustments>)> = Vec::new();
        let mut smooth_calculator = SmoothCalculator::new(object_label.len() as i32);
        let count = to_print.layers.len();
        for (idx, (print_z, layers)) in to_print.layers.iter().enumerate() {
            let layer_tools = tool_ordering.tools_for_layer(*print_z);
            // GCode.cpp 3888, 4033. Gate EXPORT_LAYER_STATUS (`=0`: not told).
            if crate::faithful_gate("EXPORT_LAYER_STATUS") {
                let message = format!("Generating G-code: layer {}", idx + 1);
                print.base.base.set_status(80, &message, crate::print_base::SlicingStatus::DEFAULT, -1);
            }
            if by_layer && layer_tools.has_wipe_tower {
                if let Some(wipe_tower) = self.m_wipe_tower.as_mut() {
                    wipe_tower.next_layer();
                }
            }
            //BBS
            self.check_placeholder_parser_failed()?;
            let mut res = self.process_layer(
                layers,
                layer_tools,
                idx + 1 == count,
                to_print.ordering,
                tool_ordering.get_most_used_extruder() as i32,
                to_print.single_object_idx,
            )?;
            res.gcode_store_pos = idx;
            //BBS: the objects finishing on this layer are cleared before the next layer is generated and broadcasts the
            //updated list.
            if skip_early_end {
                self._mark_objects_finished(idx);
            }

            if let Some(spiral_mode) = self.m_spiral_vase.as_mut() {
                spiral_mode.enable(res.spiral_vase_enable);
                let last_layer = res.layer_id + 1 == count;
                let gcode = spiral_mode.process_layer(&res.gcode, last_layer);
                res = LayerResult::new(gcode, res.layer_id, res.spiral_vase_enable, res.cooling_buffer_flush, res.gcode_store_pos);
            }

            let mut adjustments: Vec<PostProcAdjustments> = Vec::new();
            res.gcode = editor.process_layer(
                std::mem::take(&mut res.gcode),
                &mut res.not_set_additional_fan,
                res.layer_id,
                &mut adjustments,
                &object_label,
                res.cooling_buffer_flush,
                false,
            );
            res.layer_time = calculate_layer_slowdown(&mut adjustments);

            if smoothing {
                let mut wall_collection: Vec<OutwallCollection> = Vec::new();
                build_node_postproc(&mut wall_collection, &object_label, &adjustments);
                // remove empty gcode layer caused by support independent layers
                if res.cooling_buffer_flush {
                    smooth_calculator.append_data_no_time(&wall_collection);
                    kept.push((res, adjustments));
                }
            } else {
                let text =
                    editor.write_layer_gcode(&res.gcode, res.not_set_additional_fan, res.layer_id, res.layer_time, &adjustments);
                self.file_write(&text);
            }
        }

        if smoothing {
            // GCode.cpp:3979-3993, of a print by layer only.
            let told = by_layer && crate::faithful_gate("EXPORT_LAYER_STATUS");
            let status = |percent, message| print.base.base.set_status(percent, message, crate::print_base::SlicingStatus::DEFAULT, -1);
            if told {
                status(85, "Smoothing z direction speed");
            }
            smooth_calculator.smooth_layer_speed();
            if told {
                status(90, "Exporting G-code");
            }
            // BBS: apply new feedrate of outwall and recalculate layer time
            for (layer_idx, (mut res, mut adjustments)) in kept.into_iter().enumerate() {
                if layer_idx > 0 {
                    res.layer_time = recaculate_layer_time(&mut smooth_calculator, layer_idx, &mut adjustments);
                }
                let text =
                    editor.write_layer_gcode(&res.gcode, res.not_set_additional_fan, res.layer_id, res.layer_time, &adjustments);
                self.file_write(&text);
            }
        }
        self.m_gcode_editer = Some(editor);
        Ok(())
    }
}
