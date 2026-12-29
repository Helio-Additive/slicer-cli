//! The export of a print to G-code (GCode.cpp:1576-1841, 1986-2204, 2478-3762).
//!
//! The text is kept in memory (`GCode::m_file`); the caller writes the file once the text is complete.

use super::gcode_class::{
    custom_gcode_sets_temperature, get_path_of_change_filament, update_print_estimated_stats,
    update_print_stats_and_format_filament_stats, GCode, LayerToPrint, WipeTowerIntegration,
};
use super::placeholder_parser_integration::{ExportResult, SetOption};
use super::process_layer::{instance_at, labeled_id, PrintInstanceAt};
use super::process_layers::LayersToPrint;
use super::thrown::Thrown;
use super::{get_nozzle_diameters_by_nozzle_id, get_nozzle_volume_types_by_nozzle_id, nozzle_id_for_gcode, LEGAL_AND_COMPLIANCE_NOTICE};
use crate::app_slice::ExportSlicingError;
use crate::bounding_box::BoundingBoxf;
use crate::calib::CalibMode;
use crate::config::{ConfigOption, ConfigOptionPoints, DynamicConfig};
use crate::config_access::ConfigAccess;
use crate::extrusion_entity::ExtrusionRole;
use crate::g_code_writer::{format_g, ostream_double, GCodeWriter, LiftType};
use crate::gcode::g_code_editor::GCodeEditor;
use crate::gcode::g_code_processor::{
    get_gcode_last_filament, reserved_tag, ETags, FilamentPrintableResult, GCodeProcessorResult, TimeProcessContext,
};
use crate::gcode::tool_ordering::{FilamentChangeMode, ToolOrdering};
use crate::geometry::{Point, Polygon, Vec2d, Vec3d};
use crate::layer::Layer;
use crate::libslic3r::{scaling_factor, EPSILON};
use crate::multi_nozzle_utils::{find_optimal_physical_assignment, FilamentChangeTimeParams, LayeredNozzleGroupResult};
use crate::print::faithful::{Print, PrintObject, PrintStatistics, PrintStep, StatisticsByExtruderCount};
use crate::print_config::config_def::{
    bed_type_to_gcode_string, collect_aux_fan_slots, get_bed_temp_1st_layer_key, get_bed_temp_key, DynamicPrintConfig,
};
use crate::print_config::enums::{BedTempFormula, BedType, PrimeVolumeMode, PrintSequence, PrinterStructure, TimelapseType};
use crate::print_config::GCodeFlavor;
use crate::shortest_path::ChainPrintObjectInstances;

/// `g_max_label_object` (Print.hpp): the most objects of a plate the firmware can skip.
const MAX_LABEL_OBJECT: u32 = 64;

/// What `Print::process` planned for the tools: `Print::tool_ordering()` with the custom G-codes assigned, or
/// `Print::sequential_print_data()`.
pub enum PlannedTools {
    ByLayer(ToolOrdering),
    ByObject {
        /// `print_instance_order`
        print_instance_order: Vec<PrintInstanceAt>,
        /// `print_object_order`
        print_object_order: Vec<usize>,
        /// `object_tool_ordering_map`, by the place of the object in `Print::objects()`.
        object_tool_ordering: Vec<ToolOrdering>,
    },
}

/// What an export leaves: the G-code, the result of its processor and what the C++ writes into the print.
pub struct Exported {
    pub gcode: String,
    pub result: GCodeProcessorResult,
    /// `GCodeProcessorResult::filament_printable_reuslt`
    pub filament_printable: FilamentPrintableResult,
    /// `Print::m_print_statistics`
    pub print_statistics: PrintStatistics,
    /// `Print::m_statistics_by_extruder_count`
    pub statistics_by_extruder_count: StatisticsByExtruderCount,
}

/// GCode.cpp 2202 (pin 7aff212): the text of the warning `PrintStateBase::SlicingInfillHighAccelNoise`.
const INFILL_HIGH_ACCEL_NOISE: &str = "When the infill pattern is 3D Honeycomb, Honeycomb, or Gyroid, the printer produces significant vibration and noise when printing at high acceleration. It is recommended to reduce the infill acceleration.";

/// The filaments the print starts with (GCode.cpp:2776-2863).
struct StartFilaments {
    initial_extruder_id: u32,
    //BBS: first non-support filament extruder
    initial_non_support_extruder_id: u32,
    first_filaments: Vec<i32>,
    first_non_support_filaments: Vec<i32>,
    max_additional_fan: f32,
    has_wipe_tower: bool,
}

const EMPTY_INITIAL_LAYER: &str =
    "The following object(s) have empty initial layer and can't be printed. Please cut the bottom or enable supports.";
const NOTHING_TO_PRINT: &str = "No object can be printed. Maybe too small";
const EMPTY_LAYER_HINT: &str = "Maybe parts of the object at these height are too thin, or the object has faulty mesh";

fn unscale(v: crate::Coord) -> f64 {
    v as f64 * scaling_factor()
}

fn scale_(v: f64) -> f64 {
    v / scaling_factor()
}

/// `BoundingBoxf(points)`.
fn extents(points: &[Vec2d]) -> BoundingBoxf {
    let mut bbox = BoundingBoxf::new();
    bbox.merge_points(points);
    bbox
}

/// A layer whose merged band starts at the bottom of the object (GCode.cpp:1612-1621, 1661-1672).
fn is_first_band_top(layer: &Layer) -> bool {
    layer.regions().iter().any(|region| {
        region.adaptive_merge_patches.iter().any(|patch| patch.group_top && patch.bottom_idx == 0 && !patch.area().is_empty())
    })
}

/// GCode.cpp:1576-1764 `std::vector<GCode::LayerToPrint> GCode::collect_layers_to_print(const PrintObject &object,
/// std::string *out_empty_layer_warning)`: the object's layers and support layers, paired by z.
fn collect_object_layers_to_print<'a>(
    print: &'a Print, object_idx: usize, out_empty_layer_warning: &mut String,
) -> ExportResult<Vec<LayerToPrint<'a>>> {
    let object: &'a PrintObject = &print.m_objects[object_idx];
    let (layers, support_layers) = (object.layers(), object.support_layers());
    let mut layers_to_print: Vec<LayerToPrint<'a>> = Vec::with_capacity(layers.len() + support_layers.len());
    let mut warning_ranges: Vec<(f64, f64)> = Vec::new();
    let config = object.config();

    // Layer height the support gaps are rounded to. A multi-diameter plate printing with a single diameter is
    // sliced at that nozzle's layer height, not the preset's, and its gaps were rounded to that height.
    let gap_layer_height = if print.single_diameter_layering_nozzle() > EPSILON {
        object.slicing_parameters().layer_height
    } else {
        config.float("layer_height")
    };

    // Pair the object layers with the support layers by z.
    let mut idx_object_layer = 0usize;
    let mut idx_support_layer = 0usize;
    let mut last_extrusion_layer: Option<usize> = None;
    // A planned first band intentionally leaves its physical layers empty until group_top.
    let mut initial_extrusion_validated = layers.iter().any(is_first_band_top);
    while idx_object_layer < layers.len() || idx_support_layer < support_layers.len() {
        let mut layer_to_print = LayerToPrint::new();
        let mut print_z_min = f64::MAX;
        if let Some(layer) = layers.get(idx_object_layer) {
            layer_to_print.object_layer = Some(layer);
            idx_object_layer += 1;
            print_z_min = print_z_min.min(layer.print_z);
        }
        if let Some(layer) = support_layers.get(idx_support_layer) {
            layer_to_print.support_layer = Some(layer);
            idx_support_layer += 1;
            print_z_min = print_z_min.min(layer.layer.print_z);
        }
        if layer_to_print.object_layer.is_some_and(|l| l.print_z > print_z_min + EPSILON) {
            layer_to_print.object_layer = None;
            idx_object_layer -= 1;
        }
        if layer_to_print.support_layer.is_some_and(|l| l.layer.print_z > print_z_min + EPSILON) {
            layer_to_print.support_layer = None;
            idx_support_layer -= 1;
        }
        layer_to_print.original_object = Some(object_idx);
        layers_to_print.push(layer_to_print);

        let object_has_extrusions = layer_to_print.object_layer.is_some_and(|l| l.has_extrusions());
        let support_has_extrusions = layer_to_print.support_layer.is_some_and(|l| l.has_extrusions());
        let has_extrusions = object_has_extrusions || support_has_extrusions;

        // A multi-diameter first band may move the object's first extrusion to its group top. Validate the
        // first actual extrusion instead of requiring the first physical object layer to emit on its own.
        if !initial_extrusion_validated && has_extrusions {
            let mut reaches_initial_substrate = support_has_extrusions;
            if let Some(layer) = layer_to_print.object_layer {
                let object_base_z = layers.first().map_or(0., |l| l.bottom_z());
                reaches_initial_substrate |=
                    is_first_band_top(layer) || layer.print_z - layer.effective_print_height() <= object_base_z + EPSILON;
            }
            if !reaches_initial_substrate {
                return Err(Thrown::slicing_error(EMPTY_INITIAL_LAYER));
            }
            initial_extrusion_validated = true;
        }

        // In case there are extrusions on this layer, check there is a layer to lay it on.
        // Allow empty support layers, as the support generator may produce no extrusions for non-empty support regions.
        if object_has_extrusions || layer_to_print.support_layer.is_some() {
            let round_up = |gap: f64| (gap / gap_layer_height).ceil() * gap_layer_height;
            let top = config.float("support_top_z_distance");
            let bottom = config.float("support_bottom_z_distance");
            // the actual support gap may be larger than the configured one due to rounding to layer height for organic
            // support, regardless of independent support layer height
            let top_cd = round_up(top);
            // GCode.cpp 1705 (pin 7aff212): `support_bottom_z_distance <= 0. ? top_cd : ...`; `== 0.` before.
            let bottom_unset = if crate::pin_7aff212!("GCODE") { bottom <= 0. } else { bottom == 0. };
            let bottom_cd = round_up(if bottom_unset { top } else { bottom });
            let mut extra_gap = if layer_to_print.support_layer.is_some() { bottom_cd } else { top_cd };

            // raft contact distance should not trigger any warning
            let last = last_extrusion_layer.map(|idx| &layers_to_print[idx]);
            if last.is_some_and(|l| l.support_layer.is_some()) {
                extra_gap = extra_gap.max(if top_cd == 0. { 0. } else { config.float("raft_contact_distance") });
            }
            // BBS multi-diameter adaptive layer height: use the Z span this printed layer actually covers.
            let span = match (layer_to_print.object_layer, layer_to_print.support_layer) {
                (Some(layer), _) => layer.effective_print_height(),
                (None, Some(layer)) => layer.effective_print_height(),
                (None, None) => 0.,
            };
            let last_print_z = last.map_or(0., |l| l.print_z());
            let maximal_print_z = last_print_z + span + extra_gap.max(0.);

            // The layers in between may be covered by the merged extrusion of a group-top layer above them, so a gap
            // made up exclusively of merged-out layers is not a real gap.
            let newest = layers_to_print.len() - 1;
            let merged_out_in_between = last_extrusion_layer.is_some_and(|last| {
                last + 2 <= newest
                    && layers_to_print[last + 1..newest].iter().all(|l| l.object_layer.is_some_and(|l| l.is_adaptive_merged_out()))
            });
            if has_extrusions && layer_to_print.print_z() > maximal_print_z + 2. * EPSILON && !merged_out_in_between {
                warning_ranges.push((last_print_z, layer_to_print.print_z()));
            }
        }
        // Remember last layer with extrusions.
        if has_extrusions {
            last_extrusion_layer = Some(layers_to_print.len() - 1);
        }
    }

    if !initial_extrusion_validated {
        return Err(Thrown::slicing_error(EMPTY_INITIAL_LAYER));
    }
    if !warning_ranges.is_empty() {
        for (from, to) in warning_ranges.iter().take(5) {
            *out_empty_layer_warning +=
                &format!("Object can't be printed for empty layer between {} and {}.\n", ostream_double(*from), ostream_double(*to));
        }
        *out_empty_layer_warning += &format!("Object: {}", object.model_object(print).name);
    }
    Ok(layers_to_print)
}

/// GCode.cpp:1766-1841 `GCode::collect_layers_to_print(const Print &print)`: prepare for non-sequential printing of
/// multiple objects. Support resp. object layers with nearly identical print_z will be printed for all objects at
/// once. Gives a list of <print_z, per object LayerToPrint> items. The warning about empty layers is the step's that
/// asks, `step` (`PrintStep`).
pub(crate) fn collect_layers_to_print<'a>(
    print: &'a Print, step: i32,
) -> ExportResult<Vec<(f64, Vec<LayerToPrint<'a>>)>> {
    // (print_z, object_idx, layer)
    let mut ordering: Vec<(f64, usize, LayerToPrint<'a>)> = Vec::new();
    let mut errors: Vec<String> = Vec::new();
    let mut warning = String::new();
    for object_idx in 0..print.objects().len() {
        let mut object_warning = String::new();
        match collect_object_layers_to_print(print, object_idx, &mut object_warning) {
            Ok(layers) => ordering.extend(layers.into_iter().map(|l| (l.print_z(), object_idx, l))),
            Err(e) => {
                // src/cli_plate_print.cpp:1196-1209 `slicing_errors_text`: a line for each object, with its name.
                let name = &print.m_objects[object_idx].model_object(print).name;
                errors.push(if name.is_empty() { e.message } else { format!("{name}: {}", e.message) });
                continue;
            }
        }
        if !object_warning.is_empty() {
            if !warning.is_empty() {
                warning.push('\n');
            }
            warning += &object_warning;
        }
    }
    if !errors.is_empty() {
        return Err(Thrown { kind: ExportSlicingError::SLICING_ERRORS, message: errors.join("\n") });
    }
    if !warning.is_empty() {
        print.m_step_warnings.add(crate::print_base::StepWarning {
            message: format!("{warning}\n{EMPTY_LAYER_HINT}"),
            message_type: crate::print_base::SlicingNotificationType::SlicingEmptyGcodeLayers,
            warning_level: crate::print_base::WarningLevel::Critical,
            step,
            object: None,
        });
    }

    ordering.sort_by(|l, r| l.0.total_cmp(&r.0));

    let mut layers_to_print: Vec<(f64, Vec<LayerToPrint<'a>>)> = Vec::new();
    // Merge numerically very close Z values.
    let mut i = 0;
    while i < ordering.len() {
        // Find the last layer with roughly the same print_z.
        let zmax = ordering[i].0 + EPSILON;
        let mut j = i + 1;
        while j < ordering.len() && ordering[j].0 <= zmax {
            j += 1;
        }
        // Assign an average print_z to the set of layers with nearly equal print_z.
        let mut merged = (0.5 * (ordering[i].0 + ordering[j - 1].0), vec![LayerToPrint::new(); print.objects().len()]);
        for (_, object_idx, layer) in &ordering[i..j] {
            merged.1[*object_idx] = *layer;
        }
        layers_to_print.push(merged);
        i = j;
    }
    Ok(layers_to_print)
}

/// The number of different z values (GCode.cpp:2512-2519, 2534-2541).
fn count_layers(mut zs: Vec<f64>) -> u32 {
    zs.sort_by(f64::total_cmp);
    zs.dedup();
    //BBS: merge numerically very close Z values.
    let close = zs.windows(2).filter(|pair| (pair[0] - pair[1]).abs() < EPSILON).count();
    (zs.len() - close) as u32
}

/// PrintBase.cpp:26-62 `void PrintBase::update_object_placeholders(DynamicConfig &config, const std::string
/// &default_ext) const`
fn update_object_placeholders(print: &Print, config: &mut DynamicConfig, default_ext: &str) {
    let mut input_file = String::new();
    let mut v_scale = Vec::new();
    let mut num_objects = 0;
    let mut num_instances = 0;
    for model_object in &print.m_model.objects {
        let mut printable = None;
        for model_instance in model_object.instances.iter().filter(|instance| instance.is_printable(model_object)) {
            printable = Some(model_instance);
            num_instances += 1;
        }
        if let Some(printable) = printable {
            num_objects += 1;
            let factor = printable.get_scaling_factor();
            let percent = |v: f64| crate::print_base::lexical_cast_double(v * 100.0);
            v_scale.push(format!("x:{}% y:{}% z:{}%", percent(factor.x), percent(factor.y), percent(factor.z)));
            if input_file.is_empty() {
                input_file = if model_object.name.is_empty() { model_object.input_file.clone() } else { model_object.name.clone() };
            }
        }
    }
    config.set_integer("num_objects", num_objects);
    config.set_integer("num_instances", num_instances);
    config.set_strings("scale", v_scale);
    if !input_file.is_empty() {
        // get basename with and without suffix
        let input_filename =
            std::path::Path::new(&input_file).file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        let input_filename_base = match input_filename.rfind('.') {
            Some(dot) => input_filename[..dot].to_owned(),
            None => input_filename,
        };
        config.set_string("input_filename", format!("{input_filename_base}{default_ext}"));
        config.set_string("input_filename_base", input_filename_base);
    }
}

impl<'a> GCode<'a> {
    /// GCode.cpp:7106-7117 `void GCode::GCodeOutputStream::write(const char *what)`: the text up to its first NUL, which
    /// goes to the file and through the processor.
    pub(super) fn file_write(&mut self, what: &str) {
        let what = what.split_once('\0').map_or(what, |(text, _)| text);
        self.m_file.push_str(what);
        self.m_processor.process_buffer(what);
    }

    /// GCode.cpp:7119-7123 `void GCode::GCodeOutputStream::writeln(const std::string &what)`
    pub(super) fn file_writeln(&mut self, what: &str) {
        if what.ends_with('\n') || what.is_empty() {
            self.file_write(what);
        } else {
            self.file_write(&format!("{what}\n"));
        }
    }

    /// GCode.cpp:2321-2363 `export_thumbnails_to_file`: the pictures as PNG files in base64.
    fn export_thumbnails_to_file(&mut self) {
        const MAX_ROW_LENGTH: usize = 78;
        const MZ_DEFAULT_LEVEL: u32 = 6;
        for data in std::mem::take(&mut self.m_thumbnails).iter().filter(|data| data.is_valid()) {
            let (width, height) = (data.width as usize, data.height as usize);
            let png = crate::miniz_extension::tdefl_write_image_to_png_file_in_memory_ex(&data.pixels, width, height, MZ_DEFAULT_LEVEL, true);
            let Some(encoded) = png.map(|png| crate::g_code::gcode_class::base64_encode(&png)) else { continue };
            self.file_write("; THUMBNAIL_BLOCK_START\n");
            self.file_write(&format!("; thumbnail begin {width}x{height} {}\n", encoded.len()));
            let mut rest = &encoded[..];
            while !rest.is_empty() {
                let (row, after) = rest.split_at(rest.len().min(MAX_ROW_LENGTH));
                self.file_write(&format!("; {row}\n"));
                rest = after;
            }
            self.file_write("; thumbnail end\n");
            self.file_write("; THUMBNAIL_BLOCK_END\n\n");
        }
    }

    /// The line of a reserved tag.
    fn file_write_tag(&mut self, tag: ETags, value: &str) {
        self.file_write(&format!(";{}{value}\n", reserved_tag(tag)));
    }

    /// GCode.cpp:1986-2189 `void GCode::do_export(Print *print, const char *path, GCodeProcessorResult *result,
    /// ThumbnailsGeneratorCallback thumbnail_cb)`, followed by the `export_layer_filaments` of `Print::export_gcode`.
    ///
    /// `settings` are the print's settings in the form the processor and the vase filter read. `m_thumbnails` holds what the
    /// callback draws.
    pub fn do_export(
        &mut self, print: &'a mut Print, settings: &crate::print_config::PrintConfig, tools: PlannedTools,
    ) -> ExportResult<Exported> {
        // OrcaSlicer: Orca's implementation for skipping object, for klipper firmware printer only (GCode.cpp:2757-2759).
        // It numbers the objects of the print, which nothing reads before the lines are written.
        let mut object_info = String::new();
        if print.config().boolean("exclude_object") && GCodeFlavor::Klipper as i32 == print.config().int("gcode_flavor") {
            let config = print.config().clone();
            self.apply_print_config(&config);
            object_info = self.set_object_info(print);
        }
        let print: &'a Print = print;

        self.m_print = Some(print);
        self.m_print_config = print.config().clone();
        self.m_curr_print_is_bbl_printer = Some(print.is_BBL_Printer());
        self.m_processor.set_is_bbl_printer(print.is_BBL_Printer());
        self.m_writer.set_is_bbl_printer(print.is_BBL_Printer());
        self.m_placeholder_parser_failed_templates.clear();
        self.m_file.clear();

        let mut exported = Exported {
            gcode: String::new(),
            result: GCodeProcessorResult::default(),
            filament_printable: FilamentPrintableResult::default(),
            print_statistics: PrintStatistics::default(),
            statistics_by_extruder_count: StatisticsByExtruderCount::default(),
        };
        self.m_has_high_accel_noise_infill = false;
        self._do_export(print, settings, tools, &object_info, &mut exported)?;
        self.check_placeholder_parser_failed()?;

        // Post-process the G-code to update time stamps.
        self.complete_result(print, &mut exported);
        self.m_processor.finalize(false);
        exported.gcode = self.post_process(print);

        let extruders = self.m_writer.extruders();
        update_print_estimated_stats(&self.m_processor, extruders, &mut exported.print_statistics);
        // check the print mass was within limit
        let machine_max_printed_mass = print.config().float("machine_max_printed_mass");
        if machine_max_printed_mass > EPSILON {
            let mut mass_on_bed_total = exported.print_statistics.total_weight;
            for (&id, volume) in &self.m_processor.result().print_statistics.flush_per_filament {
                // flushed weight will not be keeped on the hot bed, exclude it
                if let Some(extruder) = extruders.iter().find(|extruder| extruder.id() as usize == id) {
                    mass_on_bed_total = (-(volume * extruder.filament_density())).mul_add(0.001, mass_on_bed_total);
                }
            }
            if mass_on_bed_total > machine_max_printed_mass {
                self.m_processor.result_mut().gcode_check_result.error_code |= 1 << 11; // printed weight over limit
            }
        }

        exported.result = std::mem::take(self.m_processor.result_mut());
        //BBS: set enable_label_object
        exported.result.label_object_enabled = self.m_enable_label_object;
        exported.result.support_material_on_wipe_tower = print.support_material_on_wipe_tower();
        self.export_layer_filaments(&mut exported.result);
        // GCode.cpp 2199-2203 (pin 7aff212). Printers that handle hotends as extruders vibrate and get noisy on these
        // sparse infill patterns at high acceleration.
        if self.m_has_high_accel_noise_infill && print.config().boolean("handle_hotend_as_extruder") {
            print.m_step_warnings.add(crate::print_base::StepWarning {
                message: INFILL_HIGH_ACCEL_NOISE.to_owned(),
                message_type: crate::print_base::SlicingNotificationType::SlicingInfillHighAccelNoise,
                warning_level: crate::print_base::WarningLevel::NonCritical,
                step: crate::print::PrintStep::GCodeExport as i32,
                object: None,
            });
        }
        Ok(exported)
    }

    /// GCode.cpp:2077-2140: what the processor's result takes from the print before the processor is finalized.
    fn complete_result(&mut self, print: &Print, exported: &mut Exported) {
        // BBS: FIX: layers count error, while the last layer extrude is empty
        // spiral_vase_layer can't get right height
        let spiral_vase_layers = &mut self.m_processor.result_mut().spiral_vase_layers;
        while let Some(&(height, (_, last_move))) = spiral_vase_layers.last() {
            if height != f32::MAX {
                break;
            }
            //record last move, update prev layer move range
            spiral_vase_layers.pop();
            if let Some(previous) = spiral_vase_layers.last_mut() {
                previous.1 .1 = last_move;
            }
        }

        let is_i3 = self.m_config.int("printer_structure") == PrinterStructure::PsI3 as i32;
        let timelapse_type = self.m_config.int("timelapse_type");
        self.m_timelapse_warning_code = 0;
        if is_i3 && self.m_spiral_vase.is_some() {
            self.m_timelapse_warning_code += 1;
        }
        if is_i3 && print.config().int("print_sequence") == PrintSequence::ByObject as i32 {
            self.m_timelapse_warning_code += 1 << 1;
        }
        if timelapse_type == TimelapseType::TlSmooth as i32 && !self.m_config.boolean("enable_prime_tower") {
            self.m_timelapse_warning_code += 1 << 2;
        }
        let is_i3_traditional_timelapse = is_i3 && timelapse_type == TimelapseType::TlTraditional as i32;
        let has_generated_wipe_tower = print.has_wipe_tower() && !print.m_wipe_tower_data.tool_changes.is_empty();
        let support_traditional_timelapse =
            if is_i3_traditional_timelapse { has_generated_wipe_tower } else { self.m_support_traditional_timelapse };
        let activate_long_retraction_when_cut = self.m_writer.extruders().iter().any(|filament| {
            let id = filament.id() as usize;
            self.m_config.bool_at("long_retractions_when_cut", id) && self.m_config.float_at("retraction_distances_when_cut", id) > 0.
        });

        //BBS:check bed and filament compatible
        let curr_bed_type = self.curr_bed_type();
        let bed_temp_key = get_bed_temp_1st_layer_key(curr_bed_type);
        let conflict_filament: Vec<i32> = self
            .m_initial_layer_extruders
            .iter()
            .filter(|&&id| self.m_config.int_at(&bed_temp_key, id as usize) == 0)
            .map(|&id| id as i32)
            .collect();

        exported.filament_printable =
            FilamentPrintableResult::with_conflicts(conflict_filament, bed_type_to_gcode_string(curr_bed_type).to_string());
        let result = self.m_processor.result_mut();
        result.timelapse_warning_code = self.m_timelapse_warning_code;
        result.support_traditional_timelapse = support_traditional_timelapse;
        result.long_retraction_when_cut = activate_long_retraction_when_cut;

        // check gcode is valid in machine printabele area and multi_extruder printabele area
        if let Some(group) = print.get_layered_nozzle_group_result() {
            let pairs = |key: &str| -> Vec<(f64, f64)> { print.config().points(key).iter().map(|p| (p.x, p.y)).collect() };
            self.m_processor.check_multi_extruder_gcode_valid(
                print.config().floats("nozzle_diameter").len() as i32,
                &pairs("printable_area"),
                print.config().float("printable_height"),
                &pairs("wrapping_exclude_area"),
                &print.get_extruder_unprintable_polygons(),
                &print.get_extruder_printable_height(),
                &group,
                &print.get_physical_unprintable_filaments(&print.get_slice_used_filaments(false)),
            );
        }
    }

    /// The second half of `GCodeProcessor::finalize(true)` (GCodeProcessor.cpp:2831-2853): the text with the times, the
    /// header's numbers and the pre-heating lines.
    fn post_process(&mut self, print: &Print) -> String {
        let header_lines = self.m_processor.header_lines(self.m_writer.extruders());
        let gcode = std::mem::take(&mut self.m_file);
        let (group, moves) = self.m_processor.time_process_inputs();
        let time_processor = self.m_processor.time_processor();
        match group {
            Some(group) => {
                let mut context = TimeProcessContext::from_config(print.config(), group.clone());
                context.header_lines = header_lines;
                time_processor.post_process_with_context(&gcode, &moves, &context, true)
            }
            None => time_processor.post_process_first_pass(&gcode, None, &header_lines),
        }
    }

    fn curr_bed_type(&self) -> BedType {
        BedType::from_i32(self.m_config.int("curr_bed_type"))
    }

    /// The nozzle the filament prints on first (`group_result->get_first_nozzle_for_filament(id)->group_id`).
    fn first_nozzle_id(group_result: &LayeredNozzleGroupResult, filament_id: u32) -> i32 {
        group_result.get_first_nozzle_for_filament(filament_id as i32).map_or(0, |nozzle| nozzle.group_id)
    }

    /// GCode.cpp:2478-3667 `void GCode::_do_export(Print &print, GCodeOutputStream &file, ThumbnailsGeneratorCallback
    /// thumbnail_cb)`
    fn _do_export(
        &mut self, print: &'a Print, settings: &crate::print_config::PrintConfig, tools: PlannedTools, object_info: &str,
        exported: &mut Exported,
    ) -> ExportResult<()> {
        // GCode.cpp 2508-2511 (pin 7aff212): the nozzle diameter of every filament of a print with several nozzle
        // diameters, for the slow thin support layers of `_extrude`.
        self.m_multi_diameter_nozzles.clear();
        if crate::pin_7aff212!("GCODE") && print.uses_multiple_nozzle_diameters() {
            for filament in 0..print.config().floats("filament_diameter").len() {
                self.m_multi_diameter_nozzles.push(super::nozzle_diameter_for_filament(print.config(), filament as u32 + 1) as f64);
            }
        }
        let (offset_x, offset_y) = self.m_writer.get_xy_offset();
        self.m_timelapse_pos_picker.init(print, &Point::new(offset_x as crate::Coord, offset_y as crate::Coord));
        // init as filament map
        self.update_layer_related_config(0);

        // GCode.cpp:2193-2204 `DoExport::init_gcode_processor`
        let flavor = print.config().int("gcode_flavor");
        let is_marlin = flavor == GCodeFlavor::MarlinLegacy as i32 || flavor == GCodeFlavor::Marlin as i32;
        self.m_silent_time_estimator_enabled = is_marlin && print.config().boolean("silent_mode");
        self.m_processor.reset();
        if let Some(group) = print.get_nozzle_group_result() {
            self.m_processor.initialize_from_shared_context(group);
        }
        self.m_processor.apply_config(settings);
        self.m_processor.enable_stealth_time_estimator(self.m_silent_time_estimator_enabled);

        // resets analyzer's tracking data
        self.m_last_height = 0.;
        self.m_last_layer_z = 0.;
        self.m_max_layer_z = 0.;
        self.m_last_width = 0.;
        self.m_last_layer_accumulated_mass = 0.;

        // How many times will be change_layer() called?
        // change_layer() in turn increments the progress bar status.
        let layer_zs = |object: &PrintObject| -> Vec<f64> {
            object.layers().iter().map(|l| l.print_z).chain(object.support_layers().iter().map(|l| l.layer.print_z)).collect()
        };
        self.m_layer_count =
            if print.config().int("print_sequence") == PrintSequence::ByObject as i32 && print.objects().len() > 1 {
                // Add each of the object's layers separately.
                print.objects().iter().map(|object| object.instances().len() as u32 * count_layers(layer_zs(object))).sum()
            } else {
                // Print all objects with the same print_z together.
                count_layers(print.objects().iter().flat_map(layer_zs).collect())
            };

        self.m_enable_cooling_markers = true;
        self.m_is_ironing_fan_on = false;
        self.apply_print_config(print.config());
        for defaults in [print.default_object_config(), print.default_region_config()] {
            crate::config::ConfigBase::apply(&mut self.m_config, defaults, false).map_err(|e| format!("{e:?}"))?;
        }

        if print.config().boolean("spiral_mode") {
            let mut settings = settings.clone();
            settings.spiral_mode_smooth = crate::faithful_gate("SPIRAL_MODE_SMOOTH_READ") && print.config().boolean("spiral_mode_smooth");
            self.m_spiral_vase = Some(crate::gcode::spiral_vase::SpiralVase::new(&settings));
        }
        self.m_enable_extrusion_role_markers = false;

        self.write_header_block(print);
        self.write_config_block(print)?;
        if !print.is_BBL_Printer() {
            self.export_thumbnails_to_file();
        }

        let initial_layer_print_height = print.config().float("initial_layer_print_height");
        self.file_write("; EXECUTABLE_BLOCK_START\n");
        self.file_write(object_info);

        // adds tags for time estimators
        self.file_write_tag(ETags::FirstLineM73Placeholder, "");

        self.init_placeholder_parser(print);
        let start = self.find_start_filaments(print, &tools)?;
        let initial_extruder_id = start.initial_extruder_id;

        let mut editor = GCodeEditor::new(&self.m_config, &self.m_writer);
        editor.set_current_extruder(initial_extruder_id);
        self.m_gcode_editer = Some(editor);

        // Emit machine envelope limits for the Marlin firmware.
        let mut envelope = String::new();
        self.print_machine_envelope(&mut envelope, initial_extruder_id as i32);
        self.file_write(&envelope);

        // Set initial fan speed for the first layers.
        if print.config().int_at("close_fan_the_first_x_layers", initial_extruder_id as usize) != 0 {
            let part_fan_init = print.config().int_at("first_x_layer_part_fan_speed", initial_extruder_id as usize);
            let gcode = self.m_writer.set_fan(part_fan_init as u32);
            self.file_write(&gcode);
            self.close_additional_fans();
        }

        // Let the start-up script prime the 1st printing tool.
        let group_result = self.group_result().ok_or("the print has no nozzle grouping")?;
        let max_chamber_temp = self.set_start_placeholders(print, &start, &group_result)?;
        self.write_start_gcode(print, &start, &group_result, max_chamber_temp);

        // Set other general things.
        let preamble = self.preamble();
        self.file_write(&preamble);

        // Calculate wiping points if needed
        super::init_ooze_prevention(
            print.config().boolean("ooze_prevention"),
            print.config().boolean("single_extruder_multi_material"),
            &print.m_skirt,
            Point::new(0, 0),
            &print.extruders(false),
            print.config().ints("filament_map"),
            &print.config().points("extruder_offset").iter().map(|p| crate::geometry::PointF::new(p.x, p.y)).collect::<Vec<_>>(),
            &mut self.m_ooze_prevention,
        );

        // BBS: get path for change filament
        if self.m_writer.multiple_extruders {
            let boxes: Vec<(Vec3d, Vec3d)> = print
                .objects()
                .iter()
                .map(|object| {
                    let bbox = object.model_object(print).bounding_box();
                    (bbox.min, bbox.max)
                })
                .collect();
            let points =
                get_path_of_change_filament(print.config().points("start_end_points"), print.config().points("bed_exclude_area"), &boxes);
            if let Ok(points) = <[Vec2d; 3]>::try_from(points) {
                self.m_travel_points = points;
            }
        }

        // Set initial extruder only after custom start G-code.
        let gcode = self.set_extruder(initial_extruder_id, 0., false)?;
        self.file_write(&gcode);
        // BBS: set that indicates objs with brim
        self.m_objsWithBrim.extend(print.m_brimMap.iter().filter(|(_, brim)| !brim.entities.is_empty()).map(|(&object, _)| object));
        self.m_objSupportsWithBrim
            .extend(print.m_supportBrimMap.iter().filter(|(_, brim)| !brim.entities.is_empty()).map(|(&object, _)| object));
        if self.m_objsWithBrim.is_empty() && self.m_objSupportsWithBrim.is_empty() {
            self.m_brim_done = true;
        }

        let accelerations =
            |config: &DynamicPrintConfig, key: &str| -> Vec<u32> { config.floats(key).iter().map(|v| (v + 0.5).floor() as u32).collect() };
        self.m_writer.set_travel_acceleration(&accelerations(&self.m_config, "travel_acceleration"));
        self.m_writer.set_travel_short_acceleration(&accelerations(&self.m_config, "travel_short_distance_acceleration"));
        self.m_writer.set_first_layer_travel_acceleration(&accelerations(&self.m_config, "initial_layer_travel_acceleration"));

        // OrcaSlicer: calib
        let calibrates_pa_line = self.calib_mode(print) == CalibMode::PALine;
        if calibrates_pa_line {
            self.print_pressure_advance_lines(print, initial_extruder_id)?;
        } else if print.is_BBL_Printer() {
            // BBS: open spaghetti detector
            self.file_write("M981 S1 P20000 ;open spaghetti detector\n");
        }

        // The filament the last printed object started with, which the statistics keep.
        let mut last_initial_extruder_id = initial_extruder_id;
        match tools {
            // The lines are the whole print (GCode.cpp:3340-3389).
            _ if calibrates_pa_line => {}
            PlannedTools::ByObject { print_instance_order, object_tool_ordering, .. } => {
                self.print_objects_one_by_one(print, &print_instance_order, &object_tool_ordering, &mut last_initial_extruder_id, exported)?;
            }
            PlannedTools::ByLayer(tool_ordering) => {
                // Sort layers by Z.
                // All extrusion moves with the same top layer height are extruded uninterrupted.
                let layers_to_print = collect_layers_to_print(print, PrintStep::psGCodeExport as i32)?;
                // Prusa Multi-Material wipe tower.
                let tower = &print.m_wipe_tower_data;
                if let (true, false, Some(final_purge)) = (start.has_wipe_tower, layers_to_print.is_empty(), &tower.final_purge) {
                    let [origin_x, origin_y, origin_z] = print.get_plate_origin();
                    let mut wipe_tower = WipeTowerIntegration::new(
                        print.config(),
                        print.base.base.get_plate_index().max(0) as usize,
                        Vec3d::new(origin_x, origin_y, origin_z),
                        tower.priming.as_deref().unwrap_or_default(),
                        &tower.tool_changes,
                        final_purge,
                        &print.get_slice_used_filaments(false),
                    );
                    wipe_tower.set_wipe_tower_depth(print.get_wipe_tower_depth());
                    let (min, max) = print.get_wipe_tower_bbx();
                    wipe_tower.set_wipe_tower_bbx(&extents(&[Vec2d::new(min.0, min.1), Vec2d::new(max.0, max.1)]));
                    wipe_tower.set_rib_offset(print.get_rib_offset());
                    self.m_wipe_tower = Some(wipe_tower);
                    // BBS
                    let z = (initial_layer_print_height + self.m_writer.config().z_hop.get_at(initial_extruder_id as usize)).max(0.4);
                    let gcode = self.m_writer.travel_to_z(z, "Move to the first layer height");
                    self.file_write(&gcode);
                }

                // Order object instances using a nearest neighbor search.
                let ordering: Vec<PrintInstanceAt> =
                    print.chain_print_object_instances().into_iter().map(|instance| instance_at(print, instance)).collect();
                self.process_layers(
                    &tool_ordering,
                    &LayersToPrint { layers: &layers_to_print, ordering: Some(&ordering), single_object_idx: None },
                )?;
                self.keep_tool_ordering(&tool_ordering, exported);
                self.close_powerlost_recovery(print);
            }
        }

        self.write_end_gcode(print, &group_result, max_chamber_temp);

        // Get filament stats.
        let stats = update_print_stats_and_format_filament_stats(
            start.has_wipe_tower,
            &print.m_wipe_tower_data,
            self.m_writer.extruders(),
            &mut exported.print_statistics,
        );
        self.file_write(&stats);
        exported.print_statistics.initial_tool = last_initial_extruder_id;

        if self.m_config.boolean("support_air_filtration") {
            let complete_print_exhaust_fan_speed = self
                .m_writer
                .extruders()
                .iter()
                .map(|extruder| extruder.id() as usize)
                .filter(|&id| self.m_config.bool_at("activate_air_filtration", id))
                .map(|id| self.m_config.int_at("complete_print_exhaust_fan_speed", id).max(0))
                .max();
            if let Some(speed) = complete_print_exhaust_fan_speed {
                self.file_write(&GCodeWriter::set_exhaust_fan(speed, true));
            }
        }
        Ok(())
    }

    /// GCode.cpp:3340-3389: the pressure advance line test, which the engine draws itself in place of the objects.
    fn print_pressure_advance_lines(&mut self, print: &Print, initial_extruder_id: u32) -> ExportResult<()> {
        use crate::calib::CalibPressureAdvanceLine;
        let failed = |e: crate::Error| -> Thrown { e.to_string().into() };
        let (height_layer, test_line_width) = {
            let pa_test = CalibPressureAdvanceLine::new(self).map_err(failed)?;
            (pa_test.height_layer(), pa_test.line_width())
        };
        let (layer_height, line_width) = (height_layer as f32, test_line_width as f32);
        let mut gcode = String::from("; PA_LINE_CALIBRATION_START\n");
        gcode += &format!(";{}\n", reserved_tag(ETags::LayerChange));
        gcode += &format!("; Z_HEIGHT: {}\n", format_g(f64::from(layer_height), 6));
        gcode += &format!(";{}{}\n", reserved_tag(ETags::Height), format_g(f64::from(layer_height), 6));
        gcode += &format!(";{}{}\n", reserved_tag(ETags::Width), format_g(f64::from(line_width), 6));
        self.m_last_layer_z = layer_height;
        self.m_max_layer_z = self.m_max_layer_z.max(self.m_last_layer_z);
        self.m_last_height = layer_height;
        self.m_last_width = line_width;

        let outer_wall_acceleration = self.nozzle_float("outer_wall_acceleration");
        if self.nozzle_float("default_acceleration") > 0. && outer_wall_acceleration > 0. {
            self.m_writer.set_acceleration((outer_wall_acceleration + 0.5).floor() as u32);
        }
        if self.m_config.float("default_jerk") > 0. && !self.is_bbl_printer() {
            gcode += &self.m_writer.set_jerk_xy(self.m_config.float("outer_wall_jerk"));
        }

        let filament_id = self.m_writer.filament().map_or(0, |filament| filament.id());
        let bowden = self.is_bbl_printer() && {
            let ext_id = self.m_config.int_at("filament_map", filament_id as usize) - 1;
            let types = self.m_config.ints("extruder_type");
            usize::try_from(ext_id).ok().and_then(|id| types.get(id)) == Some(&(crate::extruder::ExtruderType::EtBowden as i32))
        };
        let filament_max_volumetric_speed = self.m_config.float_at("filament_max_volumetric_speed", initial_extruder_id as usize);
        let pattern_line = crate::flow::Flow::new(test_line_width, 0.2, self.m_config.float_at("nozzle_diameter", 0)).map_err(|e| failed(e.into()))?;
        let outer_wall_speed =
            print.default_region_config().float_at("outer_wall_speed", self.get_nozzle_config_index(filament_id as i32) as usize);
        let by_volume = filament_max_volumetric_speed / pattern_line.mm3_per_mm().map_err(|e| failed(e.into()))?;
        let fast_speed = if by_volume < outer_wall_speed { by_volume } else { outer_wall_speed }; // std::min
        let slow_speed = fast_speed / 4.;
        let Some(params) = print.m_calib_params.clone() else { return Ok(()) };
        let count = ((params.end - params.start) / params.step).ceil().round() as i32 + 1;
        let mut pa_test = CalibPressureAdvanceLine::new(self).map_err(failed)?;
        if bowden {
            pa_test.base.set_bbl_bowden_mode();
        }
        pa_test.set_speed(fast_speed, slow_speed);
        *pa_test.draw_numbers() = params.print_numbers;
        gcode += &pa_test.generate_test(params.start, params.step, count).map_err(failed)?;
        gcode += "; PA_LINE_CALIBRATION_END\n";
        self.file_write(&gcode);
        Ok(())
    }

    fn calib_mode(&self, print: &Print) -> CalibMode {
        print.m_calib_params.as_ref().map_or(CalibMode::None, |params| params.mode)
    }

    /// GCode.cpp:2566-2683: the header block.
    fn write_header_block(&mut self, print: &Print) {
        self.file_write("; HEADER_BLOCK_START\n");
        // Write information on the generator.
        self.file_write(&format!("; {}\n", crate::utils::header_slic3r_generated()));
        //BBS: total estimated printing time, total layer number, total filament used in mm, in cm3 and in g
        for tag in [
            ETags::EstimatedPrintingTimePlaceholder,
            ETags::TotalLayerNumberPlaceholder,
            ETags::UsedFilamentLengthPlaceholder,
            ETags::UsedFilamentVolumePlaceholder,
            ETags::UsedFilamentWeightPlaceholder,
        ] {
            self.file_write_tag(tag, "");
        }

        //BBS: judge whether support skipping, if yes, list all label_object_id with sorted order here
        self.m_label_objects_ids.clear();
        let instances = print.num_object_instances();
        //Don't support too many objects on one plate, skipping single object, skipping in cali mode
        self.m_enable_label_object =
            instances <= MAX_LABEL_OBJECT && instances > 1 && self.calib_mode(print) == CalibMode::None;
        if self.m_enable_label_object {
            let mut label_object_heights: Vec<(usize, f64)> = Vec::new();
            for (object_idx, object) in print.objects().iter().enumerate() {
                let object_max_height = object.layers().last().map_or(0., |layer| layer.print_z);
                for instance in 0..object.instances().len() {
                    label_object_heights.push((labeled_id(print, (object_idx, instance)), object_max_height));
                }
            }
            label_object_heights.sort_by_key(|&(id, _)| id);
            self.m_label_objects_ids = label_object_heights.iter().map(|&(id, _)| id).collect();

            let ids: Vec<String> = label_object_heights.iter().map(|(id, _)| id.to_string()).collect();
            self.file_writeln(&format!("; model label id: {}\n", ids.join(",")));
            let heights: Vec<String> = label_object_heights.iter().map(|(_, height)| format!("{height:.2}")).collect();
            self.file_writeln(&format!("; object max height: {}\n", heights.join(",")));
        }
        self._init_remaining_objects_bitmap();

        for key in ["filament_density", "filament_diameter"] {
            let values = self.m_config.member(key).serialize().unwrap_or_default();
            self.file_writeln(&format!("; {key}: {values}\n"));
        }
        let max_height_z =
            print.objects().iter().filter_map(|object| object.layers().last()).map(|layer| layer.print_z).fold(-1., f64::max);
        self.file_writeln(&format!("; max_z_height: {max_height_z:.2}\n"));

        let used_filaments: Vec<String> = print.get_slice_used_filaments(false).iter().map(|id| (id + 1).to_string()).collect();
        self.file_writeln(&format!("; filament: {}", used_filaments.join(",")));
        self.file_write("; support_material_on_wipe_tower: 0\n");
        self.file_write(LEGAL_AND_COMPLIANCE_NOTICE);
        self.file_write("; HEADER_BLOCK_END\n\n");
    }

    /// GCode.cpp:2685-2724: write global config at the beginning of gcode file because printer need these config
    /// information.
    fn write_config_block(&mut self, print: &Print) -> ExportResult<()> {
        self.file_write("; CONFIG_BLOCK_START\n");
        let mut print_cfg_temp = print.full_print_config().clone();

        //correct the flush_volumes_matrix with flush_multiplier values
        let is_fast = print.config().int("prime_volume_mode") == PrimeVolumeMode::PvmFast as i32;
        let flush_multiplier = print_cfg_temp.floats(if is_fast { "flush_multiplier_fast" } else { "flush_multiplier" }).to_vec();
        let mut flush_volumes_matrix = print_cfg_temp.floats("flush_volumes_matrix").to_vec();
        let filament_count = print_cfg_temp.strings("filament_colour").len();
        let heads_count = flush_multiplier.len();
        if filament_count * filament_count * heads_count == flush_volumes_matrix.len() {
            let matrix_value_count = filament_count * filament_count;
            for (matrix, multiplier) in flush_volumes_matrix.chunks_mut(matrix_value_count.max(1)).zip(&flush_multiplier) {
                for value in matrix {
                    *value *= multiplier;
                }
            }
            print_cfg_temp.set_floats("flush_volumes_matrix", flush_volumes_matrix);
        } else if filament_count != 1 && self.calib_mode(print) == CalibMode::None {
            return Err(Thrown::slicing_error("Flush volumes matrix do not match to the correct size!"));
        }
        print_cfg_temp.set_ints("filament_map_2", print.config().ints("filament_map_2").to_vec());

        let mut full_config = String::new();
        Self::append_full_config(&print_cfg_temp, &mut full_config);
        self.file_write(&full_config);
        self.file_write("; CONFIG_BLOCK_END\n\n");
        Ok(())
    }

    /// GCode.cpp:2764-2772: prepare the helper object for replacing placeholders in custom G-code and output filename.
    ///
    /// The C++ parser reads the keys it does not own from the print's full configuration; here they are its own, below
    /// the ones `Print::apply` set.
    fn init_placeholder_parser(&mut self, print: &Print) {
        let mut parser = crate::placeholder_parser::PlaceholderParser::new(None);
        parser.config_writable().operator_add_assign(&print.full_print_config().base);
        parser.config_writable().operator_add_assign_move(&mut print.base.base.m_placeholder_parser.config().clone());
        // PrintBase.hpp 387 `m_placeholder_parser(&m_full_print_config)`: a list without an index in a template takes the
        // value of the filament's extruder in this configuration's `filament_map` (PlaceholderParser.cpp 739-745).
        if crate::faithful_gate("PLACEHOLDER_EXTERNAL_CONFIG") {
            parser.keep_external_config(print.full_print_config().base.clone());
        }
        parser.update_timestamp();
        let seed =
            std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|time| time.as_nanos() as u32).unwrap_or(0);
        self.m_placeholder_parser_context =
            crate::placeholder_parser::ContextData { rng: crate::placeholder_parser::Mt19937::new(seed) };
        update_object_placeholders(print, parser.config_writable(), ".gcode");
        // A multi-diameter plate printing with a single diameter lays its first layer at that nozzle's height, the same on
        // every object. Custom G-code tells the first layer apart by comparing layer_z against initial_layer_print_height.
        if print.single_diameter_layering_nozzle() > EPSILON {
            parser.config_writable().set_float("initial_layer_print_height", print.skirt_first_layer_height());
        }
        self.m_placeholder_parser = parser;
    }

    /// GCode.cpp:2774-2863: get optimal tool ordering to minimize tool switches of a multi-exruder print. For a print
    /// by objects, find the 1st printing object.
    fn find_start_filaments(&mut self, print: &Print, tools: &PlannedTools) -> ExportResult<StartFilaments> {
        let config = print.config();
        let nozzles = config.floats("nozzle_diameter").len();
        let mut first_filaments = vec![-1; nozzles];
        let mut first_non_support_filaments = vec![-1; nozzles];
        let mut max_additional_fan = 0.0f32;
        let mut initial_extruder_id: Option<u32> = None;
        let mut non_support = u32::MAX;
        let mut has_wipe_tower = false;
        match tools {
            PlannedTools::ByObject { print_object_order, object_tool_ordering, .. } => {
                let mut find_first_non_support_filament = false;
                for &object in print_object_order {
                    let mut tool_ordering = object_tool_ordering[object].clone();
                    max_additional_fan = max_additional_fan.max(tool_ordering.cal_max_additional_fan(config));
                    if let (false, Some(first_extruder)) = (find_first_non_support_filament, tool_ordering.first_extruder()) {
                        initial_extruder_id.get_or_insert(first_extruder);
                        find_first_non_support_filament = tool_ordering.cal_non_support_filaments(
                            config,
                            &mut non_support,
                            &mut first_non_support_filaments,
                            &mut first_filaments,
                        );
                    }
                }
                if initial_extruder_id.is_none() {
                    // No object to print was found, cancel the G-code export.
                    return Err(Thrown::slicing_error(NOTHING_TO_PRINT));
                }
                // We don't allow switching of extruders per layer by Model::custom_gcode_per_print_z in sequential mode.
                // Use the extruder IDs collected from Regions.
                self.set_extruders(&print.extruders(false));
            }
            PlannedTools::ByLayer(tool_ordering) => {
                // Find tool ordering for all the objects at once, and the initial extruder ID.
                let mut tool_ordering = tool_ordering.clone();
                max_additional_fan = max_additional_fan.max(tool_ordering.cal_max_additional_fan(config));
                if tool_ordering.all_extruders().is_empty() {
                    // No object to print was found, cancel the G-code export.
                    return Err(Thrown::slicing_error(NOTHING_TO_PRINT));
                }
                has_wipe_tower = print.has_wipe_tower() && tool_ordering.has_wipe_tower();
                initial_extruder_id = tool_ordering.first_extruder();
                // BBS: try to find the non-support filament extruder if is multi color and initial_extruder is support filament
                if initial_extruder_id.is_some() {
                    tool_ordering.cal_non_support_filaments(
                        config,
                        &mut non_support,
                        &mut first_non_support_filaments,
                        &mut first_filaments,
                    );
                }
                // In non-sequential print, the printing extruders may have been modified by the extruder switches stored in
                // Model::custom_gcode_per_print_z. Therefore initialize the printing extruders from there.
                self.set_extruders(tool_ordering.all_extruders());
            }
        }
        let (initial_extruder_id, non_support) = match initial_extruder_id {
            Some(id) => (id, non_support),
            // Nothing to print!
            None => (0, 0),
        };
        Ok(StartFilaments {
            initial_extruder_id,
            //could not find non support filmanet, use fisrt print filament
            initial_non_support_extruder_id: if non_support == u32::MAX { initial_extruder_id } else { non_support },
            first_filaments,
            first_non_support_filaments,
            max_additional_fan,
            has_wipe_tower,
        })
    }

    /// GCode.cpp:2884-3182: the placeholders of the start G-code. Gives the highest chamber temperature of the printing
    /// filaments.
    fn set_start_placeholders(&mut self, print: &Print, start: &StartFilaments, group: &LayeredNozzleGroupResult) -> ExportResult<i32> {
        let initial = start.initial_extruder_id;
        let non_support = start.initial_non_support_extruder_id;
        let mut config = DynamicConfig::new();
        let m_config = &self.m_config;

        // match the filament to the physical extruder
        let match_physical_extruder_for_each_filament = |filaments: &[i32]| -> Vec<i32> {
            let mut physical = vec![0; filaments.len()];
            for (extruder_id, &filament) in filaments.iter().enumerate() {
                physical[m_config.int_at("physical_extruder_map", extruder_id) as usize] = filament;
            }
            physical
        };
        let hotend = |filament_id: u32| nozzle_id_for_gcode(group, Self::first_nozzle_id(group, filament_id));
        let first_filaments = match_physical_extruder_for_each_filament(&start.first_filaments);
        config.set_ints("first_tools", first_filaments.clone());
        config.set_ints("first_filaments", first_filaments);
        config.set_integer("initial_tool", initial as i32);
        config.set_integer("initial_extruder", initial as i32);
        //BBS
        let first_non_support_filaments = match_physical_extruder_for_each_filament(&start.first_non_support_filaments);
        let first_non_support_hotends =
            first_non_support_filaments.iter().map(|&id| if id < 0 { -1 } else { hotend(id as u32) }).collect();
        config.set_ints("first_non_support_tools", first_non_support_filaments.clone());
        config.set_ints("first_non_support_filaments", first_non_support_filaments);
        config.set_ints("first_non_support_hotend", first_non_support_hotends);
        config.set_integer("initial_no_support_tool", non_support as i32);
        config.set_integer("initial_no_support_extruder", non_support as i32);
        config.set_integer("initial_no_support_hotend", hotend(non_support));
        config.set_integer("current_extruder", initial as i32);
        config.set_integer("current_hotend", hotend(initial));
        config.set_integer("initial_filament_id", initial as i32);
        config.set_integer("initial_extruder_id", self.get_extruder_id(initial) as i32);
        config.set_integer("initial_nozzle_id", Self::first_nozzle_id(group, initial));
        config.set_integer("initial_no_support_filament_id", non_support as i32);
        config.set_integer("initial_no_support_extruder_id", self.get_extruder_id(non_support) as i32);
        config.set_integer("initial_no_support_nozzle_id", Self::first_nozzle_id(group, non_support));
        Self::set_nozzle_tables(&mut config, group);

        //set the key for compatibilty, scalar values for the initial extruder (variant-aware)
        let fi = self.get_filament_config_index(initial as i32);
        config.set_float("retraction_distance_when_cut", m_config.float_at("retraction_distances_when_cut", fi));
        config.set_bool("long_retraction_when_cut", m_config.bool_at("long_retractions_when_cut", fi));
        config.set_float("retraction_distance_when_ec", m_config.float_at("retraction_distances_when_ec", fi));
        config.set_bool("long_retraction_when_ec", m_config.bool_at("long_retractions_when_ec", fi));
        // retraction_distances_when_cut (array), flush_volumetric_speeds, flush_temperatures
        // are set by update_placeholder_parser_with_variant_params() with variant-aware remapping.
        for key in ["long_retractions_when_cut", "retraction_distances_when_ec", "long_retractions_when_ec"] {
            config.set_key_value(key, ConfigOption::clone(m_config.member(key)));
        }

        config.set_float("max_additional_fan", start.max_additional_fan as f64);
        //Set variable for total layer count so it can be used in custom gcode.
        config.set_integer("total_layer_count", self.m_layer_count as i32);
        // Useful for sequential prints.
        config.set_integer("current_object_idx", 0);
        // For the start / end G-code to do the priming and final filament pull in case there is no wipe tower provided.
        config.set_bool("has_wipe_tower", start.has_wipe_tower);
        // For the change_filament_gcode to Determine whether the current layer has a wipe tower
        config.set_bool("has_wipe_tower_this_layer", start.has_wipe_tower);
        config.set_integer("total_toolchanges", print.m_wipe_tower_data.number_of_toolchanges.max(0));
        self.set_first_layer_placeholders(print, &mut config);

        let extruder_ids: Vec<usize> = self.m_writer.extruders().iter().map(|extruder| extruder.id() as usize).collect();
        let max_chamber_temp = extruder_ids.iter().map(|&id| m_config.int_at("chamber_temperatures", id)).fold(0, i32::max);
        let min_temperature_vitrification =
            extruder_ids.iter().map(|&id| m_config.int_at("temperature_vitrification", id)).fold(i32::MAX, i32::min);
        let curr_bed_type = self.curr_bed_type();
        let first_layer_filaments = print.get_slice_used_filaments(true);
        let target_bed_temp = if m_config.int("bed_temperature_formula") == BedTempFormula::BtfHighestTemp as i32 {
            // GCode.cpp:4180-4189 `int GCode::get_highest_bed_temperature(const bool is_first_layer, const Print &print)`
            first_layer_filaments.iter().map(|&id| self.bed_temperature(id as i32, true, curr_bed_type)).fold(0, i32::max)
        } else {
            self.bed_temperature(initial as i32, true, curr_bed_type)
        };
        let first_bed_temp = m_config.ints(&get_bed_temp_1st_layer_key(curr_bed_type)).to_vec();
        config.set_bool("bbl_bed_temperature_gcode", false);
        config.set_ints("bed_temperature_initial_layer", first_bed_temp.clone());
        config.set_ints("bed_temperature", m_config.ints(&get_bed_temp_key(curr_bed_type)).to_vec());
        config.set_integer("bed_temperature_initial_layer_single", target_bed_temp);
        config.set_string("bed_temperature_initial_layer_vector", "");
        config.set_ints("chamber_temperature", vec![max_chamber_temp]);
        config.set_integer("overall_chamber_temperature", max_chamber_temp);
        config.set_bool("enable_high_low_temp_mix", true);
        config.set_integer("min_vitrification_temperature", min_temperature_vitrification);

        //support variables `first_layer_temperature` and `first_layer_bed_temperature`
        config.set_ints("first_layer_bed_temperature", first_bed_temp);
        config.set_key_value("first_layer_temperature", ConfigOption::clone(m_config.member("nozzle_temperature_initial_layer")));
        config.set_integer("max_print_height", m_config.float("printable_height") as i32);
        config.set_float("z_offset", 0.);
        config.set_string("plate_name", print.base.base.get_plate_name());
        let vendors = m_config.strings("filament_vendor");
        config.set_bool(
            "is_all_bbl_filament",
            print.get_slice_used_filaments(false).iter().all(|&id| vendors.get(id as usize).is_some_and(|v| v == "Bambu Lab")),
        );

        // point of nozzle heating. The C++ leaves it uninitialized without a tower.
        let stop_pos = if start.has_wipe_tower { self.wipe_tower_stop_position(print) } else { [0.0; 2] };
        config.set_float("wipe_tower_center_pos_x", stop_pos[0] as f64);
        config.set_float("wipe_tower_center_pos_y", stop_pos[1] as f64);
        config.set_bool("wipe_tower_center_pos_valid", start.has_wipe_tower);

        //add during_print_exhaust_fan_speed
        let exhaust = m_config.ints("during_print_exhaust_fan_speed").iter().map(|&item| (item as f64 / 100.0 * 255.) as i32).collect();
        config.set_ints("during_print_exhaust_fan_speed_num", exhaust);

        //BBS: calculate the volumetric speed of outer wall. Ignore pre-object setting and multi-filament, and just use the default setting
        let outer_wall_volumetric_speed = self.outer_wall_volumetric_speed(
            non_support as i32,
            self.get_extruder_id(non_support) as i32,
            self.get_filament_config_index(non_support as i32),
        )?;
        config.set_float("outer_wall_volumetric_speed", outer_wall_volumetric_speed as f64);
        let types = m_config.strings("filament_type");
        config.set_bool(
            "has_tpu_in_first_layer",
            first_layer_filaments.iter().any(|&id| types.get(id as usize).is_some_and(|t| t == "TPU")),
        );
        if self.calib_mode(print) == CalibMode::PALine {
            config.set_bool("scan_first_layer", false);
        }

        // hold chamber temp for flat print
        let area_sum = self.first_layer_area(print, start.has_wipe_tower);
        config.set_bool("hold_chamber_temp_for_flat_print", self.is_flat_print(print, area_sum));
        config.set_float("first_layer_area_sum", area_sum * 1e-10);

        self.m_placeholder_parser.config_writable().operator_add_assign_move(&mut config);
        // Sync variant-mapped params into placeholder_parser before processing start gcode
        self.update_placeholder_parser_with_variant_params();
        Ok(max_chamber_temp)
    }

    /// GCode.cpp:2957-3042: the bed and where the first layer prints.
    fn set_first_layer_placeholders(&self, print: &Print, config: &mut DynamicConfig) {
        let (offset_x, offset_y) = self.m_writer.get_xy_offset();
        let plate_offset = Vec2d::new(offset_x as f64, offset_y as f64);
        let bed = extents(print.config().points("printable_area"));
        config.set_floats("print_bed_min", vec![bed.min.x - plate_offset.x, bed.min.y - plate_offset.y]);
        config.set_floats("print_bed_max", vec![bed.max.x - plate_offset.x, bed.max.y - plate_offset.y]);
        config.set_floats("print_bed_size", vec![bed.max.x - bed.min.x, bed.max.y - bed.min.y]);

        // Convex hull of the 1st layer extrusions, for bed leveling and placing the initial purge line.
        // It encompasses the object extrusions, support extrusions, skirt, brim, wipe tower.
        // It does NOT encompass user extrusions generated by custom G-code,
        // therefore it does NOT encompass the initial purge line.
        // It does NOT encompass MMU/MMU2 starting (wipe) areas.
        let hull = &print.m_first_layer_convex_hull;
        // GCode.cpp:3010-3026: the lines of the pressure advance test may lie anywhere on the bed.
        let whole_bed = self.calib_mode(print) == CalibMode::PALine;
        let points: Vec<Vec2d> = if whole_bed {
            print.config().points("printable_area").iter().map(|p| Vec2d::new(p.x, p.y)).collect()
        } else {
            hull.points.iter().map(|p| Vec2d::new(unscale(p.x), unscale(p.y))).collect()
        };
        config.set_key_value("first_layer_print_convex_hull", Box::new(ConfigOptionPoints::from_values(points)));
        let (min, max, from) = if whole_bed {
            ((bed.min.x, bed.min.y), (bed.max.x, bed.max.y), Vec2d::new(0., 0.))
        } else {
            let bbox = self.first_layer_projection(print);
            ((bbox.min.x, bbox.min.y), (bbox.max.x, bbox.max.y), plate_offset)
        };
        config.set_floats("first_layer_print_min", vec![min.0 - from.x, min.1 - from.y]);
        config.set_floats("first_layer_print_max", vec![max.0 - from.x, max.1 - from.y]);
        config.set_floats("first_layer_print_size", vec![max.0 - min.0, max.1 - min.1]);

        // BBS:deal with head wrap detect
        // use first layer convex_hull union with each object's bbox to check whether in head detect zone
        let mut object_projections: Vec<Polygon> = Vec::new();
        for instance in print.objects().iter().flat_map(|object| object.instances()) {
            let bbox = instance.get_bounding_box(print);
            let coord = |v: f64| scale_(v) as crate::Coord;
            let (min, max) = (Point::new(coord(bbox.min.x), coord(bbox.min.y)), Point::new(coord(bbox.max.x), coord(bbox.max.y)));
            object_projections.push(Polygon::from_points(vec![min, Point::new(max.x, min.y), max, Point::new(min.x, max.y)]));
        }
        object_projections.push(hull.clone());
        let zone: Vec<Point> = print
            .config()
            .points("head_wrap_detect_zone")
            .iter()
            .map(|p| {
                Point::new(
                    scale_(p.x) as crate::Coord + scale_(plate_offset.x) as crate::Coord,
                    scale_(p.y) as crate::Coord + scale_(plate_offset.y) as crate::Coord,
                )
            })
            .collect();
        config.set_bool("in_head_wrap_detect_zone", {
            use crate::clipper_utils::cpp::{IntersectionPl, Union_};
            let project_polys = object_projections.as_slice().union_(());
            !project_polys.as_slice().intersection_pl([Polygon::from_points(zone)].as_slice()).is_empty()
        });

        let max_print_z = print.objects().iter().flat_map(|object| object.layers()).map(|layer| layer.print_z).fold(0., f64::max);
        config.set_integer("max_print_z", max_print_z.ceil() as i32);

        // get center without wipe tower
        let mut bbox_wo_wt = BoundingBoxf::new(); // bounding box without wipe tower
        for object in print.objects() {
            let (mut area, mut layer_height, mut name) = (0.0f32, 0.0f32, String::new());
            let bbox = object.get_first_layer_bbox(print, &mut area, &mut layer_height, &mut name);
            if bbox.is_defined() {
                bbox_wo_wt.merge_point(Vec2d::new(unscale(bbox.min.x), unscale(bbox.min.y)));
                bbox_wo_wt.merge_point(Vec2d::new(unscale(bbox.max.x), unscale(bbox.max.y)));
            }
        }
        let center = bbox_wo_wt.center();
        config.set_floats("first_layer_center_no_wipe_tower", vec![center.x, center.y]);
    }

    /// GCode.cpp:3090-3105: where the nozzle waits beside the tower, inside the area every extruder reaches.
    fn wipe_tower_stop_position(&self, print: &Print) -> [f32; 2] {
        let pos = print.get_fake_wipe_tower().pos;
        let ((min_x, min_y), (max_x, max_y)) = print.m_wipe_tower_data.bbx;
        let (min_x, max_x) = (min_x + pos[0] as f64, max_x + pos[0] as f64);
        let (min_y, max_y) = (min_y + pos[1] as f64, max_y + pos[1] as f64);
        let (center_x, center_y) = ((min_x + max_x) / 2., (min_y + max_y) / 2.);
        let printer_bed_mid_x = extents(self.m_config.points("printable_area")).center().x as f32;
        let mut x = if center_x < printer_bed_mid_x as f64 { (max_x + 2.) as f32 } else { (min_x - 2.) as f32 };

        let shared = print.get_extruder_shared_printable_polygon();
        let xs = || shared.iter().flat_map(|polygon| &polygon.points).map(|point| point.x);
        let printer_min = unscale(xs().min().unwrap_or(0));
        let printer_max = unscale(xs().max().unwrap_or(0));
        if (x as f64) < printer_min {
            x = printer_min as f32;
        }
        if x as f64 > printer_max {
            x = printer_max as f32;
        }
        [x, center_y as f32]
    }

    /// The height of the first layer. A multi-diameter plate printing with a single diameter lays its first layer at
    /// that nozzle's height, the same on every object, not at the configured one (GCode.cpp:3130-3133).
    fn first_layer_height(print: &Print) -> f64 {
        if print.single_diameter_layering_nozzle() > EPSILON {
            print.skirt_first_layer_height()
        } else {
            print.config().float("initial_layer_print_height")
        }
    }

    /// GCode.cpp:3143-3174: the scaled area of what touches the plate.
    fn first_layer_area(&self, print: &Print, has_wipe_tower: bool) -> f64 {
        let first_layer_height = Self::first_layer_height(print);
        let mut area_sum = 0.;
        for (object_idx, object) in print.objects().iter().enumerate() {
            // object area
            if let Some(layer) = object.layers().first().filter(|layer| layer.print_z < first_layer_height + EPSILON) {
                for expolygon in &layer.lslices {
                    area_sum += expolygon.area();
                }
            }
            // suport area
            if let Some(layer) = object.support_layers().first().filter(|layer| layer.layer.print_z < first_layer_height + EPSILON) {
                for expolygon in &layer.support_islands {
                    area_sum += expolygon.area();
                }
            }
            // brim area
            if let Some(brim) = print.m_brimMap.get(&object_idx) {
                let mut covered: Vec<Polygon> = Vec::new();
                brim.polygons_covered_by_spacing(&mut covered, 0.);
                for polygon in &covered {
                    area_sum += polygon.area();
                }
            }
        }
        // wipe tower area
        if has_wipe_tower {
            area_sum += print.m_wipe_tower_data.wipe_tower_mesh_data.as_ref().map_or(0., |mesh| mesh.bottom.area());
        }
        area_sum
    }

    /// GCode.cpp:3134-3142, 3175: a print of one layer that covers much of the plate.
    fn is_flat_print(&self, print: &Print, area_sum: f64) -> bool {
        // thresholds in mm^2 and mm as units
        let mut print_area_sum_threshold = 40000.0;
        let bed = extents(self.m_config.points("printable_area"));
        let (size_x, size_y) = (bed.max.x - bed.min.x, bed.max.y - bed.min.y);
        if size_x > 260. && size_y > 260. {
            let length_threshold = size_x.max(size_y) - 70.;
            print_area_sum_threshold = length_threshold * length_threshold;
        }
        let max_height =
            print.objects().iter().filter_map(|object| object.layers().last()).map(|layer| layer.print_z).fold(-1., f64::max);
        max_height > 0.
            && max_height < Self::first_layer_height(print) + EPSILON
            && area_sum > print_area_sum_threshold * 1.0e10 - 1.
    }

    /// GCode.cpp:3184-3252: the start G-code of the machine and of the first filament, with the temperatures it does not
    /// set itself.
    fn write_start_gcode(&mut self, print: &Print, start: &StartFilaments, group: &LayeredNozzleGroupResult, max_chamber_temp: i32) {
        let initial = start.initial_extruder_id;
        let non_support = start.initial_non_support_extruder_id;
        let machine_start_gcode =
            self.placeholder_parser_process("machine_start_gcode", print.config().string("machine_start_gcode"), initial, None);
        if print.config().int("gcode_flavor") != GCodeFlavor::Klipper as i32 {
            // Set bed temperature if the start G-code does not contain any bed temp control G-codes.
            self.write_first_layer_bed_temperature(print, &machine_start_gcode, initial, true);
            // Set extruder(s) temperature before and after start G-code.
            self.write_first_layer_extruder_temperatures(print, &machine_start_gcode, initial, false);
        }

        // BBS: chamber temp control for 3rd printers
        if !self.is_bbl_printer() && print.config().boolean("support_chamber_temp_control") && max_chamber_temp > 0 {
            let mut temp_out = 0;
            if !custom_gcode_sets_temperature(&machine_start_gcode, 141, 191, false, &mut temp_out) {
                let gcode = self.m_writer.set_chamber_temperature(max_chamber_temp, true);
                self.file_write(&gcode);
            }
        }

        // adds tag for processor
        self.file_write_tag(ETags::Role, crate::extrusion_entity::role_to_string(ExtrusionRole::Custom));
        // Write the custom start G-code
        self.file_writeln(&machine_start_gcode);
        //BBS: mark machine start gcode
        self.file_write_tag(ETags::MachineStartGCodeEnd, "");

        //BBS: tell the firmware which objects this print starts with, so it can compare against
        //the user's skip list later on. No M624 has been written yet, so this is outside any object block.
        if self._is_object_skip_early_end_enabled() {
            self.file_write(&self._remaining_objects_gcode());
        }

        //BBS: gcode writer doesn't know where the real position of extruder is after inserting custom gcode
        self.m_writer.set_current_position_clear(false);
        self.m_start_gcode_filament = get_gcode_last_filament(&machine_start_gcode);

        self.m_writer.init_extruder(non_support, 0);
        // Record the initial filament as the first entry in the change sequence
        self.m_filament_change_sequence = vec![non_support];
        self.m_nozzle_change_sequence = vec![Self::first_nozzle_id(group, non_support) as u32];
        // add the missing filament start gcode in machine start gcode
        let mut config = DynamicConfig::new();
        config.set_integer("filament_extruder_id", non_support as i32);
        config.set_integer("current_filament_id", non_support as i32);
        config.set_integer("current_extruder_id", self.get_extruder_id(non_support) as i32);
        config.set_integer("current_nozzle_id", Self::first_nozzle_id(group, non_support));
        Self::set_nozzle_tables(&mut config, group);
        config.set_integer("layer_num", self.m_layer_index);
        let filament_start_gcode = print.config().strings("filament_start_gcode").get(non_support as usize).cloned().unwrap_or_default();
        let gcode = self.placeholder_parser_process("filament_start_gcode", &filament_start_gcode, non_support, Some(&config));
        self.file_writeln(&gcode);
        // mark the first filament used in print
        let initial_nozzle_id = nozzle_id_for_gcode(group, Self::first_nozzle_id(group, initial));
        self.file_write(&format!(";VT{initial} H{initial_nozzle_id}\n"));

        self.write_first_layer_extruder_temperatures(print, &machine_start_gcode, initial, true);

        if self.m_config.boolean("support_air_filtration") && self.m_config.bool_at("activate_air_filtration", initial as usize) {
            let speed = self.m_config.int_at("during_print_exhaust_fan_speed", initial as usize);
            self.file_write(&GCodeWriter::set_exhaust_fan(speed, true));
        }
    }

    fn write_first_layer_bed_temperature(&mut self, print: &Print, gcode: &str, filament: u32, wait: bool) {
        let mut text = String::new();
        self._print_first_layer_bed_temperature(&mut text, &print.get_slice_used_filaments(true), gcode, filament, wait);
        self.file_write(&text);
    }

    fn write_first_layer_extruder_temperatures(&mut self, print: &Print, gcode: &str, filament: u32, wait: bool) {
        let mut text = String::new();
        self._print_first_layer_extruder_temperatures(&mut text, &print.extruders(false), gcode, filament, wait);
        self.file_write(&text);
    }

    /// Every additional fan off (GCode.cpp:2879-2881, 3585-3587).
    fn close_additional_fans(&mut self) {
        if self.m_config.boolean("auxiliary_fan") {
            for slot in collect_aux_fan_slots(&self.m_config) {
                self.file_write(&GCodeWriter::set_additional_fan(slot.gcode_index, 0));
            }
        }
    }

    /// GCode.cpp:3366-3476: the objects one after the other, each with the layers of one instance.
    fn print_objects_one_by_one(
        &mut self, print: &'a Print, print_instance_order: &[PrintInstanceAt], object_tool_ordering: &[ToolOrdering],
        initial_extruder_id: &mut u32, exported: &mut Exported,
    ) -> ExportResult<()> {
        let mut prev_object = None;
        let mut finished_objects = 0;
        for &at in print_instance_order {
            let (object_idx, instance_idx) = at;
            let object = &print.m_objects[object_idx];
            let tool_ordering = &object_tool_ordering[object_idx];
            if prev_object == Some(object_idx) {
                continue;
            }
            let Some(new_extruder_id) = tool_ordering.first_extruder() else {
                // Skip this object.
                continue;
            };
            *initial_extruder_id = new_extruder_id;
            let shift = object.instances()[instance_idx].shift;
            self.set_origin(&Vec2d::new(unscale(shift.x), unscale(shift.y)));

            if finished_objects > 0 {
                self.move_to_next_object(print, at, new_extruder_id, finished_objects)?;
            }
            // Reset the cooling buffer internal state (the current position, feed rate, accelerations).
            let position = self.m_writer.get_position();
            if let Some(editor) = self.m_gcode_editer.as_mut() {
                editor.reset(&position);
                editor.set_current_extruder(new_extruder_id);
            }
            // Process all layers of a single object instance (sequential mode).
            self.m_printed_objects.push(object_idx);
            let mut empty_layer_warning = String::new();
            let layers: Vec<(f64, Vec<LayerToPrint<'a>>)> =
                collect_object_layers_to_print(print, object_idx, &mut empty_layer_warning)?
                    .into_iter()
                    .map(|layer| (layer.print_z(), vec![layer]))
                    .collect();
            self.process_layers(tool_ordering, &LayersToPrint { layers: &layers, ordering: None, single_object_idx: Some(instance_idx) })?;

            //BBS: this instance is done. Unlike the by-layer path there is no following
            //change_layer() to flush the pending M625 for us, so flush it here before broadcasting.
            if self._is_object_skip_early_end_enabled() {
                let mut skip_gcode = String::new();
                self.m_writer.add_object_change_labels(&mut skip_gcode);
                self._clear_remaining_object(labeled_id(print, at));
                skip_gcode += &self._remaining_objects_gcode();
                self.file_write(&skip_gcode);
            }
            self.keep_tool_ordering(tool_ordering, exported);
            self.close_powerlost_recovery(print);
            finished_objects += 1;
            // Flag indicating whether the nozzle temperature changes from 1st to 2nd layer were performed.
            // Reset it when starting another object from 1st layer.
            self.m_second_layer_things_done = false;
            self.m_bed_temp_transition_done = false;
            // GCode.cpp 3503 (pin 7aff212)
            self.m_nozzle_temp_transition_done.clear();
            prev_object = Some(object_idx);
        }
        Ok(())
    }

    /// GCode.cpp:3389-3425: move to the origin position for the copy we're going to print. This happens before Z goes
    /// down to layer 0 again, so that no collision happens hopefully.
    fn move_to_next_object(&mut self, print: &Print, at: PrintInstanceAt, filament: u32, finished_objects: i32) -> ExportResult<()> {
        self.m_enable_cooling_markers = false; // we're not filtering these moves through GCodeEditor
        self.m_avoid_crossing_perimeters.use_external_mp_once();
        // BBS. change tool before moving to origin point.
        if self.m_writer.need_toolchange(filament) {
            // A multi-diameter plate printing with a single diameter lays its first layer at that nozzle's height.
            let initial_layer_print_height = if print.single_diameter_layering_nozzle() > EPSILON {
                print.m_objects[at.0].slicing_parameters().first_print_layer_height
            } else {
                print.config().float("initial_layer_print_height")
            };
            if self.m_enable_label_object && print.config().boolean("support_object_skip_flush") {
                self.m_filament_instances_code = self._encode_label_ids_to_base64(&[labeled_id(print, at)])?;
            }
            let gcode = self.set_extruder(filament, initial_layer_print_height, true)?;
            self.file_write(&gcode);
        } else {
            let gcode = self.retract(false, false, LiftType::SpiralLift, false, false);
            self.file_write(&gcode);
        }
        let z = self.m_max_layer_z as f64 + self.m_writer.config().z_hop.get_at(filament as usize);
        let gcode = self.m_writer.travel_to_z(z, "");
        self.file_write(&gcode);
        let gcode = self.travel_to(&Point::new(0, 0), ExtrusionRole::None, "move to origin position for next object", f64::MAX);
        self.file_write(&gcode);
        self.m_enable_cooling_markers = true;
        // Disable motion planner when traveling to first object point.
        self.m_avoid_crossing_perimeters.disable_once();
        // Ff we are printing the bottom layer of an object, and we have already finished
        // another one, set first layer temperatures. This happens before the Z move
        // is triggered, so machine has more time to reach such temperatures.
        self.m_placeholder_parser.set("current_object_idx", finished_objects);
        let gcode = self.placeholder_parser_process(
            "printing_by_object_gcode",
            print.config().string("printing_by_object_gcode"),
            filament,
            None,
        );
        // Set first layer bed and extruder temperatures, don't wait for it to reach the temperature.
        self.write_first_layer_bed_temperature(print, &gcode, filament, false);
        self.write_first_layer_extruder_temperatures(print, &gcode, filament, false);
        self.file_writeln(&gcode);
        Ok(())
    }

    /// GCode.cpp:3449-3458, 3537-3546: save the flush statitics and the sorted filament sequences stored in the tool
    /// ordering.
    fn keep_tool_ordering(&mut self, tool_ordering: &ToolOrdering, exported: &mut Exported) {
        let statistics = &mut exported.statistics_by_extruder_count;
        statistics.stats_by_single_extruder += tool_ordering.get_filament_change_stats(FilamentChangeMode::SingleExt).clone();
        statistics.stats_by_multi_extruder_best += tool_ordering.get_filament_change_stats(FilamentChangeMode::MultiExtBest).clone();
        statistics.stats_by_multi_extruder_curr += tool_ordering.get_filament_change_stats(FilamentChangeMode::MultiExtCurr).clone();
        self.m_sorted_layer_filaments.extend(tool_ordering.layer_tools().iter().map(|tools| tools.extruders.clone()));
    }

    // BBS: close powerlost recovery
    fn close_powerlost_recovery(&mut self, print: &Print) {
        if self.m_second_layer_things_done && print.is_BBL_Printer() {
            self.file_write("; close powerlost recovery\n");
            self.file_write("M1003 S0\n");
        }
    }

    /// GCode.cpp:3564-3640: write end commands to file.
    fn write_end_gcode(&mut self, print: &Print, group: &LayeredNozzleGroupResult, max_chamber_temp: i32) {
        //BBS: the last retraction
        let gcode = self.retract(false, true, LiftType::SpiralLift, true, false);
        self.file_write(&gcode);

        // if needed, write the gcode_label_objects_end
        let mut gcode = String::new();
        self.m_writer.add_object_change_labels(&mut gcode);
        self.file_write(&gcode);

        //BBS: an all zero list tells the firmware no object can be skipped anymore, which keeps it
        //from ending the print early once the end gcode is already running. Must stay after the
        //label flush above so that it never lands inside an M624/M625 block.
        if self._is_object_skip_early_end_enabled() {
            self.m_remaining_objects_bitmap = 0;
            self.file_write(&self._remaining_objects_gcode());
        }

        let gcode = self.m_writer.set_fan(0);
        self.file_write(&gcode);
        //BBS: make sure every additional fan is closed when end
        self.close_additional_fans();
        //BBS: close spaghetti detector
        //Note: M981 is also used to tell xcam the last layer is finished, so we need always send it even if spaghetti option is disabled.
        if print.is_BBL_Printer() {
            self.file_write("M981 S0 P20000 ; close spaghetti detector\n");
        }

        // adds tag for processor
        self.file_write_tag(ETags::Role, crate::extrusion_entity::role_to_string(ExtrusionRole::Custom));
        //BBS: mark machine end gcode
        self.file_write_tag(ETags::MachineEndGCodeStart, "");

        // Process filament-specific gcode in extruder order.
        let mut config = DynamicConfig::new();
        config.set_integer("layer_num", self.m_layer_index);
        config.set_float("layer_z", self.m_writer.get_position().z);
        config.set_float("max_layer_z", self.m_max_layer_z as f64);
        Self::set_nozzle_tables(&mut config, group);
        let active_filament = self.current_filament_id();
        let filament_end_gcode = print.config().strings("filament_end_gcode");
        let filaments = if print.config().boolean("single_extruder_multi_material") {
            // Process the filament_end_gcode for the active filament only.
            vec![(active_filament, print.config().string_at("filament_end_gcode", active_filament as usize))]
        } else {
            filament_end_gcode.iter().enumerate().map(|(id, gcode)| (id as u32, gcode.as_str())).collect()
        };
        for (filament_id, end_gcode) in filaments {
            config.set_integer("filament_extruder_id", filament_id as i32);
            config.set_integer("current_filament_id", filament_id as i32);
            config.set_integer("current_extruder_id", self.get_extruder_id(filament_id) as i32);
            config.set_integer("current_nozzle_id", group.get_nozzle_id(filament_id as i32, self.m_layer_index));
            let gcode = self.placeholder_parser_process("filament_end_gcode", end_gcode, filament_id, Some(&config));
            self.file_writeln(&gcode);
        }
        let machine_end_gcode = print.config().string("machine_end_gcode");
        let gcode = self.placeholder_parser_process("machine_end_gcode", machine_end_gcode, active_filament, Some(&config));
        self.file_writeln(&gcode);
        let gcode = self.m_writer.update_progress(self.m_layer_count, self.m_layer_count, true); // 100%
        self.file_write(&gcode);
        let gcode = self.m_writer.postamble();
        self.file_write(&gcode);

        if print.config().boolean("support_chamber_temp_control") && max_chamber_temp > 0 {
            let gcode = self.m_writer.set_chamber_temperature(0, false); //close chamber_temperature
            self.file_write(&gcode);
        }

        // adds tags for time estimators
        self.file_write_tag(ETags::LastLineM73Placeholder, "");
        self.file_write("; EXECUTABLE_BLOCK_END\n\n");
    }

    /// GCode.cpp:3669-3762 `void GCode::export_layer_filaments(GCodeProcessorResult *result)`: export info requested for
    /// filament change.
    fn export_layer_filaments(&self, result: &mut GCodeProcessorResult) {
        let filament_map = self.m_config.ints("filament_map"); // 1 based
        let mut prev_filament = vec![-1; self.m_config.floats("nozzle_diameter").len()];
        for (idx, sorted_filaments) in self.m_sorted_layer_filaments.iter().enumerate() {
            for &filament in sorted_filaments {
                let prev = &mut prev_filament[(filament_map[filament as usize] - 1) as usize];
                if *prev != -1 && filament as i32 != *prev {
                    *result.filament_change_count_map.entry((*prev, filament as i32)).or_insert(0) += 1;
                }
                *prev = filament as i32;
            }

            // now we do not need sorted data, so we sort the filaments in id order
            let mut layer_filaments = sorted_filaments.clone();
            layer_filaments.sort_unstable();
            let idx = idx as i32;
            let ranges = result.layer_filaments.entry(layer_filaments).or_default();
            match ranges.last_mut() {
                // if layer id is sequential, expand the range
                Some(range) if range.1 == idx - 1 => range.1 = idx,
                _ => ranges.push((idx, idx)),
            }
        }

        let print = self.print();
        if self.m_filament_change_sequence.is_empty() && self.calib_mode(print) == CalibMode::PALine {
            // GCode.cpp:3744-3750: PA line calibration writes its own G-code without normal toolchange flow.
            let filament = self.m_writer.filament().map_or(0, |filament| filament.id());
            result.filament_change_sequence = vec![filament as _];
            if let Some(group_result) = print.get_layered_nozzle_group_result() {
                result.nozzle_change_sequence = vec![group_result.get_nozzle_id(filament as i32, 0) as _];
            }
        } else {
            result.filament_change_sequence.clone_from(&self.m_filament_change_sequence);
            result.nozzle_change_sequence.clone_from(&self.m_nozzle_change_sequence);
        }
        result.used_mixed_filaments = print.get_slice_used_mixed_filaments().clone();
        result.directly_used_filaments = print.get_slice_directly_used_filaments().clone();

        result.optimal_assignment = Vec::new();
        if let Some(group_result) = print.get_layered_nozzle_group_result() {
            let to_int = |values: &[u32]| -> Vec<i32> { values.iter().map(|&v| v as i32).collect() };
            let logical_filaments = to_int(&group_result.get_used_filaments());
            let nozzle_list = group_result.get_used_nozzles_in_extruder(-1);
            let group_count = group_result.get_extruder_count();
            let filament_seq = to_int(&result.filament_change_sequence);
            let nozzle_seq = to_int(&result.nozzle_change_sequence);

            let load_time = self.m_config.float("machine_load_filament_time");
            let unload_time = self.m_config.float("machine_unload_filament_time");
            let time_params = FilamentChangeTimeParams {
                selector_load_time: (load_time / 2.) as f32,
                selector_unload_time: (unload_time / 2.) as f32,
                standard_load_time: load_time as f32,
                standard_unload_time: unload_time as f32,
            };
            let can_compute = !logical_filaments.is_empty()
                && !nozzle_list.is_empty()
                && !filament_seq.is_empty()
                && !nozzle_seq.is_empty()
                && group_count > 0;

            let mut final_assignment = vec![0; filament_map.len()];
            if can_compute {
                let used_assignment = find_optimal_physical_assignment(
                    &logical_filaments, &nozzle_list, &filament_seq, &nozzle_seq, group_count, &time_params, 1000,
                );
                for (&filament_id, assigned) in logical_filaments.iter().zip(used_assignment) {
                    if let Some(slot) = usize::try_from(filament_id).ok().and_then(|id| final_assignment.get_mut(id)) {
                        *slot = assigned;
                    }
                }
            }
            result.optimal_assignment = final_assignment;
        }
    }
}
