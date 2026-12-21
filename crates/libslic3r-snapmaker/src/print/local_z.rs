//! Print.cpp:60-178 and 180-501: what the prime tower has to know of the Local-Z passes of a layer, its tool changes before
//! those of the layer itself.

use super::Print;
use crate::clipper_utils::{intersection_pl, offset_ex, union_ex};
use crate::config_access::ConfigAccess;
use crate::g_code::LayerToPrint;
use crate::local_z_order_optimizer::{schedule, sort_passes, PassRef};
use crate::print_object_slice::local_z_plan::{LocalZPlan, SubLayerPlan};
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionPath};
use libslic3r::geometry::ExPolygons;
use libslic3r::layer::Layer;

/// `LOCAL_Z_PERIMETER_MASK_EXPAND_MM` 0.10, scaled: compensate perimeter clipping at mixed-mask boundaries to avoid cracks from
/// exact centerline clipping.
const LOCAL_Z_PERIMETER_MASK_EXPAND: f32 = 100000.;

/// `union_ex` of two or more
pub fn merged(expolygons: ExPolygons) -> ExPolygons {
    if expolygons.len() > 1 {
        union_ex(&expolygons[..])
    } else {
        expolygons
    }
}

/// Print.cpp:75-89 `local_z_compensate_masks_for_wipe_tower` and GCode.cpp:4230-4244 `local_z_compensate_masks`
pub fn local_z_compensate_masks(src_masks: &ExPolygons, delta_scaled: f32) -> ExPolygons {
    let compensated = merged(offset_ex(&src_masks[..], delta_scaled));
    if compensated.is_empty() {
        src_masks.clone()
    } else {
        compensated
    }
}

/// `compensated_masks_by_extruder` of a pass (Print.cpp:213-248, GCode.cpp:5682-5725)
pub fn compensated_masks_by_extruder(plan: &SubLayerPlan) -> Vec<ExPolygons> {
    plan.painted_masks_by_extruder
        .iter()
        .map(|raw_masks| if raw_masks.is_empty() { ExPolygons::new() } else { merged(local_z_compensate_masks(raw_masks, LOCAL_Z_PERIMETER_MASK_EXPAND)) })
        .collect()
}

/// The paths of an entity, those of the collections in it as well, in their order (`flatten(false)`)
pub fn for_each_path<'a>(entity: &'a ExtrusionEntityType, visit: &mut impl FnMut(&'a ExtrusionPath) -> bool) -> bool {
    match entity {
        ExtrusionEntityType::Path(path) => visit(path),
        ExtrusionEntityType::MultiPath(multi_path) => multi_path.paths.iter().all(visit),
        ExtrusionEntityType::Loop(extrusion_loop) => extrusion_loop.paths.iter().all(visit),
        ExtrusionEntityType::Collection(collection) => collection.entities.iter().all(|entity| for_each_path(entity, visit)),
    }
}

/// Print.cpp:100-124 `extrusion_collection_has_local_z_segment`
fn has_local_z_segment(entity: &ExtrusionEntityType, include_masks: &ExPolygons) -> bool {
    !for_each_path(entity, &mut |path| !intersection_pl(std::slice::from_ref(&path.polyline), &include_masks[..]).iter().any(|segment| segment.points.len() >= 2))
}

impl Print<'_> {
    /// Print.cpp:126-155 `layer_has_local_z_extrusions`
    fn layer_has_local_z_extrusions(&self, layer: &Layer, pass_masks: &ExPolygons, include_infill: bool) -> bool {
        let prints = |extrusions: &ExtrusionEntityCollection| {
            let islands = extrusions.entities.iter().filter(|entity| matches!(entity, ExtrusionEntityType::Collection(_)));
            islands.into_iter().any(|island| has_local_z_segment(island, pass_masks))
        };
        !pass_masks.is_empty() && layer.regions().iter().any(|layerm| prints(self.perimeters(layerm)) || (include_infill && prints(&layerm.fills)))
    }

    /// Print.cpp:180-501 `collect_local_z_wipe_tower_toolchanges`: the filaments of the tool changes, in their order
    pub(super) fn collect_local_z_wipe_tower_toolchanges(&self, layers: &[LayerToPrint<'_>], start_extruder: u32) -> Vec<u32> {
        let include_infill = self.full_print_config().boolean("dithering_local_z_infill");
        let mut passes = Vec::new();
        for (layer_to_print_idx, layer_to_print) in layers.iter().enumerate() {
            let Some(layer) = layer_to_print.object_layer else { continue };
            for plan in LocalZPlan::passes(&self.objects()[layer_to_print.object_idx], layer) {
                let masks = compensated_masks_by_extruder(plan);
                let extruders: Vec<u32> =
                    (0..masks.len()).filter(|&id| self.layer_has_local_z_extrusions(layer, &masks[id], include_infill)).map(|id| id as u32).collect();
                if !extruders.is_empty() {
                    passes.push(PassRef { layer_to_print_idx, plan, extruders });
                }
            }
        }
        sort_passes(&mut passes, |pass| pass);

        let mut active_extruder = start_extruder;
        let mut toolchanges = Vec::new();
        for phase in schedule(&passes, Some(start_extruder)) {
            if phase.extruder_id != active_extruder {
                toolchanges.push(phase.extruder_id);
                active_extruder = phase.extruder_id;
            }
        }
        toolchanges
    }
}
