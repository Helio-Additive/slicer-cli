//! GCode.cpp:7850-8166: a layer of a mixed filament whose components each print a part of the layer's height.

use super::{InstanceToPrint, IslandContext, ObjectByExtruder};
use crate::g_code::extrude::Region;
use crate::g_code::{ExportResult, GCode, LayerToPrint};
use crate::gcode::tool_ordering::{MixedSubLayerGroup, VolumeKey};
use crate::print::region_config;
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::g_code::process_layer::gradient_ratios;
use libslic3r::object_id::ObjectID;
use libslic3r::print_region::PrintRegion;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::BTreeSet;

/// The extrusions of a mixed slot, and the component of it that prints now.
pub(super) struct MixedSlotToPrint<'s, 'a> {
    pub grp: &'s MixedSubLayerGroup,
    /// The component's place in `grp.components_0based`
    pub sub_idx: usize,
    pub instances: &'s [InstanceToPrint<'a>],
    /// The slot's entry of `by_extruder`, by `InstanceToPrint::layer_id`
    pub objects: &'s [ObjectByExtruder<'a>],
}

/// GCode.cpp:7943-7948. Each entry represents one travel_to_z + extrude pass. Per-object mode produces
/// exactly 1 entry (all regions, single sub_z); per-volume mode produces N entries
/// for tagged volumes plus an optional entry for untagged residue.
struct SubLayerEmitEntry {
    sub_h: f64,
    sub_z: f64,
    /// `region_filter`: the `gradient_volume_id()` of the regions of this pass, or nothing for all regions.
    volume: Option<ObjectID>,
}

struct EmitPlan {
    entries: Vec<SubLayerEmitEntry>,
    /// The height of the instance's supports
    obj_sub_z: f64,
    use_per_volume: bool,
}

/// GCode.cpp:7974-7983. Orca splits BBS's three role filaments into five; a region belongs to the slot
/// when any of its roles is assigned to it.
fn region_uses_slot(region: &PrintRegion, slot_1b: i32) -> bool {
    [
        "outer_wall_filament_id",
        "inner_wall_filament_id",
        "sparse_infill_filament_id",
        "internal_solid_filament_id",
        "top_surface_filament_id",
        "bottom_surface_filament_id",
    ]
    .iter()
    .any(|key| region_config(region).int(key) == slot_1b)
}

impl<'a> GCode<'a> {
    /// GCode.cpp:7854-8154
    pub(super) fn print_mixed_group(
        &mut self,
        gcode: &mut String,
        layers: &[LayerToPrint<'a>],
        slot: &MixedSlotToPrint<'_, 'a>,
        height: f32,
        context: &IslandContext<'_>,
        has_insert_timelapse_gcode: &mut bool,
    ) -> ExportResult<()> {
        let print = self.print;
        let grp = slot.grp;
        let lh = if grp.layer_height > 0. { grp.layer_height } else { height as f64 };
        let cumulative_h = grp.sub_heights[..slot.sub_idx].iter().fold(0.0, |sum, sub_height| sum + sub_height);
        let default_sub_h = grp.sub_heights[slot.sub_idx];
        let default_sub_z = context.print_z - lh + cumulative_h + default_sub_h;

        self.m_sub_layer_flow_ratio = default_sub_h / lh;
        self.m_sub_layer_height = default_sub_h;
        self.m_nominal_z = default_sub_z;

        *gcode += &self.set_extruder(grp.components_0based[slot.sub_idx], default_sub_z, false, -1, false)?;

        for instance_to_print in slot.instances {
            // --- Shared instance preamble (mirrors Orca's main instance loop) ---
            self.start_instance(gcode, instance_to_print, &layers[instance_to_print.layer_id])?;

            let plan = self.mixed_emit_plan(slot, instance_to_print, lh, (default_sub_h, default_sub_z), context.print_z);
            let object_by_extruder = &slot.objects[instance_to_print.layer_id];

            // --- Unified emission loop ---
            for entry in &plan.entries {
                self.m_sub_layer_flow_ratio = entry.sub_h / lh;
                self.m_sub_layer_height = entry.sub_h;
                self.m_nominal_z = entry.sub_z;
                // Use the same lazy-Z mechanism as change_layer(): set the flag so travel_to
                // fires even when m_last_pos coincides with the first extrusion point,
                // ensuring Z reaches sub_z on the travel to it.
                self.m_need_change_layer_lift_z = true;

                for island in &object_by_extruder.islands {
                    let subset_storage: Vec<Region<'a>>;
                    let by_region_specific = match entry.volume {
                        None => &island.by_region,
                        Some(volume) => {
                            let regions = island.by_region.iter().enumerate();
                            subset_storage = regions
                                .map(|(r, region)| if print.get_print_region(r).gradient_volume_id() == volume { region.clone() } else { Region::default() })
                                .collect();
                            &subset_storage
                        }
                    };
                    self.extrude_island(gcode, by_region_specific, None, context, has_insert_timelapse_gcode)?;
                }
            }

            // --- Shared support ---
            if let Some(support) = object_by_extruder.support.filter(|support| !support.entities.is_empty()) {
                if plan.use_per_volume {
                    self.m_nominal_z = plan.obj_sub_z;
                    self.m_need_change_layer_lift_z = true;
                }
                let support_role = object_by_extruder.support_extrusion_role;
                *gcode += &self.extrude_support(support, support_role)?;
                // Make sure ironing is the last (Orca names this role erIroning, not erSupportIroning).
                if matches!(support_role, ExtrusionRole::Mixed | ExtrusionRole::SupportMaterialInterface) {
                    *gcode += &self.extrude_support(support, ExtrusionRole::Ironing)?;
                }
            }

            // --- Shared instance footer (mirrors Orca's main instance loop) ---
            self.end_instance(instance_to_print);
        }

        self.m_sub_layer_flow_ratio = 0.0;
        self.m_sub_layer_height = 0.0;
        Ok(())
    }

    /// GCode.cpp:7940-8081: the passes of an instance over the extrusions of its mixed slot.
    fn mixed_emit_plan(
        &self,
        slot: &MixedSlotToPrint<'_, 'a>,
        instance_to_print: &InstanceToPrint<'a>,
        lh: f64,
        (default_sub_h, default_sub_z): (f64, f64),
        print_z: f64,
    ) -> EmitPlan {
        let &MixedSlotToPrint { grp, sub_idx, .. } = slot;
        let object = instance_to_print.instance.object_idx;
        let use_per_volume = grp.is_gradient && grp.per_volume_gradient.keys().any(|key| key.obj == object);
        let compute_sub_zh = |(r1, r2): (f64, f64)| {
            let sub_height = |ci: usize| if ci as i32 == grp.gradient_first_sorted_idx { r1 * lh } else { r2 * lh };
            let cum = (0..sub_idx).fold(0.0, |cum, ci| cum + sub_height(ci));
            let sub_h = sub_height(sub_idx);
            (sub_h, print_z - lh + cum + sub_h)
        };
        // The heights of the regions that belong to no volume
        let of_object = || {
            let gradient = grp.per_object_gradient.get(&object).filter(|_| grp.is_gradient);
            gradient.map_or((default_sub_h, default_sub_z), |gradient| compute_sub_zh(gradient_ratios(gradient)))
        };

        if !use_per_volume {
            // Legacy per-object path: single entry, no region filter.
            let (sub_h, sub_z) = of_object();
            return EmitPlan { entries: vec![SubLayerEmitEntry { sub_h, sub_z, volume: None }], obj_sub_z: sub_z, use_per_volume };
        }

        // Discover tagged volumes and untagged presence for this instance.
        let slot_1b = grp.mixed_slot_0based as i32 + 1;
        let volumes_present: BTreeSet<ObjectID> = slot.objects[instance_to_print.layer_id]
            .islands
            .iter()
            .flat_map(|island| island.by_region.iter().enumerate())
            .filter(|(_, region)| !region.perimeters.is_empty() || !region.infills.is_empty())
            .map(|(r, _)| self.print.get_print_region(r))
            .filter(|region| region_uses_slot(region, slot_1b))
            .map(|region| region.gradient_volume_id())
            .collect();

        let mut entries = Vec::new();
        // One entry per tagged volume.
        for &target_vid in volumes_present.iter().filter(|volume| volume.valid()) {
            let Some(vg) = grp.per_volume_gradient.get(&VolumeKey { obj: object, volume_id: target_vid.id }) else { continue };
            let (r1, r2) = gradient_ratios(vg);

            let mut vol_no_split = false;
            if grp.components_0based.len() == 2 && vg.current_idx + 1 == vg.total_layers {
                let first_sorted_comp = grp.components_0based[grp.gradient_first_sorted_idx as usize];
                let other_comp = grp.components_0based[1 - grp.gradient_first_sorted_idx as usize];
                let (dominant, other) = if r1 >= r2 { (first_sorted_comp, other_comp) } else { (other_comp, first_sorted_comp) };
                if dominant < other {
                    vol_no_split = true;
                    if grp.components_0based[sub_idx] != dominant {
                        // `skip_entry`
                        continue;
                    }
                }
            }
            let (sub_h, sub_z) = if vol_no_split { (lh, print_z) } else { compute_sub_zh((r1, r2)) };
            entries.push(SubLayerEmitEntry { sub_h, sub_z, volume: Some(target_vid) });
        }

        let mut obj_sub_z = default_sub_z;
        // Optional entry for untagged regions (modifier / painted / fuzzy_skin).
        if let Some(&untagged) = volumes_present.iter().find(|volume| !volume.valid()) {
            let (sub_h, sub_z) = of_object();
            obj_sub_z = sub_z;
            entries.push(SubLayerEmitEntry { sub_h, sub_z, volume: Some(untagged) });
        }
        EmitPlan { entries, obj_sub_z, use_per_volume }
    }
}
