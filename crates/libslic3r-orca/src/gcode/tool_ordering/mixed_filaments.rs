//! ToolOrdering.cpp:2333-2910, and what `collect_extruders` records for it (799-830, 900-950): the physical filaments a mixed
//! filament prints with on each layer.
//!
//! `resolve_mixed_filaments` and `enforce_mixed_component_order` are Bambu Studio's functions word for word but for the layers
//! an adaptive layer height swallows, which Bambu Studio alone has. The shared port does both; its lists of such layers stay
//! empty here.

use super::{LayerTools, ToolOrdering};
use crate::print::{region_config, Print};
use libslic3r::filament_mixer::{has_any_mixed_filament, parse_mixed_components};
use libslic3r::gcode::tool_ordering::{self as shared, ToolOrderingConfig, VolumeKey};
use libslic3r::layer::Layer;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::{BTreeMap, BTreeSet};

/// 1-based ids of the mixed filament slots (ToolOrdering.cpp:799-830).
#[derive(Default)]
pub(super) struct MixedSlots {
    /// ALL mixed slots (needed by calc_slot_lh for accurate layer height when a slot skips layers).
    mixed: BTreeSet<u32>,
    /// The slots of two components whose gradient runs over each part by itself.
    per_part: BTreeSet<u32>,
}

impl MixedSlots {
    pub(super) fn of(config: &DynamicPrintConfig) -> Self {
        let mut slots = Self::default();
        let is_mixed = config.booleans("filament_is_mixed");
        if !has_any_mixed_filament(is_mixed) {
            return slots;
        }
        let gradient = config.booleans("filament_mixed_gradient");
        let per_part = config.booleans("filament_mixed_gradient_per_part");
        let components = config.strings("filament_mixed_components");
        let is_set = |flags: &[u8], i: usize| flags.get(i).is_some_and(|&flag| flag != 0);
        for i in (0..is_mixed.len()).filter(|&i| is_set(is_mixed, i)) {
            let comps = parse_mixed_components(components.get(i).map_or("", |components| components)).len();
            if comps < 2 {
                continue;
            }
            slots.mixed.insert(i as u32 + 1);
            // Gradient/per-part are only defined for 2-component slots; keep their
            // tracking limited to them (mirrors the is_gradient guard at resolve time).
            if comps == 2 && is_set(gradient, i) && is_set(per_part, i) {
                slots.per_part.insert(i as u32 + 1);
            }
        }
        slots
    }
}

/// The layers of the ordering that `collect_extruders` found the mixed slots on, by the index of the object.
#[derive(Clone, Default)]
pub(super) struct MixedLayers {
    /// `m_mixed_object_layers`: 0-based slot, object, the layers where that object uses the slot
    objects: BTreeMap<u32, BTreeMap<usize, Vec<usize>>>,
    /// `m_object_all_layer_indices`
    all: BTreeMap<usize, Vec<usize>>,
    /// `m_gradient_volume_layers`
    volumes: BTreeMap<u32, BTreeMap<VolumeKey, Vec<usize>>>,
}

impl MixedLayers {
    /// ToolOrdering.cpp:837-838, 900-950. `added` are the filaments (1-based) that the object put on the layer `layer_idx` of
    /// the ordering.
    pub(super) fn record(&mut self, slots: &MixedSlots, object_idx: usize, layer_idx: usize, added: &[u32], layer: &Layer) {
        self.all.entry(object_idx).or_default().push(layer_idx);

        // Record mixed slot usage for this object at this layer.
        // All mixed slots are tracked (not just gradient) so that calc_slot_lh
        // can compute accurate layer heights even when a slot skips layers.
        let used: BTreeSet<u32> = added.iter().copied().filter(|filament| slots.mixed.contains(filament)).collect();
        for slot in used {
            self.objects.entry(slot - 1).or_default().entry(object_idx).or_default().push(layer_idx);
        }

        // Per-part gradient: walk LayerRegions and record which (slot, ModelVolume) pairs
        // contributed to this layer. Only regions tagged by PrintApply.cpp's get_create_region
        // (i.e. gradient_volume_id().valid()) are considered.
        if slots.per_part.is_empty() {
            return;
        }
        let mut vol_seen = BTreeSet::new();
        for layerm in layer.regions() {
            let region = layerm.region();
            let volume = region.gradient_volume_id();
            if layerm.slices.surfaces.is_empty() || !volume.valid() {
                continue;
            }
            // Orca splits BBS's three role slots into five; cover them all so a mixed
            // slot used by any role is tracked.
            let role_slots =
                ["outer_wall_filament_id", "inner_wall_filament_id", "sparse_infill_filament_id", "top_surface_filament_id", "bottom_surface_filament_id"];
            for slot in role_slots.map(|key| region_config(region).int(key) as u32) {
                if slots.per_part.contains(&slot) && vol_seen.insert((slot, volume.id)) {
                    let volumes = self.volumes.entry(slot - 1).or_default();
                    volumes.entry(VolumeKey { obj: object_idx, volume_id: volume.id }).or_default().push(layer_idx);
                }
            }
        }
    }
}

/// The layers as the shared port has them.
fn shared_layers(layers: &[LayerTools]) -> Vec<shared::LayerTools> {
    let of = |layer: &LayerTools| {
        let mut out = shared::LayerTools::new(layer.print_z);
        out.extruders.clone_from(&layer.extruders);
        out.mixed_sub_layer_groups.clone_from(&layer.mixed_sub_layer_groups);
        out
    };
    layers.iter().map(of).collect()
}

impl ToolOrdering {
    /// ToolOrdering.cpp:2333-2826 `void ToolOrdering::resolve_mixed_filaments(const PrintConfig &config)`. Replaces each mixed
    /// slot of the layers by the physical filaments it prints with.
    pub(super) fn resolve_mixed_filaments(&mut self, print: &Print<'_>) {
        let config = print.config();
        let is_mixed = config.booleans("filament_is_mixed");
        // Capture mixed slots that actually appear on layers before they are expanded to
        // physical components. Assigned-but-unused mixed slots never enter layer_tools.
        self.m_used_mixed_filaments.clear();
        if !has_any_mixed_filament(is_mixed) {
            return;
        }
        let used: BTreeSet<u32> = self
            .m_layer_tools
            .iter()
            .flat_map(|lt| lt.extruders.iter().copied())
            .filter(|&ext| is_mixed.get(ext as usize).is_some_and(|&mixed| mixed != 0))
            .collect();
        self.m_used_mixed_filaments = used.into_iter().collect();
        let mut ordering = shared::ToolOrdering::new(ToolOrderingConfig::default());
        *ordering.layer_tools_mut() = shared_layers(&self.m_layer_tools);
        ordering.mixed_object_layers.clone_from(&self.m_mixed.objects);
        ordering.object_all_layer_indices.clone_from(&self.m_mixed.all);
        ordering.gradient_volume_layers.clone_from(&self.m_mixed.volumes);
        ordering.resolve_mixed_filaments(config);
        for (layer, resolved) in self.m_layer_tools.iter_mut().zip(std::mem::take(ordering.layer_tools_mut())) {
            layer.extruders = resolved.extruders;
            layer.mixed_filament_resolution = resolved.mixed_filament_resolution;
            layer.mixed_sub_layer_groups = resolved.mixed_sub_layer_groups;
        }
    }

    /// ToolOrdering.cpp:2828-2910 `void ToolOrdering::enforce_mixed_component_order()`. The components of a split layer print
    /// from its bottom to its top.
    pub(super) fn enforce_mixed_component_order(&mut self) {
        if self.m_layer_tools.iter().all(|layer| layer.mixed_sub_layer_groups.is_empty()) {
            return;
        }
        let mut ordering = shared::ToolOrdering::new(ToolOrderingConfig::default());
        *ordering.layer_tools_mut() = shared_layers(&self.m_layer_tools);
        ordering.enforce_mixed_component_order();
        for (layer, ordered) in self.m_layer_tools.iter_mut().zip(std::mem::take(ordering.layer_tools_mut())) {
            layer.extruders = ordered.extruders;
        }
    }
}
