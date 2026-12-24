//! PrintObjectSlice.cpp:4171-4735: the slices of an object painted with several filaments go to the regions that print them.

use super::local_z_plan::plan_painted_object;
use super::mixed_offsets::{apply_mixed_component_surface_offsets, apply_mixed_surface_indentation};
use crate::clipper_utils::{closing_ex, diff, diff_ex, intersection_ex, opening, to_polygons, union_ex, union_ex_polygons};
use crate::config_access::ConfigAccess;
use crate::mixed_filament::{mixed_filament_manager, MixedFilament, MixedFilamentManager, SAME_LAYER_POINTILLISME};
use crate::multi_material_segmentation::multi_material_segmentation_by_painting;
use crate::print::region_config;
use libslic3r::ex_polygon::get_extents;
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons};
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::print_object::{PaintedLayerRange, PrintObject};
use libslic3r::surface::{to_expolygons, Surface, SurfaceType};
use libslic3r::surface_collection::SurfaceCollection;
use libslic3r::Result;
use std::sync::Arc;

/// `scaled<float>(value * EPSILON)`
fn scaled_epsilons(value: f64) -> f32 {
    (value * EPSILON / scaling_factor()) as f32
}

/// PrintObjectSlice.cpp:1911-1920 `static bool local_z_eligible_mixed_row(const MixedFilament &mf)`. Local-Z flow-height
/// modulation should apply to all mixed rows that are resolved as A/B blends on model surfaces, not only custom rows. Exclude
/// explicit manual patterns and same-layer pointillism rows, which have their own distribution semantics.
pub fn local_z_eligible_mixed_row(mf: &MixedFilament) -> bool {
    mf.enabled && mf.manual_pattern.is_empty() && mf.distribution_mode != SAME_LAYER_POINTILLISME
}

/// PrintObjectSlice.cpp:4172-4735 `template<typename ThrowOnCancel> static inline void apply_mm_segmentation(PrintObject
/// &print_object, std::vector<std::vector<ExPolygons>> segmentation, ThrowOnCancel throw_on_cancel)`, with the steps before it
/// in `slice_volumes()` (PrintObjectSlice.cpp:5347-5356).
pub fn apply_mm_segmentation(this: &mut PrintObject) -> Result<()> {
    let mut segmentation = multi_material_segmentation_by_painting(this)?;
    apply_mixed_surface_indentation(this, &mut segmentation);
    apply_mixed_component_surface_offsets(this, &mut segmentation);
    plan_painted_object(this, &segmentation);

    let split = PaintSplit::new(this, &segmentation);
    let by_region = {
        let layers = this.layers();
        PrintObject::parallel_for(layers.len(), |layer_id| Ok(split.layer(&layers[layer_id], layer_id, &segmentation[layer_id])))?
    };
    for (layer, by_region) in this.layers_mut().iter_mut().zip(by_region) {
        let Some(by_region) = by_region else { continue };
        // Re-create Surfaces of LayerRegions.
        for (layerm, mut src) in layer.regions_mut().iter_mut().zip(by_region) {
            if src.needs_merge {
                // Multiple regions were merged into one.
                normalize_region_surfaces(&mut src.surfaces);
            }
            layerm.slices = src.surfaces;
        }
    }
    Ok(())
}

/// The painted regions of `PrintObjectRegions::layer_ranges`. An object of one merged part has one range, and its regions are one
/// that is not painted, the first, and those `Print::install_painted_regions()` added for the paint; a filament whose region
/// would be equal to the first has that one.
fn painted_layer_ranges(this: &PrintObject) -> Vec<PaintedLayerRange> {
    if !this.painted_layer_ranges.is_empty() {
        return this.painted_layer_ranges.clone();
    }
    let mut painted: Vec<(usize, usize)> = (0..this.num_printing_regions())
        .filter_map(|region_id| {
            let config = region_config(this.printing_region(region_id)?);
            let filament = config.int("wall_filament");
            (config.int("solid_infill_filament") == filament && config.int("sparse_infill_filament") == filament).then_some((filament as usize, region_id))
        })
        .collect();
    painted.sort_unstable();
    painted.dedup_by_key(|(filament, _)| *filament);
    let painted_regions = painted.into_iter().map(|(filament, region_id)| (filament, 0, region_id)).collect();
    vec![PaintedLayerRange { layer_height_range: (0., f64::MAX), painted_regions, ..Default::default() }]
}

/// PrintObjectSlice.cpp:228-253 `layer_range_first()` and `layer_range_next()`: the range of a layer.
pub(super) fn layer_range_at(layer_ranges: &[PaintedLayerRange], slice_z: f64) -> &PaintedLayerRange {
    let range = layer_ranges.iter().find(|range| range.layer_height_range.1 > slice_z + EPSILON);
    range.expect("the height ranges cover every layer")
}

#[derive(Clone, Default)]
struct ByRegion {
    surfaces: SurfaceCollection,
    needs_merge: bool,
}

impl ByRegion {
    fn append(&mut self, surfaces: SurfaceCollection) {
        if self.surfaces.surfaces.is_empty() {
            self.surfaces = surfaces;
        } else {
            self.surfaces.surfaces.extend(surfaces.surfaces);
            self.needs_merge = true;
        }
    }
}

/// The expolygons of `surfaces` by the type of the surface, in the order of the types.
fn by_surface_type(surfaces: &[Surface]) -> std::collections::BTreeMap<i32, (SurfaceType, ExPolygons)> {
    let mut by_surface = std::collections::BTreeMap::new();
    for surface in surfaces {
        let (_, typed) = by_surface.entry(surface.surface_type as i32).or_insert_with(|| (surface.surface_type, ExPolygons::new()));
        typed.push(surface.expolygon.clone());
    }
    by_surface
}

/// PrintObjectSlice.cpp:4291-4310 `intersect_surfaces_preserve_types`.
fn intersect_surfaces_preserve_types(src: &SurfaceCollection, mask: &ExPolygons) -> SurfaceCollection {
    let mut out = SurfaceCollection::new();
    if mask.is_empty() {
        return out;
    }
    for (surface_type, typed) in by_surface_type(&src.surfaces).into_values() {
        out.append(&intersection_ex(&typed[..], &mask[..]), surface_type);
    }
    out
}

/// PrintObjectSlice.cpp:4317-4335 `normalize_region_surfaces`.
fn normalize_region_surfaces(src: &mut SurfaceCollection) {
    let by_surface = by_surface_type(&src.surfaces);
    src.surfaces.clear();
    for (surface_type, mut typed) in by_surface.into_values() {
        if typed.len() > 1 {
            typed = closing_ex(&typed[..], scaled_epsilons(10.));
        }
        src.append(&typed, surface_type);
    }
}

/// `ByExtruder`: what one filament prints of a layer
#[derive(Clone, Default)]
struct ByExtruder {
    expolygons: ExPolygons,
    bbox: Option<BoundingBox>,
}

impl ByExtruder {
    fn append(&mut self, expolygons: impl IntoIterator<Item = ExPolygon>) {
        self.expolygons.extend(expolygons);
        self.bbox = (!self.expolygons.is_empty()).then(|| get_extents(&self.expolygons));
    }
}

/// What the loop over the layers reads.
struct PaintSplit {
    mixed_mgr: Arc<MixedFilamentManager>,
    num_physical: usize,
    preferred_a: f32,
    preferred_b: f32,
    base_height: f32,
    local_z_mode: bool,
    collapse_mixed_regions: bool,
    bias_mode_enabled: bool,
    layer_ranges: Vec<PaintedLayerRange>,
    /// `[layer][channel]`: for each area of a mixed filament, how many layers it is above the first layer of its zone.
    component_local_layer_index: Vec<Vec<Vec<i32>>>,
}

impl PaintSplit {
    fn new(this: &PrintObject, segmentation: &[Vec<ExPolygons>]) -> Self {
        let print_cfg = this.print_config.engine_options.get();
        let mixed_mgr = mixed_filament_manager(print_cfg);
        let num_physical = print_cfg.floats("filament_diameter").len();
        let component_local_layer_index = mixed_zone_component_local_layer_index(&mixed_mgr, num_physical, segmentation);
        PaintSplit {
            mixed_mgr,
            num_physical,
            preferred_a: print_cfg.float("mixed_color_layer_height_a") as f32,
            preferred_b: print_cfg.float("mixed_color_layer_height_b") as f32,
            base_height: this.config().engine_options.get().float("layer_height").max(0.01f32 as f64) as f32,
            local_z_mode: print_cfg.boolean("dithering_local_z_mode"),
            collapse_mixed_regions: print_cfg.boolean("mixed_filament_region_collapse"),
            bias_mode_enabled: print_cfg.boolean("mixed_filament_component_bias_enabled"),
            layer_ranges: painted_layer_ranges(this),
            component_local_layer_index,
        }
    }

    /// Whether the areas of a filament go to the physical filament that prints it on a layer.
    fn collapse(&self, channel_id: u32) -> bool {
        self.collapse_mixed_regions
            && self.mixed_mgr.mixed_filament_from_id(channel_id, self.num_physical).is_none_or(|mixed_row| {
                !(self.local_z_mode && local_z_eligible_mixed_row(mixed_row))
                    && !(mixed_row.gradient_enabled && mixed_row.component_a != mixed_row.component_b)
            })
    }

    /// `by_extruder` of a layer, and whether a component of a mixed filament has a bias.
    fn by_extruder(&self, layer: &Layer, layer_id: usize, segmentation: &[ExPolygons]) -> (Vec<ByExtruder>, bool) {
        let num_extruders = segmentation.len().saturating_sub(1);
        let mut by_extruder = vec![ByExtruder::default(); num_extruders];
        let mut layer_has_component_bias = false;
        for (channel_idx, state_masks) in segmentation.iter().enumerate().skip(1) {
            let channel_id = channel_idx as u32;
            let component_local_indices = &self.component_local_layer_index[layer_id][channel_idx];
            let collapse = self.collapse(channel_id);
            // PrintObjectSlice.cpp:4381-4395. Same-mix painting must retain the parent's virtual filament identity.
            // Resolving it to a physical tool here would split an otherwise continuous
            // region and could restart its cadence at the painted zone's first layer.
            let mut matching_parent_masks = ExPolygons::new();
            if crate::pin_e8f1aa0!("MM_SEGMENTATION") {
                if state_masks.is_empty() {
                    continue;
                }
                if collapse && self.mixed_mgr.is_mixed(channel_id, self.num_physical) {
                    for parent_region in layer.regions() {
                        let parent_config = region_config(parent_region.region());
                        if ["wall_filament", "solid_infill_filament", "sparse_infill_filament"].iter().all(|key| parent_config.int(key) == channel_id as i32) {
                            matching_parent_masks.extend(to_expolygons(&parent_region.slices.surfaces));
                        }
                    }
                    if matching_parent_masks.len() > 1 {
                        matching_parent_masks = union_ex(&matching_parent_masks[..]);
                    }
                }
            }
            let effective_filament_id = |local_layer_index: i32| {
                if collapse {
                    self.mixed_mgr.effective_painted_region_filament_id(
                        channel_id,
                        self.num_physical,
                        local_layer_index,
                        layer.print_z as f32,
                        layer.height as f32,
                        self.preferred_a,
                        self.preferred_b,
                        self.base_height,
                    )
                } else {
                    channel_id
                }
            };
            let mut append_channel_masks = |mut masks: ExPolygons, effective_filament_id: u32| {
                if effective_filament_id != channel_id && !matching_parent_masks.is_empty() {
                    by_extruder[channel_idx - 1].append(intersection_ex(&masks[..], &matching_parent_masks[..]));
                    masks = diff_ex(&masks[..], &matching_parent_masks[..]);
                }
                let effective_idx =
                    if (1..=num_extruders).contains(&(effective_filament_id as usize)) { effective_filament_id as usize - 1 } else { channel_idx - 1 };
                by_extruder[effective_idx].append(masks);
                !by_extruder[effective_idx].expolygons.is_empty()
            };
            let has_bias = |local_layer_index: i32| {
                let offset = self.mixed_mgr.component_surface_offset(
                    channel_id,
                    self.num_physical,
                    local_layer_index,
                    layer.print_z as f32,
                    layer.height as f32,
                    false,
                );
                self.bias_mode_enabled && (offset as f64).abs() > EPSILON
            };

            let split_by_zone_phase =
                collapse && component_local_indices.len() == state_masks.len() && component_local_indices.iter().any(|&index| index >= 0);
            if split_by_zone_phase {
                for (state_mask, &index) in state_masks.iter().zip(component_local_indices).filter(|(state_mask, _)| !state_mask.is_empty()) {
                    let local_layer_index = if index >= 0 { index } else { layer_id as i32 };
                    append_channel_masks(vec![state_mask.clone()], effective_filament_id(local_layer_index));
                    layer_has_component_bias |= has_bias(local_layer_index);
                }
            } else {
                let local_layer_index = match component_local_indices[..] {
                    [index] if index >= 0 => index,
                    _ => layer_id as i32,
                };
                let filled = append_channel_masks(state_masks.clone(), effective_filament_id(local_layer_index));
                layer_has_component_bias |=
                    (crate::pin_e8f1aa0!("MM_SEGMENTATION") || filled) && self.mixed_mgr.is_mixed(channel_id, self.num_physical) && has_bias(local_layer_index);
            }
        }
        (by_extruder, layer_has_component_bias)
    }

    /// The body of the loop over the layers: the surfaces of every region, or `None` for a layer without any paint.
    /// `segmentation` is what is not painted (0) and what is painted with filament n (n).
    fn layer(&self, layer: &Layer, layer_id: usize, segmentation: &[ExPolygons]) -> Option<Vec<ByRegion>> {
        let (by_extruder, layer_has_component_bias) = self.by_extruder(layer, layer_id, segmentation);
        let default_segmentation = &segmentation[0];
        if default_segmentation.is_empty() && by_extruder.iter().all(|segmented| segmented.expolygons.is_empty()) {
            return None;
        }

        let mut layer_geometry = ByExtruder::default();
        if layer_has_component_bias {
            let mut mask: ExPolygons = default_segmentation.clone();
            mask.extend(by_extruder.iter().flat_map(|segmented| segmented.expolygons.iter().cloned()));
            if mask.len() > 1 {
                mask = closing_ex(&union_ex(&mask[..])[..], scaled_epsilons(5.));
            }
            layer_geometry.append(mask);
        }

        // Split LayerRegions by by_extruder regions.
        // layer_range.painted_regions are sorted by extruder ID and parent PrintObject region ID.
        let mut painted_regions = &layer_range_at(&self.layer_ranges, layer.slice_z).painted_regions[..];
        let mut by_region = vec![ByRegion::default(); layer.regions().len()];
        for (parent_region_id, parent) in layer.regions().iter().enumerate() {
            if parent.slices.surfaces.is_empty() {
                continue;
            }
            // Find the first PaintedRegion, which overrides the parent PrintRegion.
            let Some(first) = painted_regions.iter().position(|&(_, parent, _)| parent == parent_region_id) else {
                by_region[parent_region_id].append(parent.slices.clone());
                continue;
            };
            // Update the beginning PaintedRegion iterator for the next iteration.
            painted_regions = &painted_regions[first..];
            self.split_parent(parent, parent_region_id, &mut painted_regions, &by_extruder, default_segmentation, &layer_geometry, &mut by_region);
        }
        Some(by_region)
    }

    /// PrintObjectSlice.cpp:4515-4682, the part of a region that is not painted, and what others take from it.
    #[allow(clippy::too_many_arguments)]
    fn split_parent(
        &self,
        parent_layer_region: &LayerRegion,
        parent_region_id: usize,
        painted_regions: &mut &[(usize, usize, usize)],
        by_extruder: &[ByExtruder],
        default_segmentation: &ExPolygons,
        layer_geometry: &ByExtruder,
        by_region: &mut [ByRegion],
    ) {
        let parent = &parent_layer_region.slices;
        let parent_expolygons = to_expolygons(&parent.surfaces);
        let parent_bbox = get_extents(&parent_expolygons);
        let overlaps = |bbox: &Option<BoundingBox>| bbox.as_ref().is_some_and(|bbox| parent_bbox.overlap(bbox));
        let clamp_parent_to_geometry = overlaps(&layer_geometry.bbox);

        let wall_filament = region_config(parent_layer_region.region()).int("wall_filament");
        let mut self_extruder_id = usize::try_from(wall_filament).ok().filter(|filament| (1..=by_extruder.len()).contains(filament));
        let mut explicit_self_expolygons = ExPolygons::new();
        let mut default_self_expolygons = ExPolygons::new();
        if clamp_parent_to_geometry && !default_segmentation.is_empty() && parent_bbox.overlap(&get_extents(default_segmentation)) {
            default_self_expolygons = intersection_ex(&parent_expolygons[..], &default_segmentation[..]);
        }
        let mut assigned_extruder = vec![false; by_extruder.len()];
        for (extruder_idx, segmented) in by_extruder.iter().enumerate() {
            let extruder_id = extruder_idx + 1;
            if !overlaps(&segmented.bbox) {
                continue;
            }
            // Find the matching target region for this parent and extruder ID.
            let target = painted_regions.iter().position(|&(filament, parent, _)| parent == parent_region_id && filament == extruder_id);
            let Some(target) = target else { continue };
            // Update the beginning PaintedRegion iterator for the next iteration.
            *painted_regions = &painted_regions[target..];
            let target_region_id = painted_regions[0].2;
            if target_region_id == parent_region_id {
                self_extruder_id.get_or_insert(extruder_id);
                if clamp_parent_to_geometry {
                    explicit_self_expolygons.extend(intersection_ex(&parent_expolygons[..], &segmented.expolygons[..]));
                }
                continue;
            }
            assigned_extruder[extruder_idx] = true;

            // Steal from this region.
            let stolen = intersection_ex(&parent_expolygons[..], &segmented.expolygons[..]);
            let stolen_surfaces = intersect_surfaces_preserve_types(parent, &stolen);
            if !stolen_surfaces.surfaces.is_empty() {
                by_region[target_region_id].append(stolen_surfaces);
            }
        }
        if !assigned_extruder.contains(&true) {
            by_region[parent_region_id].append(parent.clone());
            return;
        }

        // Trim slices of this LayerRegion with all the MM regions.
        // Mixed bias can intentionally shrink a painted layer's true silhouette. Clamp the parent region to the post-bias
        // segmentation union so the vacated area stays empty instead of falling back to the parent tool.
        let mut mine = if clamp_parent_to_geometry {
            to_polygons(&intersection_ex(&parent_expolygons[..], &layer_geometry.expolygons[..]))
        } else {
            to_polygons(&parent_expolygons)
        };
        for (extruder_idx, segmented) in by_extruder.iter().enumerate() {
            if assigned_extruder[extruder_idx] && Some(extruder_idx + 1) != self_extruder_id {
                mine = diff(&mine[..], &segmented.expolygons[..]);
                if mine.is_empty() {
                    break;
                }
            }
        }

        let mut preserved_self_expolygons = ExPolygons::new();
        for expolygons in [explicit_self_expolygons, default_self_expolygons] {
            if !expolygons.is_empty() {
                preserved_self_expolygons.extend(union_ex(&expolygons[..]));
            }
        }
        if !preserved_self_expolygons.is_empty() {
            preserved_self_expolygons = union_ex(&preserved_self_expolygons[..]);
        }

        let mut mine_expolygons = ExPolygons::new();
        if !mine.is_empty() {
            if !preserved_self_expolygons.is_empty() {
                mine = diff(&mine[..], &preserved_self_expolygons[..]);
            }
            // Filter out unprintable polygons produced by subtraction multi-material painted regions from layerm.region().
            // ExPolygon returned from multi-material segmentation does not precisely match ExPolygons in layerm.region()
            // (because of preprocessing of the input regions in multi-material segmentation). Therefore, subtraction from
            // layerm.region() could produce a huge number of small unprintable regions for the model's base extruder.
            // This could, on some models, produce bulges with the model's base color (#7109).
            if !mine.is_empty() {
                let delta = scaled_epsilons(5.);
                mine = opening(&union_ex_polygons(&mine)[..], (delta, delta));
            }
            if !mine.is_empty() {
                mine_expolygons = union_ex_polygons(&mine);
            }
        }
        if !preserved_self_expolygons.is_empty() {
            mine_expolygons.extend(preserved_self_expolygons);
            mine_expolygons = union_ex(&mine_expolygons[..]);
        }
        let mine_surfaces = intersect_surfaces_preserve_types(parent, &mine_expolygons);
        if !mine_surfaces.surfaces.is_empty() {
            by_region[parent_region_id].append(mine_surfaces);
        }
    }
}

/// PrintObjectSlice.cpp:4193-4255 `mixed_zone_component_local_layer_index`: anchor mixed painted cadence to each independent
/// vertical activation run instead of the object's global layer zero.
fn mixed_zone_component_local_layer_index(mixed_mgr: &MixedFilamentManager, num_physical: usize, segmentation: &[Vec<ExPolygons>]) -> Vec<Vec<Vec<i32>>> {
    struct TrackedMixedZoneComponent {
        mask: ExPolygon,
        bbox: BoundingBox,
        start_layer: usize,
    }
    let num_channels = segmentation.first().map_or(0, Vec::len);
    let mut local_layer_index = vec![vec![Vec::new(); num_channels]; segmentation.len()];
    for channel_idx in (1..num_channels).filter(|&channel_idx| mixed_mgr.is_mixed(channel_idx as u32, num_physical)) {
        let mut active_components: Vec<TrackedMixedZoneComponent> = Vec::new();
        for (layer_id, layer_segmentation) in segmentation.iter().enumerate() {
            let mut next_components = Vec::new();
            for component in &layer_segmentation[channel_idx] {
                if component.is_empty() {
                    local_layer_index[layer_id][channel_idx].push(-1);
                    continue;
                }
                let bbox = get_extents(std::slice::from_ref(component));
                let touching = active_components.iter().filter(|active| active.bbox.overlap(&bbox) && active.mask.overlaps(component));
                let start_layer = touching.map(|active| active.start_layer).min().unwrap_or(layer_id);
                local_layer_index[layer_id][channel_idx].push((layer_id - start_layer) as i32);
                next_components.push(TrackedMixedZoneComponent { mask: component.clone(), bbox, start_layer });
            }
            active_components = next_components;
        }
    }
    local_layer_index
}
