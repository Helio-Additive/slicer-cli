//! The Local-Z passes of a layer (GCode.cpp:4112-4415, 5602-5815, 5981-6078 and 6254-6708): the walls, and on demand the
//! fills, inside the masks of a mixed filament are cut out of the layer and printed before it, in passes of their own height
//! with one filament each.

use super::process_layer::{flattened, object_islands_by_extruder, ByExtruder, IslandFinder};
use super::{ExportResult, GCode, LayerToPrint};
use crate::clipper_utils::{diff_pl, intersection_pl};
use crate::config_access::ConfigAccess;
use crate::local_z_order_optimizer::{schedule, sort_passes, PassRef};
use crate::print::local_z::{compensated_masks_by_extruder, local_z_compensate_masks, merged};
use crate::print::{object_config, EntityPlace, PrintInstance};
use crate::print_object_slice::local_z_plan::{LocalZPlan, SubLayerPlan};
use libslic3r::config::{ConfigBase, ConfigOptionBool};
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionPath, ExtrusionRole};
use libslic3r::geometry::{foot_pt, ExPolygons, Point, Polyline};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use std::collections::HashMap;

/// `LOCAL_Z_BASE_MASK_EXPAND_MM` 0.04, scaled: smaller than what a pass gets around its mask, to guarantee a slight overlap
/// instead of a moat at the boundary.
const LOCAL_Z_BASE_MASK_EXPAND: f32 = 40000.;

/// `PerimeterGeneratorType::Arachne`
const PERIMETER_GENERATOR_ARACHNE: i32 = 1;

/// What is left of an island's walls or fills: always a collection of paths.
pub(super) struct Clipped {
    pub entity: ExtrusionEntityType,
    /// `ExtrusionEntity::inset_idx` of each path, which the shared path does not have.
    pub wall_insets: Vec<i32>,
}

/// The part of an island that one filament prints in a pass
struct PassPart {
    extruder_id: u32,
    island_idx: usize,
    print_region_id: usize,
    infill: bool,
    entity: ExtrusionEntityType,
}

/// GCode.cpp:5613-5617 `struct LocalZPassBucket`
struct Pass<'a> {
    layer_to_print_idx: usize,
    plan: &'a SubLayerPlan,
    compensated_masks_by_extruder: Vec<ExPolygons>,
    num_islands: usize,
    parts: Vec<PassPart>,
}

/// The passes of the layers with one print_z, and what they leave of the extrusions they were cut out of.
#[derive(Default)]
pub(super) struct LocalZPasses<'a> {
    passes: Vec<Pass<'a>>,
    /// `None` for an island the passes print whole
    pub base: HashMap<EntityPlace, Option<Clipped>>,
}

/// The two ways `clip_extrusion_collection_for_local_z` is called
enum Cut<'m> {
    Pass { include_masks: &'m ExPolygons, flow_height: f64 },
    Base { exclude_masks: &'m ExPolygons },
}

impl Cut<'_> {
    /// GCode.cpp:4112-4145 `append_clipped_path`
    fn clip(&self, src_path: &ExtrusionPath) -> Vec<ExtrusionPath> {
        let subject = std::slice::from_ref(&src_path.polyline);
        let segments = match self {
            Cut::Pass { include_masks, .. } => intersection_pl(subject, &include_masks[..]),
            Cut::Base { exclude_masks } => diff_pl(subject, &exclude_masks[..]),
        };
        let valid = segments.into_iter().filter(|segment| segment.points.len() >= 2);
        valid.map(|segment| self.with_flow_height(ExtrusionPath::from_polyline_and(segment, src_path))).collect()
    }

    /// GCode.cpp:4112-4122 `apply_local_z_flow_height_override`
    fn with_flow_height(&self, mut path: ExtrusionPath) -> ExtrusionPath {
        if let &Cut::Pass { flow_height, .. } = self {
            if flow_height > EPSILON {
                if path.height > EPSILON {
                    path.mm3_per_mm *= flow_height / path.height;
                }
                path.height = flow_height as f32 as f64;
            }
        }
        path
    }
}

/// `(a - b).cast<double>().squaredNorm()`
fn distance2(a: &Point, b: &Point) -> f64 {
    let (x, y) = ((a.x - b.x) as f64, (a.y - b.y) as f64);
    x * x + y * y
}

/// The place of the smallest one, the first of equal ones.
fn nearest(distances: impl Iterator<Item = f64>) -> Option<(usize, f64)> {
    distances.enumerate().min_by(|(_, lhs), (_, rhs)| lhs.total_cmp(rhs))
}

/// GCode.cpp:4147-4157 `local_z_polyline_distance2_to_point`. A clipped path has two points or more.
fn polyline_distance2_to_point(polyline: &Polyline, point: &Point) -> f64 {
    let (index, projected) = foot_pt(&polyline.points, point);
    if index >= 0 {
        distance2(&projected, point)
    } else {
        f64::MAX
    }
}

/// GCode.cpp:4159-4243 `local_z_order_clipped_paths_for_seam`. Local-Z turns closed loops into open clipped fragments. Start
/// the fragment batch at the original seam anchor when possible so previewed restarts stay aligned.
fn order_clipped_paths_for_seam(mut paths: Vec<ExtrusionPath>, seam_anchor: Point) -> Vec<ExtrusionPath> {
    let anchor_eps = 0.02 / scaling_factor();
    let mut ordered: Vec<ExtrusionPath> = Vec::with_capacity(paths.len() + 1);

    let anchor = nearest(paths.iter().map(|path| polyline_distance2_to_point(&path.polyline, &seam_anchor)));
    if let Some((anchor_idx, _)) = anchor.filter(|&(_, anchor_d2)| anchor_d2 <= anchor_eps * anchor_eps) {
        let anchor_path = paths.remove(anchor_idx);
        let (mut head, mut tail) = (Polyline::default(), Polyline::default());
        anchor_path.polyline.split_at_point(&mut seam_anchor.clone(), &mut head, &mut tail);
        if tail.points.len() >= 2 {
            ordered.push(ExtrusionPath::from_polyline_and(tail, &anchor_path));
        }
        if head.points.len() >= 2 {
            let mut head_path = ExtrusionPath::from_polyline_and(head, &anchor_path);
            if head_path.can_reverse {
                head_path.reverse();
            }
            ordered.push(head_path);
        }
    }

    while !paths.is_empty() {
        let current_pos = ordered.last().map_or(seam_anchor, |path| path.last_point());
        // The ends in the order the C++ looks at them: the start of a path, then its end if it can be turned.
        let ends = paths.iter().flat_map(|path| {
            let last_d2 = if path.can_reverse { distance2(&path.last_point(), &current_pos) } else { f64::INFINITY };
            [distance2(&path.first_point(), &current_pos), last_d2]
        });
        let (best_end, _) = nearest(ends).expect("there are paths left");
        let mut next_path = paths.remove(best_end / 2);
        if best_end % 2 == 1 {
            next_path.reverse();
        }
        ordered.push(next_path);
    }
    ordered
}

impl Pass<'_> {
    /// `LocalZPassBucket::by_extruder`
    fn by_extruder(&self, num_layers: usize, num_print_regions: usize) -> ByExtruder<'_> {
        let mut by_extruder = ByExtruder::new();
        for part in &self.parts {
            let ExtrusionEntityType::Collection(collection) = &part.entity else { continue };
            let islands = object_islands_by_extruder(&mut by_extruder, part.extruder_id, self.layer_to_print_idx, num_layers, self.num_islands);
            islands[part.island_idx].region(part.print_region_id, num_print_regions).append(part.infill, &part.entity, collection, None);
        }
        by_extruder
    }
}

impl<'a> GCode<'a> {
    /// GCode.cpp:4330-4415 `clip_extrusion_collection_for_local_z`, with `local_z_loop_seam_placer` (5943-5956)
    fn clip_extrusion_collection_for_local_z(&self, source: &ExtrusionEntityCollection, cut: &Cut<'_>, layer_to_print: &LayerToPrint<'a>) -> Option<Clipped> {
        let object = &self.print.objects()[layer_to_print.object_idx];
        // The paths of the Arachne generator know the number of their wall (PerimeterGenerator.cpp:512-546), those of the
        // classic one do not: only its loops do (257).
        let paths_have_inset = object_config(object).int("wall_generator") == PERIMETER_GENERATOR_ARACHNE;
        let mut entities = Vec::new();
        let mut wall_insets = Vec::new();
        for entity in flattened(source) {
            let (clipped_paths, inset_idx) = match entity {
                ExtrusionEntityType::Path(path) => (cut.clip(path), -1),
                ExtrusionEntityType::MultiPath(multi_path) => (multi_path.paths.iter().flat_map(|path| cut.clip(path)).collect(), multi_path.inset_idx),
                ExtrusionEntityType::Loop(extrusion_loop) => (self.clip_loop_for_local_z(extrusion_loop, cut, layer_to_print), extrusion_loop.inset_idx),
                ExtrusionEntityType::Collection(_) => continue,
            };
            wall_insets.resize(wall_insets.len() + clipped_paths.len(), if paths_have_inset { inset_idx } else { -1 });
            entities.extend(clipped_paths.into_iter().map(ExtrusionEntityType::Path));
        }
        if entities.is_empty() {
            return None;
        }
        let mut out = ExtrusionEntityCollection::default();
        out.no_sort = source.no_sort;
        out.entities = entities;
        Some(Clipped { entity: ExtrusionEntityType::Collection(Box::new(out)), wall_insets })
    }

    fn clip_loop_for_local_z(&self, extrusion_loop: &ExtrusionLoop, cut: &Cut<'_>, layer_to_print: &LayerToPrint<'a>) -> Vec<ExtrusionPath> {
        let clip_paths = |paths: &[ExtrusionPath]| paths.iter().flat_map(|path| cut.clip(path)).collect();
        let Some(layer) = layer_to_print.object_layer.filter(|_| !extrusion_loop.paths.is_empty() && !self.m_config.boolean("spiral_mode")) else {
            return clip_paths(&extrusion_loop.paths);
        };
        let mut seam_loop = extrusion_loop.clone();
        let seam_reference = if self.last_pos_defined() { self.last_pos() } else { seam_loop.first_point() };
        let object_idx = layer_to_print.object_idx;
        self.m_seam_placer.place_seam(&self.print.objects()[object_idx], object_idx, layer, &mut seam_loop, seam_reference, &mut f32::MIN.clone());
        order_clipped_paths_for_seam(clip_paths(&seam_loop.paths), seam_loop.first_point())
    }

    /// Whether a layer has passes (GCode.cpp:5775-5793).
    pub(super) fn has_local_z_passes(&self, layers: &[LayerToPrint<'a>]) -> bool {
        let objects = self.print.objects();
        layers.iter().any(|l| l.object_layer.is_some_and(|layer| !LocalZPlan::passes(&objects[l.object_idx], layer).is_empty()))
    }

    /// GCode.cpp:5638-5774 and 5981-6078
    pub(super) fn collect_local_z_passes(&self, layers: &[LayerToPrint<'a>]) -> LocalZPasses<'a> {
        let print = self.print;
        let with_infill = print.full_print_config().boolean("dithering_local_z_infill");
        let mut all = LocalZPasses::default();
        for (layer_to_print_idx, layer_to_print) in layers.iter().enumerate() {
            let Some(layer) = layer_to_print.object_layer else { continue };
            let plans = LocalZPlan::passes(&print.objects()[layer_to_print.object_idx], layer);
            let mut passes: Vec<Pass<'a>> = plans
                .iter()
                .map(|plan| Pass {
                    layer_to_print_idx,
                    plan,
                    compensated_masks_by_extruder: compensated_masks_by_extruder(plan),
                    num_islands: layer.lslices.len() + 1,
                    parts: Vec::new(),
                })
                .filter(|pass| pass.compensated_masks_by_extruder.iter().any(|masks| !masks.is_empty()))
                .collect();
            if passes.is_empty() {
                continue;
            }
            let raw_mixed_masks_union = merged(plans.iter().flat_map(|plan| &plan.painted_masks_by_extruder).flatten().cloned().collect());
            let base_exclude_source = if raw_mixed_masks_union.is_empty() {
                merged(passes.iter().flat_map(|pass| &pass.compensated_masks_by_extruder).flatten().cloned().collect())
            } else {
                raw_mixed_masks_union
            };
            let base_exclude_masks = local_z_compensate_masks(&base_exclude_source, LOCAL_Z_BASE_MASK_EXPAND);

            let island_finder = IslandFinder::new(layer);
            for layerm in layer.regions() {
                let print_region_id = layerm.region().print_region_id() as usize;
                for infill in if with_infill { &[true, false][..] } else { &[false] } {
                    let source = if *infill { &layerm.fills } else { print.perimeters(layerm) };
                    for ee in &source.entities {
                        let ExtrusionEntityType::Collection(extrusions) = ee else { continue };
                        if extrusions.entities.is_empty() {
                            continue;
                        }
                        for pass in &mut passes {
                            for (extruder_id, include_masks) in pass.compensated_masks_by_extruder.iter().enumerate().filter(|(_, masks)| !masks.is_empty()) {
                                let cut = Cut::Pass { include_masks, flow_height: pass.plan.flow_height };
                                let Some(clipped) = self.clip_extrusion_collection_for_local_z(extrusions, &cut, layer_to_print) else { continue };
                                pass.parts.push(PassPart {
                                    extruder_id: extruder_id as u32,
                                    island_idx: island_finder.island_of(&clipped.entity),
                                    print_region_id,
                                    infill: *infill,
                                    entity: clipped.entity,
                                });
                            }
                        }
                        let cut = Cut::Base { exclude_masks: &base_exclude_masks };
                        all.base.insert(print.entity_place(extrusions), self.clip_extrusion_collection_for_local_z(extrusions, &cut, layer_to_print));
                    }
                }
            }
            all.passes.extend(passes.into_iter().filter(|pass| !pass.parts.is_empty()));
        }
        all
    }

    /// GCode.cpp:6254-6708
    #[allow(clippy::too_many_arguments)]
    pub(super) fn extrude_local_z_passes(
        &mut self,
        gcode: &mut String,
        passes: &LocalZPasses<'a>,
        layers: &[LayerToPrint<'a>],
        ordering: Option<&[PrintInstance<'a>]>,
        single_object_instance_idx: Option<usize>,
        nominal_layer_z: f64,
        first_layer: bool,
        has_wipe_tower: bool,
    ) -> ExportResult<()> {
        if passes.passes.is_empty() {
            return Ok(());
        }
        *gcode += "; local-z phase-b path passes begin\n";
        let num_print_regions = self.print.num_print_regions();
        let mut by_extruder_of_passes: Vec<(PassRef<'_>, ByExtruder<'_>)> = passes
            .passes
            .iter()
            .map(|pass| {
                let by_extruder = pass.by_extruder(layers.len(), num_print_regions);
                (PassRef { layer_to_print_idx: pass.layer_to_print_idx, plan: pass.plan, extruders: by_extruder.keys().copied().collect() }, by_extruder)
            })
            .collect();
        sort_passes(&mut by_extruder_of_passes, |(pass, _)| pass);
        let (pass_refs, by_extruder_of_passes): (Vec<_>, Vec<_>) = by_extruder_of_passes.into_iter().unzip();

        let start_extruder = self.m_writer.extruder().map(|extruder| extruder.id());
        for phase in schedule(&pass_refs, start_extruder) {
            if has_wipe_tower {
                *gcode += &self.wipe_tower_local_z_tool_change(phase.extruder_id, nominal_layer_z)?;
                // Local-Z phase-b uses the wipe tower outside the normal per-layer extruder loop, so mirror the usual toolchange
                // bookkeeping here. This forces the next object path to refresh WIDTH/HEIGHT tags after prime tower G-code,
                // keeping the preview in sync with the actual local-Z pass height.
                self.m_last_processor_extrusion_role = ExtrusionRole::WipeTower;
            } else {
                *gcode += &self.set_extruder(phase.extruder_id, phase.print_z, false);
            }
            for pass_idx in phase.passes {
                let objects_by_extruder = &by_extruder_of_passes[pass_idx][&phase.extruder_id];
                let pass_z = pass_refs[pass_idx].plan.print_z + self.m_config.float("z_offset");
                let (saved_nominal_z, saved_last_layer_z) = (self.m_nominal_z, self.m_last_layer_z);
                // Ensure all travel/lift logic inside this pass references the micro-pass Z, not the base layer nominal Z.
                self.m_nominal_z = pass_z;
                self.m_last_layer_z = pass_z as f32;
                if (self.m_writer.get_position().z - pass_z).abs() > EPSILON {
                    *gcode += &self.retract_default();
                    *gcode += &self.m_writer.travel_to_z(pass_z, "Local-Z path pass", false);
                }
                if (self.m_writer.get_position().z - pass_z).abs() > EPSILON {
                    *gcode += &self.m_writer.travel_to_z(pass_z, "Local-Z pass z restore", false);
                }
                for instance_to_print in self.sort_print_object_instances(objects_by_extruder.len(), layers, ordering, single_object_instance_idx) {
                    let inst = &instance_to_print.instance;
                    let layer_to_print = &layers[instance_to_print.layer_id];
                    self.m_config.apply(object_config(inst.print_object), true);
                    self.m_layer = layer_to_print.layer();
                    self.m_layer_object_idx = inst.object_idx;
                    self.m_object_layer_over_raft =
                        layer_to_print.object_layer.is_some_and(|layer| layer.id() > 0 && crate::print::raft_layers(inst.print_object) == layer.id());
                    // Local-Z phase-b emits many short micro-passes. Avoid-crossing travel planning is expensive and fragile on
                    // these fragments, so keep travel simple here.
                    let saved_reduce_crossing_wall = self.m_config.boolean("reduce_crossing_wall");
                    self.m_config.set_key_value("reduce_crossing_wall", Box::new(ConfigOptionBool::with_value(false)));
                    self.m_avoid_crossing_perimeters.disable_once();
                    self.start_object_copy(inst);

                    for island in &objects_by_extruder[instance_to_print.layer_id].islands {
                        *gcode += &self.extrude_perimeters(&island.by_region, first_layer, false)?;
                        *gcode += &self.extrude_infill(&island.by_region, false)?;
                        *gcode += &self.extrude_perimeters(&island.by_region, first_layer, true)?;
                        *gcode += &self.extrude_infill(&island.by_region, true)?;
                    }
                    self.m_config.set_key_value("reduce_crossing_wall", Box::new(ConfigOptionBool::with_value(saved_reduce_crossing_wall)));
                }
                self.m_nominal_z = saved_nominal_z;
                self.m_last_layer_z = saved_last_layer_z;
            }
        }

        if (self.m_writer.get_position().z - nominal_layer_z).abs() > EPSILON {
            *gcode += &self.retract_default();
            *gcode += &self.m_writer.travel_to_z(nominal_layer_z, "Local-Z return to nominal layer", false);
        }
        *gcode += "; local-z phase-b path passes end\n";
        Ok(())
    }
}
