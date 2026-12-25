//! PerimeterGenerator.cpp: the classic walls. The Arachne walls are in [`crate::perimeter_generator_arachne`], the
//! counterbore holes in [`crate::perimeter_generator_no_bridge`]. The extra walls on overhangs are Snapmaker Orca's text
//! (`libslic3r_snapmaker::perimeter_generator_extra`).

use crate::clipper_utils::*;
use crate::fuzzy_skin::{apply_fuzzy_skin_extrusion, group_region_by_fuzzify, FuzzySkinConfig};
use crate::print_config::enums::{ArcFittingMode, BrimType, WallDirection};
use crate::print_config::get_extruder_index;
use crate::variable_width::variable_width;
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::arachne::utils::extrusion_junction::ExtrusionJunction;
use libslic3r::arachne::utils::extrusion_line::{to_thick_polyline, ExtrusionLine};
use libslic3r::clipper::JoinType;
use libslic3r::clipper_utils::cpp::{CLIPPER_SAFETY_OFFSET, Offset2Ex, OffsetEx, OffsetPolyline, DEFAULT_LINE_JOIN_TYPE, DEFAULT_LINE_MITER_LIMIT};
use libslic3r::clipper_utils::{clip_clipper_polygons_with_subject_bbox_expolygons, clip_clipper_polygons_with_subject_bbox_polygons};
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionPath, ExtrusionRole};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::total_length_polylines;
use libslic3r::geometry::{get_extents, BoundingBox, ExPolygon, ExPolygons, Line, Point, Polygon, Polygons, Polyline, ThickPolylines};
use libslic3r::libslic3r::PointRound;
use libslic3r::overhang_detector::extrusion_paths_append;
use libslic3r::perimeter_generator::{entity_reverse_inplace, pg_thick_polyline, pgcu::simplify_p};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::surface::{Surface, SurfaceType};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::*;
use libslic3r_snapmaker::perimeter_generator::{
    bbox_offset_scaled_epsilon, clip_to_bbox, detect_steep_overhang, medial_axis, percent_abs_value, polygons_covered_by_width, reverse_entities, sandwich_order,
    union_ex_2, wall_sequence, Entity, OVERHANG_SAMPLING_NUMBER,
};
use libslic3r_snapmaker::perimeter_generator_extra::generate_extra_perimeters_over_overhangs;

/// PrintConfig.hpp:482 `enum class PerimeterGeneratorType`
const PERIMETER_GENERATOR_TYPE_ARACHNE: i32 = 1;
/// libslic3r.h:98
const EXTERNAL_INFILL_MARGIN: f64 = 3.;

/// PerimeterGenerator.cpp:45
const NARROW_LOOP_LENGTH_THRESHOLD: f64 = 10.;
//BBS: when the width of expolygon is smaller than
//ext_perimeter_width + ext_perimeter_spacing  * (1 - SMALLER_EXT_INSET_OVERLAP_TOLERANCE),
//we think it's small detail area and will generate smaller line width for it
/// PerimeterGenerator.cpp:49
const SMALLER_EXT_INSET_OVERLAP_TOLERANCE: f64 = 0.22;

/// PerimeterGenerator.cpp:55-85 `class PerimeterGeneratorLoop`: hierarchy of perimeters.
#[derive(Debug, Clone)]
struct PerimeterGeneratorLoop {
    /// Polygon of this contour.
    polygon: Polygon,
    /// Is it a contour or a hole?
    is_contour: bool,
    /// BBS: is perimeter using smaller width
    is_smaller_width_perimeter: bool,
    /// Depth in the hierarchy. External perimeter has depth = 0. An external perimeter could be both a contour and a hole.
    depth: u16,
    /// ORCA: an external hole perimeter touching the next outer wall all around, with nothing between them.
    /// E.g. a 1mm tube wall with 0.5mm walls: 2 lines, the contour's outer wall and the hole's.
    is_thin_wall_hole: bool,
    /// ORCA: an external hole perimeter with no room for an inner wall beside it, at most gap fill. Every thin wall
    /// hole is one, and so is e.g. a 1.5mm tube wall with 0.5mm walls: 3 lines, the two outer walls and gap fill
    /// between them. A 2mm tube wall has room for an inner wall a side and is not. Only set for Inner/Outer/Inner.
    is_narrow_wall_hole: bool,
    /// Children contour, may be both CCW and CW oriented (outer contours or holes).
    children: Vec<PerimeterGeneratorLoop>,
}

type PerimeterGeneratorLoops = Vec<PerimeterGeneratorLoop>;

impl PerimeterGeneratorLoop {
    fn new(polygon: &Polygon, depth: usize, is_contour: bool, is_smaller_width_perimeter: bool) -> Self {
        Self {
            polygon: polygon.clone(),
            is_contour,
            is_smaller_width_perimeter,
            depth: depth as u16,
            is_thin_wall_hole: false,
            is_narrow_wall_hole: false,
            children: Vec::new(),
        }
    }

    /// External perimeter. It may be CCW or CW oriented (outer contour or hole contour).
    fn is_external(&self) -> bool {
        self.depth == 0
    }

    /// PerimeterGenerator.cpp:3168-3177: an island, which may have holes, but it does not have another internal island.
    fn is_internal_contour(&self) -> bool {
        // An internal contour is a contour containing no other contours
        self.is_contour && !self.children.iter().any(|l| l.is_contour)
    }
}

/// PerimeterGenerator.hpp:84-188 `class PerimeterGenerator`
pub struct PerimeterGenerator<'a> {
    // Inputs:
    pub slices: &'a [Surface],
    /// The configuration and the slices of every region of `compatible_regions`.
    pub compatible_regions: Vec<(&'a DynamicPrintConfig, &'a [Surface])>,
    pub upper_slices: Option<&'a ExPolygons>,
    /// `interface_shells` reads it; the caller fills it only then.
    pub upper_slices_same_region: Option<&'a [Surface]>,
    pub lower_slices: Option<&'a ExPolygons>,
    pub layer_height: f64,
    pub layer_id: i32,
    pub slice_z: f64,
    pub perimeter_flow: Flow,
    pub ext_perimeter_flow: Flow,
    pub overhang_flow: Flow,
    pub solid_infill_flow: Flow,
    pub config: &'a DynamicPrintConfig,
    pub object_config: &'a DynamicPrintConfig,
    pub print_config: &'a DynamicPrintConfig,
    // Outputs:
    /// One collection per island.
    pub loops: Vec<ExtrusionEntityCollection>,
    pub gap_fill: Vec<ExtrusionEntityType>,
    pub fill_surfaces: Vec<Surface>,
    pub fill_no_overlap: ExPolygons,

    pub smaller_ext_perimeter_flow: Flow,
    pub m_lower_polygons_series: Vec<Polygons>,
    pub m_external_lower_polygons_series: Vec<Polygons>,
    pub m_smaller_external_lower_polygons_series: Vec<Polygons>,

    pub has_fuzzy_skin: bool,
    pub has_fuzzy_hole: bool,
    pub regions_by_fuzzify: Vec<(FuzzySkinConfig, ExPolygons)>,
    /// Area resting on the layer below, where fuzzy skin is allowed. Unset means no restriction.
    pub fuzzy_supported_area: Option<ExPolygons>,

    pub m_spiral_vase: bool,
    pub m_scaled_resolution: f64,
    pub m_model_rotation_rad: f64,
    pub m_ext_mm3_per_mm: f64,
    pub m_mm3_per_mm: f64,
    pub m_mm3_per_mm_overhang: f64,
    pub m_ext_mm3_per_mm_smaller_width: f64,
    pub m_lower_slices_polygons: Polygons,
}

fn mm3_per_mm(flow: &Flow) -> f64 {
    flow.mm3_per_mm().expect("Flow::mm3_per_mm()")
}

/// PerimeterGenerator.cpp:1354-1382 `static void reorient_perimeters(ExtrusionEntityCollection &entities, bool
/// steep_overhang_contour, bool steep_overhang_hole, bool reverse_internal_only)`: reorient loop direction.
pub(crate) fn reorient_perimeters(entities: &mut [Entity], steep_overhang_contour: bool, steep_overhang_hole: bool, reverse_internal_only: bool) {
    if steep_overhang_hole || steep_overhang_contour {
        for e in entities {
            if let ExtrusionEntityType::Loop(eloop) = &mut e.entity {
                // Only reverse when needed
                let need_reverse = if eloop.loop_role.contains(ExtrusionLoopRole::PERIMETER_HOLE) { steep_overhang_hole } else { steep_overhang_contour };

                let is_external = reverse_internal_only && eloop.paths.iter().any(|path| path.role == ExtrusionRole::ExternalPerimeter);

                if need_reverse && !is_external {
                    eloop.reverse();
                }
            }
        }
    }
}

impl<'a> PerimeterGenerator<'a> {
    /// PerimeterGenerator.hpp:124-161, the constructor. The other inputs are set on the members.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        slices: &'a [Surface],
        compatible_regions: Vec<(&'a DynamicPrintConfig, &'a [Surface])>,
        layer_height: f64,
        slice_z: f64,
        flow: Flow,
        config: &'a DynamicPrintConfig,
        object_config: &'a DynamicPrintConfig,
        print_config: &'a DynamicPrintConfig,
        spiral_mode: bool,
        model_rotation_rad: f64,
    ) -> Self {
        let resolution = print_config.float("resolution");
        Self {
            slices,
            compatible_regions,
            upper_slices: None,
            upper_slices_same_region: None,
            lower_slices: None,
            layer_height,
            layer_id: -1,
            slice_z,
            perimeter_flow: flow.clone(),
            ext_perimeter_flow: flow.clone(),
            overhang_flow: flow.clone(),
            solid_infill_flow: flow.clone(),
            config,
            object_config,
            print_config,
            loops: Vec::new(),
            gap_fill: Vec::new(),
            fill_surfaces: Vec::new(),
            fill_no_overlap: ExPolygons::new(),
            smaller_ext_perimeter_flow: flow,
            m_lower_polygons_series: Vec::new(),
            m_external_lower_polygons_series: Vec::new(),
            m_smaller_external_lower_polygons_series: Vec::new(),
            has_fuzzy_skin: false,
            has_fuzzy_hole: false,
            regions_by_fuzzify: Vec::new(),
            fuzzy_supported_area: None,
            m_spiral_vase: spiral_mode,
            m_scaled_resolution: scale_(if resolution > libslic3r::libslic3r::EPSILON { resolution } else { libslic3r::libslic3r::EPSILON }),
            m_model_rotation_rad: model_rotation_rad,
            m_ext_mm3_per_mm: -1.,
            m_mm3_per_mm: -1.,
            m_mm3_per_mm_overhang: -1.,
            m_ext_mm3_per_mm_smaller_width: -1.,
            m_lower_slices_polygons: Polygons::new(),
        }
    }

    /// `print_config->nozzle_diameter.get_at(config->outer_wall_filament_id - 1)`
    pub(crate) fn wall_nozzle_diameter(&self) -> f64 {
        self.print_config.float_at("nozzle_diameter", self.config.int("outer_wall_filament_id").wrapping_sub(1) as usize)
    }

    /// `layer_id > object_config->raft_layers`
    pub(crate) fn above_first_object_layer(&self) -> bool {
        self.layer_id > self.object_config.int("raft_layers")
    }

    /// The `fill_surfaces->append(expolygons, stInternal)` of the C++.
    pub(crate) fn append_fill_surfaces(&mut self, expolygons: &[ExPolygon]) {
        self.fill_surfaces.extend(expolygons.iter().map(|e| Surface::new(SurfaceType::Internal, e.clone())));
    }

    /// `config->gap_infill_speed.get_at(get_extruder_index(*print_config, config->outer_wall_filament_id - 1)) > 0`
    fn has_gap_fill(&self) -> bool {
        let filament = self.config.int("outer_wall_filament_id").wrapping_sub(1);
        self.config.float_at("gap_infill_speed", get_extruder_index(self.print_config, filament as u32) as usize) > 0.
    }

    /// `upper_slices_same_region` with `interface_shells`, else `upper_slices`, clipped to the box of the island.
    pub(crate) fn upper_slices_clipped(&self, bbox: &BoundingBox) -> Polygons {
        if self.object_config.boolean("interface_shells") {
            let upper_slicer_same_region: ExPolygons =
                self.upper_slices_same_region.expect("interface_shells: the slices of the region above").iter().map(|s| s.expolygon.clone()).collect();
            clip_to_bbox(&upper_slicer_same_region, bbox)
        } else {
            clip_to_bbox(self.upper_slices.expect("a layer above"), bbox)
        }
    }

    /// PerimeterGenerator.cpp:798-905 `void PerimeterGenerator::split_top_surfaces(const ExPolygons &orig_polygons,
    /// ExPolygons &top_fills, ExPolygons &non_top_polygons, ExPolygons &fill_clip) const`. Returns `non_top_polygons`.
    fn split_top_surfaces(&self, orig_polygons: &ExPolygons, top_fills: &mut ExPolygons, fill_clip: &mut ExPolygons) -> ExPolygons {
        // other perimeters
        let perimeter_width = self.perimeter_flow.scaled_width();
        let perimeter_spacing = self.perimeter_flow.scaled_spacing();

        // external perimeters
        let ext_perimeter_width = self.ext_perimeter_flow.scaled_width();
        let ext_perimeter_spacing = self.ext_perimeter_flow.scaled_spacing();

        let has_gap_fill = self.has_gap_fill();
        let wall_loops = self.config.int("wall_loops") as i64;

        // split the polygons with top/not_top
        // get the offset from solid surface anchor
        let mut offset_top_surface =
            scale_(0.9 * (if wall_loops == 0 { 0. } else { unscale_((ext_perimeter_width + perimeter_spacing * (wall_loops - 1)) as f64) })) as i64;
        // if possible, try to not push the extra perimeters inside the sparse infill
        let inside = 0.9 * (if wall_loops <= 1 { 0. } else { (perimeter_spacing * (wall_loops - 1)) as f64 });
        if offset_top_surface as f64 > inside {
            offset_top_surface -= inside as i64;
        } else {
            offset_top_surface = 0;
        }
        // don't takes into account too thin areas
        // get boungding box of last
        let mut last_box = get_extents(orig_polygons);
        bbox_offset_scaled_epsilon(&mut last_box);

        // skip if the exposed area is smaller than "min_width_top_surface"
        let min_width_top_surface = f64::max(
            ext_perimeter_spacing as f64 / 2. + 10.,
            scale_(self.config.float_or_percent("min_width_top_surface").get_abs_value(unscale_(perimeter_width as f64))),
        );

        // get the Polygons upper the polygon this layer
        let upper_polygons_series_clipped = offset(self.upper_slices_clipped(&last_box).as_slice(), min_width_top_surface as f32);

        // set the clip to a virtual "second perimeter"
        *fill_clip = offset_ex(orig_polygons.as_slice(), -(ext_perimeter_spacing as f64) as f32);
        // get the real top surface
        let mut bridge_checker = ExPolygons::new();
        let nozzle_diameter = self.wall_nozzle_diameter();
        // Check whether surface be bridge or not
        if let Some(lower_slices) = self.lower_slices {
            // BBS: get the Polygons below the polygon this layer
            let lower_polygons_series_clipped = clip_to_bbox(lower_slices, &last_box);
            let bridge_offset = f64::max(ext_perimeter_spacing as f64, perimeter_width as f64);
            // SoftFever: improve bridging
            let bridge_margin = f32::min(scale_(BRIDGE_INFILL_MARGIN) as f32, scale_(nozzle_diameter * BRIDGE_INFILL_MARGIN / 0.4) as f32);
            bridge_checker = offset_ex(
                diff_ex_safety(orig_polygons.as_slice(), lower_polygons_series_clipped.as_slice()).as_slice(),
                (1.5f64.mul_add(bridge_offset, bridge_margin as f64) + perimeter_spacing as f64 / 2.) as f32,
            );
        }
        let delete_bridge = diff_ex_safety(orig_polygons.as_slice(), bridge_checker.as_slice());

        let mut top_polygons = diff_ex_safety(delete_bridge.as_slice(), upper_polygons_series_clipped.as_slice());
        // get the not-top surface, from the "real top" but enlarged by external_infill_margin (and the
        // min_width_top_surface we removed a bit before)
        let temp_gap = diff_ex(top_polygons.as_slice(), fill_clip.as_slice());
        let inner_polygons = diff_ex_safety(
            orig_polygons.as_slice(),
            offset_ex(top_polygons.as_slice(), (offset_top_surface as f64 + min_width_top_surface - ext_perimeter_spacing as f64 / 2.) as f32).as_slice(),
        );
        // get the enlarged top surface, by using inner_polygons instead of upper_slices, and clip it for it to be exactly
        // the polygons to fill.
        top_polygons = diff_ex_safety(fill_clip.as_slice(), inner_polygons.as_slice());
        // increase by half peri the inner space to fill the frontier between last and stored.
        *top_fills = union_ex_2(top_fills, &top_polygons);
        //set the clip to the external wall but go back inside by infill_extrusion_width/2 to be sure the extrusion won't go outside even with a 100% overlap.
        let mut infill_spacing_unscaled = self.config.float_or_percent("sparse_infill_line_width").get_abs_value(nozzle_diameter);
        if infill_spacing_unscaled == 0. {
            infill_spacing_unscaled = Flow::auto_extrusion_width(FlowRole::Infill, nozzle_diameter as f32 as f64);
        }
        *fill_clip = offset_ex(orig_polygons.as_slice(), (ext_perimeter_spacing as f64 / 2. - scale_(infill_spacing_unscaled / 2.)) as f32);

        let mut non_top_polygons = intersection_ex(inner_polygons.as_slice(), orig_polygons.as_slice());
        if has_gap_fill {
            non_top_polygons = union_ex_2(&non_top_polygons, &temp_gap);
        }
        non_top_polygons
    }

    /// PerimeterGenerator.cpp:131-306 `static ExtrusionEntityCollection traverse_loops(const PerimeterGenerator
    /// &perimeter_generator, const PerimeterGeneratorLoops &loops, ThickPolylines &thin_walls, bool &steep_overhang_contour,
    /// bool &steep_overhang_hole)`
    fn traverse_loops(&self, loops: &[PerimeterGeneratorLoop], thin_walls: &mut ThickPolylines, steep_overhang_contour: &mut bool, steep_overhang_hole: &mut bool) -> Vec<Entity> {
        // loops is an arrayref of ::Loop objects
        // turn each one into an ExtrusionLoop object
        let mut coll: Vec<ExtrusionEntityType> = Vec::new();

        // Detect steep overhangs
        let overhangs_reverse = self.config.boolean("overhang_reverse") && self.layer_id % 2 == 1; // Only calculate overhang degree on even (from GUI POV) layers

        for loop_ in loops {
            let is_external = loop_.is_external();
            let role = if is_external { ExtrusionRole::ExternalPerimeter } else { ExtrusionRole::Perimeter };
            let loop_role = if loop_.is_internal_contour() {
                // Note that we set loop role to ContourInternalPerimeter
                // also when loop is both internal and external (i.e.
                // there's only one contour loop).
                ExtrusionLoopRole::CONTOUR_INTERNAL_PERIMETER
            } else if loop_.is_contour {
                ExtrusionLoopRole::DEFAULT
            } else {
                ExtrusionLoopRole::PERIMETER_HOLE
            };

            // BBS: get lower polygons series, width, mm3_per_mm
            let (lower_polygons_series, extrusion_mm3_per_mm, extrusion_width) = if is_external {
                if loop_.is_smaller_width_perimeter {
                    //BBS: smaller width external perimeter
                    (&self.m_smaller_external_lower_polygons_series, self.m_ext_mm3_per_mm_smaller_width, self.smaller_ext_perimeter_flow.width())
                } else {
                    //BBS: normal external perimeter
                    (&self.m_external_lower_polygons_series, self.m_ext_mm3_per_mm, self.ext_perimeter_flow.width())
                }
            } else {
                //BBS: normal perimeter
                (&self.m_lower_polygons_series, self.m_mm3_per_mm, self.perimeter_flow.width())
            };

            // Apply fuzzy skin if it is enabled for at least some part of the polygon.
            let polygon = crate::fuzzy_skin::apply_fuzzy_skin(&loop_.polygon, self, loop_.depth as usize, loop_.is_contour);

            let mut paths: Vec<ExtrusionPath> = Vec::new();
            if self.config.boolean("detect_overhang_wall") && self.above_first_object_layer() {
                // detect overhanging/bridging perimeters

                // get non 100% overhang paths by intersecting this loop with the grown lower slices
                // prepare grown lower layer slices for overhang detection
                let mut bbox = BoundingBox::from_points(&polygon.points);
                bbox_offset_scaled_epsilon(&mut bbox);

                // Always reverse extrusion if use fuzzy skin: https://github.com/SoftFever/OrcaSlicer/pull/2413#issuecomment-1769735357
                if overhangs_reverse && self.has_fuzzy_skin {
                    if loop_.is_contour {
                        *steep_overhang_contour = true;
                    } else if self.has_fuzzy_hole {
                        *steep_overhang_hole = true;
                    }
                }
                let subject = std::slice::from_ref(&polygon);
                // Detect steep overhang
                // Skip the check if we already found steep overhangs
                let found_steep_overhang = if loop_.is_contour { *steep_overhang_contour } else { *steep_overhang_hole };
                if overhangs_reverse && !found_steep_overhang {
                    detect_steep_overhang(
                        self.config,
                        loop_.is_contour,
                        &bbox,
                        extrusion_width,
                        &|limiton_polygons| !diff_pl(subject, limiton_polygons.as_slice()).is_empty(),
                        self.lower_slices,
                        steep_overhang_contour,
                        steep_overhang_hole,
                    );
                }

                let lower_polygons_series_clipped =
                    clip_clipper_polygons_with_subject_bbox_polygons(lower_polygons_series.last().expect("a layer above the raft has lower slices"), &bbox);

                let inside_polines = intersection_pl(subject, lower_polygons_series_clipped.as_slice());

                let remain_polines = diff_pl(subject, lower_polygons_series_clipped.as_slice());

                if !inside_polines.is_empty() {
                    extrusion_paths_append(&mut paths, inside_polines, 0., 0, role, extrusion_mm3_per_mm, extrusion_width as f32, self.layer_height as f32);
                }

                // get 100% overhang paths by checking what parts of this loop fall
                // outside the grown lower slices (thus where the distance between
                // the loop centerline and original lower slices is >= half nozzle diameter
                if !remain_polines.is_empty() {
                    extrusion_paths_append(
                        &mut paths,
                        remain_polines,
                        0.,
                        0,
                        ExtrusionRole::OverhangPerimeter,
                        self.m_mm3_per_mm_overhang,
                        self.overhang_flow.width() as f32,
                        self.overhang_flow.height() as f32,
                    );
                }

                // Reapply the nearest point search for starting point.
                // We allow polyline reversal because Clipper may have randomly reversed polylines during clipping.
                if paths.is_empty() {
                    continue;
                }
                let start = paths[0].first_point();
                libslic3r::shortest_path::chain_and_reorder_extrusion_paths(&mut paths, Some(&start));
            } else {
                if overhangs_reverse && self.above_first_object_layer() {
                    // Always reverse if detect overhang wall is not enabled
                    *steep_overhang_contour = true;
                    *steep_overhang_hole = true;
                }

                let mut path = ExtrusionPath::new(role);
                //BBS.
                path.polyline = polygon.split_at_first_point();
                path.mm3_per_mm = extrusion_mm3_per_mm;
                path.width = extrusion_width;
                path.height = self.layer_height as f32 as f64;
                paths.push(path);
            }

            coll.push(ExtrusionEntityType::Loop(ExtrusionLoop::new(paths, loop_role)));
        }

        // Append thin walls to the nearest-neighbor search (only for first iteration)
        if !thin_walls.is_empty() {
            // Orca: apply fuzzy skin to thin walls as well
            for thin_wall in thin_walls.iter_mut() {
                // First, we convert the ThickPolyline into Arachne::ExtrusionLine so we could reuse our existing fuzzy code
                let mut el = ExtrusionLine::new(0, true);
                el.junctions.extend(thin_wall.points.iter().zip(&thin_wall.widths).map(|(p, w)| ExtrusionJunction::new(*p, *w as i64, 0)));

                // Then we fuzzy it
                apply_fuzzy_skin_extrusion(&mut el, self, true, thin_wall.is_closed());

                // Then convert the result back to ThickPolyline
                *thin_wall = to_thick_polyline(&el);
            }

            variable_width(thin_walls, ExtrusionRole::ExternalPerimeter, &self.ext_perimeter_flow, &mut coll);
            thin_walls.clear();
        }

        // Traverse children and build the final collection.
        let zero_point = Point::new(0, 0);
        let chain = libslic3r::shortest_path::chain_extrusion_entities(&coll, Some(&zero_point));
        let mut coll: Vec<Option<ExtrusionEntityType>> = coll.into_iter().map(Some).collect();
        let mut out: Vec<Entity> = Vec::new();
        for (idx, reversed) in chain {
            let mut entity = coll[idx].take().expect("an entity is chained once");
            if idx >= loops.len() {
                // This is a thin wall.
                if reversed {
                    entity_reverse_inplace(&mut entity);
                }
                out.push(Entity { entity, inset_idx: -1 });
            } else {
                let loop_ = &loops[idx];
                let children = self.traverse_loops(&loop_.children, thin_walls, steep_overhang_contour, steep_overhang_hole);

                if let ExtrusionEntityType::Loop(eloop) = &mut entity {
                    // Orca: holes run against the contour, except thin wall holes, which run with it.
                    if self.wall_direction_is_counter_clockwise() == (loop_.is_contour || loop_.is_thin_wall_hole) {
                        eloop.make_counter_clockwise();
                    } else {
                        eloop.make_clockwise();
                    }
                }
                let eloop = Entity { entity, inset_idx: loop_.depth as i32 };
                if loop_.is_contour {
                    out.extend(children);
                    out.push(eloop);
                } else {
                    out.push(eloop);
                    out.extend(children);
                }
            }
        }
        out
    }

    /// PerimeterGenerator.cpp:3203-3229 `std::vector<Polygons> PerimeterGenerator::generate_lower_polygons_series(float width)`
    pub(crate) fn generate_lower_polygons_series(&self, width: f32) -> Vec<Polygons> {
        let nozzle_diameter = self.wall_nozzle_diameter() as f32;
        let start_offset = (-0.5 * width as f64) as f32;
        let end_offset = (0.5 * nozzle_diameter as f64) as f32;

        // generate offsets
        let offset_series: [f32; 2] =
            [(start_offset as f64 + 0.5 * (end_offset - start_offset) as f64 / (OVERHANG_SAMPLING_NUMBER - 1) as f64) as f32, end_offset];
        let Some(lower_slices) = self.lower_slices else {
            return Vec::new();
        };

        // offset expolygon to generate series of polygons
        offset_series.iter().map(|o| offset(lower_slices.as_slice(), scale_(*o as f64) as f32)).collect()
    }

    /// `m_lower_slices_polygons` (PerimeterGenerator.cpp:1492-1499, 2634-2641): we consider overhang any part where the
    /// entire nozzle diameter is not supported by the lower layer, so we take lower slices and offset them by half the
    /// nozzle diameter used in the current layer.
    pub(crate) fn prepare_lower_slices_polygons(&mut self) {
        if let Some(lower_slices) = self.lower_slices {
            if self.config.boolean("detect_overhang_wall") {
                self.m_lower_slices_polygons = offset(lower_slices.as_slice(), scale_(self.wall_nozzle_diameter() / 2.) as f32);
            }
        }
    }

    /// BBS: don't simplify too much which influence arc fitting when export gcode if arc_fitting is enabled
    pub(crate) fn surface_simplify_resolution(&self) -> f64 {
        if self.print_config.int("enable_arc_fitting") == ArcFittingMode::Enabled as i32 && !self.has_fuzzy_skin {
            0.2 * self.m_scaled_resolution
        } else {
            self.m_scaled_resolution
        }
    }

    /// `config->wall_direction == WallDirection::CounterClockwise`
    pub(crate) fn wall_direction_is_counter_clockwise(&self) -> bool {
        self.config.int("wall_direction") == WallDirection::CounterClockwise as i32
    }

    /// PerimeterGenerator.cpp:676-679 `static bool has_top_shell_layers(const PrintRegionConfig &config)`.
    /// ORCA: only_one_wall_top acts on top surfaces, so without a top shell there is nothing for it to act on: zero top
    /// shell layers retype the top surfaces as internal, see LayerRegion::prepare_fill_surfaces(). A 0% top surface
    /// density does leave a top surface - just an unfilled one - so it does not disable the feature.
    fn has_top_shell_layers(&self) -> bool {
        self.config.int("top_shell_layers") > 0
    }

    /// PerimeterGenerator.cpp:685-688 `static bool has_bottom_shell_layers(const PrintRegionConfig &config)`.
    /// ORCA: only_one_wall_first_layer thins the first layer to a single wall, the bottom counterpart of the above and
    /// gated the same way: zero bottom shell layers retype the bottom surfaces as internal, so that wall would ring
    /// sparse infill on the bed.
    fn has_bottom_shell_layers(&self) -> bool {
        self.config.int("bottom_shell_layers") > 0
    }

    /// `config->only_one_wall_top && has_top_shell_layers(*config)`
    pub(crate) fn only_one_wall_top(&self) -> bool {
        self.config.boolean("only_one_wall_top") && self.has_top_shell_layers()
    }

    /// `config->only_one_wall_first_layer && has_bottom_shell_layers(*config)`
    pub(crate) fn only_one_wall_first_layer(&self) -> bool {
        self.config.boolean("only_one_wall_first_layer") && self.has_bottom_shell_layers()
    }

    /// PerimeterGenerator.cpp:694-697 `static bool top_fill_replaces_inner_walls(const PrintRegionConfig &config)`.
    /// ORCA: the inner walls are only given up when a top fill takes their space, and it has to actually reach it -
    /// a 0% top surface density leaves no fill at all, and without top_surface_expansion the fill never grows over
    /// them. Either way the original generation is kept (re-onion the not-top region), which is what users of
    /// only_one_wall_top alone have always got.
    pub(crate) fn top_fill_replaces_inner_walls(&self) -> bool {
        self.has_top_shell_layers() && self.config.float("top_surface_density") > 0. && self.config.float("top_surface_expansion") > 0.
    }

    /// PerimeterGenerator.cpp:3182-3194 `ExPolygons PerimeterGenerator::printable_slices(const ExPolygons &slices) const`.
    /// ORCA: Arachne drops features below min_feature_size, classic builds nothing thinner than a third of the
    /// nozzle. Both describe the layer below, a union of regions sharing neither nozzle nor generator, so every
    /// ambiguity resolves low: it may keep a sliver that was never printed, but it never drops one that was.
    pub fn printable_slices(&self, slices: &ExPolygons) -> ExPolygons {
        let mut min_width = self.print_config.floats("nozzle_diameter").iter().copied().fold(f64::INFINITY, f64::min) / 3.;
        if self.object_config.int("wall_generator") == PERIMETER_GENERATOR_TYPE_ARACHNE {
            let min_feature_size = crate::wall_tool_paths::make_paths_params(self.layer_id, self.object_config, self.print_config).min_feature_size as f64;
            // Spiral vase can put a classic layer under an Arachne one, so there both limits apply.
            min_width = if self.print_config.boolean("spiral_mode") { f64::min(min_width, min_feature_size) } else { min_feature_size };
        }
        if min_width > libslic3r::libslic3r::EPSILON {
            opening_ex(slices.as_slice(), scale_(min_width / 2.) as f32)
        } else {
            slices.clone()
        }
    }

    /// PerimeterGenerator.cpp:3196-3199 `bool PerimeterGenerator::outer_walls_first_for_brim() const`: whether this layer
    /// prints its outer walls first for the brim.
    pub(crate) fn outer_walls_first_for_brim(&self) -> bool {
        self.layer_id == 0 && brim_puts_outer_walls_first(self.object_config.int("brim_type"), self.object_config.float("brim_width"))
    }

    /// PerimeterGenerator.cpp:1395-1462 `static void defer_unsupported_loops(const PerimeterGenerator &perimeter_generator,
    /// ExtrusionEntityCollection &entities)`.
    /// ORCA: A wall loop with nothing under it has nothing to lean on, so whatever the configured wall
    /// sequence it is extruded after the loops that anchor it, innermost first. A loop that runs alongside
    /// an anchored one belongs to the same wall stack and keeps its place ahead of the infill, which needs
    /// it as an anchor; one that touches nothing has only that infill to rest on, so it is flagged for the
    /// G-code writer to hold it back until the infill is down.
    pub(crate) fn defer_unsupported_loops(&self, entities: &mut Vec<Entity>) {
        if !self.config.boolean("unsupported_wall_last") {
            return;
        }

        let (mut src, mut deferred): (Vec<Entity>, Vec<Entity>) = std::mem::take(entities).into_iter().partition(|entity| !is_unsupported_loop(&entity.entity));
        let first_deferred = src.len();
        deferred.sort_by(|lhs, rhs| rhs.inset_idx.cmp(&lhs.inset_idx));
        src.append(&mut deferred);
        *entities = src;

        let mut anchored: Vec<Line> = Vec::new();
        for entity in &entities[..first_deferred] {
            collect_lines(&entity.entity, &mut anchored);
        }

        let mut unattached: Vec<Option<usize>> = (first_deferred..entities.len()).map(Some).collect();
        if unattached.is_empty() {
            return;
        }

        // A loop leaning on a loop that is itself anchored is anchored as well, so spread outwards from
        // the anchored loops until no unsupported loop is left touching what was reached.
        let touch_distance = 1.5 * i64::max(self.ext_perimeter_flow.scaled_spacing(), self.perimeter_flow.scaled_spacing()) as f64;
        while !anchored.is_empty() {
            let distancer = LinesDistancer::new(std::mem::take(&mut anchored));
            for slot in &mut unattached {
                let Some(loop_) = *slot else { continue };
                let ExtrusionEntityType::Loop(eloop) = &entities[loop_].entity else { continue };
                if loop_points(eloop).iter().any(|point| distancer.distance_from_lines::<false>(*point) < touch_distance) {
                    collect_lines(&entities[loop_].entity, &mut anchored);
                    *slot = None;
                }
            }
        }

        for loop_ in unattached.into_iter().flatten() {
            if let ExtrusionEntityType::Loop(eloop) = &mut entities[loop_].entity {
                eloop.print_after_infill = true;
            }
        }
    }

    /// PerimeterGenerator.cpp:1464-2094 `void PerimeterGenerator::process_classic()`
    pub fn process_classic(&mut self) {
        group_region_by_fuzzify(self);

        // other perimeters
        self.m_mm3_per_mm = mm3_per_mm(&self.perimeter_flow);
        let perimeter_width = self.perimeter_flow.scaled_width();
        let perimeter_spacing = self.perimeter_flow.scaled_spacing();

        // external perimeters
        self.m_ext_mm3_per_mm = mm3_per_mm(&self.ext_perimeter_flow);
        let ext_perimeter_width = self.ext_perimeter_flow.scaled_width();

        let ext_perimeter_spacing = self.ext_perimeter_flow.scaled_spacing();
        let wall_sequence = self.config.int("wall_sequence");
        // Orca: ignore precise_outer_wall if wall_sequence is not InnerOuter
        let ext_perimeter_spacing2 = if self.config.boolean("precise_outer_wall") && wall_sequence == wall_sequence::INNER_OUTER {
            scaled_coord_of_float(0.5f32 * (self.ext_perimeter_flow.width() as f32 + self.perimeter_flow.width() as f32))
        } else {
            scaled_coord_of_float(0.5f32 * (self.ext_perimeter_flow.spacing() as f32 + self.perimeter_flow.spacing() as f32))
        };

        // overhang perimeters
        self.m_mm3_per_mm_overhang = mm3_per_mm(&self.overhang_flow);

        // solid infill
        let solid_infill_spacing = self.solid_infill_flow.scaled_spacing();

        // prepare grown lower layer slices for overhang detection
        self.prepare_lower_slices_polygons();

        // Calculate the minimum required spacing between two adjacent traces.
        // This should be equal to the nominal flow spacing but we experiment
        // with some tolerance in order to avoid triggering medial axis when
        // some squishing might work. Loops are still spaced by the entire
        // flow spacing; this only applies to collapsing parts.
        // For ext_min_spacing we use the ext_perimeter_spacing calculated for two adjacent
        // external loops (which is the correct way) instead of using ext_perimeter_spacing2
        // which is the spacing between external and internal, which is not correct
        // and would make the collapsing (thus the details resolution) dependent on
        // internal flow which is unrelated.
        let min_spacing = (perimeter_spacing as f64 * (1. - INSET_OVERLAP_TOLERANCE)) as i64;
        let ext_min_spacing = (ext_perimeter_spacing as f64 * (1. - INSET_OVERLAP_TOLERANCE)) as i64;
        let has_gap_fill = self.has_gap_fill();
        // ORCA: Use the smaller width as the lower bound to avoid overestimating safe overlap
        let gap_fill_min_width = 0.2 * i64::min(perimeter_width, ext_perimeter_width) as f64 * (1. - INSET_OVERLAP_TOLERANCE);

        // BBS: this flow is for smaller external perimeter for small area
        let ext_min_spacing_smaller = (ext_perimeter_spacing as f64 * (1. - SMALLER_EXT_INSET_OVERLAP_TOLERANCE)) as i64;
        // BBS: to be checked
        let smaller_width =
            SCALING_FACTOR * (-(0.5 * SMALLER_EXT_INSET_OVERLAP_TOLERANCE)).mul_add(ext_perimeter_spacing as f64, ext_perimeter_width as f64);
        self.smaller_ext_perimeter_flow = self.ext_perimeter_flow.with_width(smaller_width as f32 as f64).expect("Flow::with_width()");
        self.m_ext_mm3_per_mm_smaller_width = mm3_per_mm(&self.smaller_ext_perimeter_flow);

        // prepare grown lower layer slices for overhang detection
        self.m_lower_polygons_series = self.generate_lower_polygons_series(self.perimeter_flow.width() as f32);
        self.m_external_lower_polygons_series = if ext_perimeter_width == perimeter_width {
            self.m_lower_polygons_series.clone()
        } else {
            self.generate_lower_polygons_series(self.ext_perimeter_flow.width() as f32)
        };
        self.m_smaller_external_lower_polygons_series = self.generate_lower_polygons_series(self.smaller_ext_perimeter_flow.width() as f32);
        // we need to process each island separately because we might have different
        // extra perimeters for each one
        let mut all_surfaces: Vec<Surface> = self.slices.to_vec();

        self.process_no_bridge(&mut all_surfaces, perimeter_spacing, ext_perimeter_width);
        let surface_simplify_resolution = self.surface_simplify_resolution();
        //BBS: reorder the surface to reduce the travel time
        let surface_exp: ExPolygons = all_surfaces.iter().map(|s| s.expolygon.clone()).collect();
        let surface_order = libslic3r::shortest_path::chain_expolygons(&surface_exp);
        let sparse_infill_density = self.config.float("sparse_infill_density");
        // ORCA: neither one-wall option has a surface to act on without the shell behind it, see
        // has_top_shell_layers() / has_bottom_shell_layers(). Gated here so every use below - including the
        // topmost and first layers - sees the same answer.
        let only_one_wall_top = self.only_one_wall_top();
        let only_one_wall_first_layer = self.only_one_wall_first_layer();
        for surface in surface_order.iter().map(|i| &all_surfaces[*i]) {
            // detect how many perimeters must be generated for this island
            let mut loop_number = self.config.int("wall_loops") + surface.extra_perimeters as i32 - 1; // 0-indexed loops
            if self.config.boolean("alternate_extra_wall") && self.layer_id % 2 == 1 && !self.m_spiral_vase && sparse_infill_density as i32 > 0 {
                // add alternating extra wall
                loop_number += 1;
            }
            if self.layer_id == self.object_config.int("raft_layers") && only_one_wall_first_layer {
                loop_number = 0;
            }
            // Set the topmost layer to be one wall
            if loop_number > 0 && only_one_wall_top && self.upper_slices.is_none() {
                loop_number = 0;
            }

            let mut last: ExPolygons = union_ex_polygons(&simplify_p(&surface.expolygon, surface_simplify_resolution));
            let mut gaps = ExPolygons::new();
            let mut top_fills = ExPolygons::new();
            let mut fill_clip = ExPolygons::new();
            // ORCA: only_one_wall_top, all empty unless this island has a top surface on this layer. See the
            // post-onion reduction below: the region to keep clear of inner walls, the space freed by the dropped
            // walls (goes to infill, not left as a void) and the space held by the kept ones (withheld from the fill).
            let mut one_wall_top_region = ExPolygons::new();
            let mut one_wall_top_reclaimed = ExPolygons::new();
            let mut one_wall_top_kept_bands = Polygons::new();
            let mut apply_one_wall_top = false;
            if loop_number >= 0 {
                // In case no perimeters are to be generated, loop_number will equal to -1.
                let mut contours: Vec<PerimeterGeneratorLoops> = vec![Vec::new(); loop_number as usize + 1]; // depth => loops
                let mut holes: Vec<PerimeterGeneratorLoops> = vec![Vec::new(); loop_number as usize + 1]; // depth => loops
                let mut thin_walls = ThickPolylines::new();
                // we loop one time more than needed in order to find gaps after the last perimeter was applied
                let mut i = 0i32;
                loop {
                    // outer loop is 0
                    // Calculate next onion shell of perimeters.
                    let mut offsets = ExPolygons::new();
                    let mut offsets_with_smaller_width = ExPolygons::new();
                    if i == 0 {
                        // look for thin walls
                        if self.config.boolean("detect_thin_wall") {
                            // the minimum thickness of a single loop is:
                            // ext_width/2 + ext_spacing/2 + spacing/2 + width/2
                            offsets = offset2_ex(
                                last.as_slice(),
                                -((ext_perimeter_width as f64 / 2. + ext_min_spacing as f64 / 2. - 1.) as f32),
                                (ext_min_spacing as f64 / 2. - 1.) as f32,
                            );
                            // the following offset2 ensures almost nothing in @thin_walls is narrower than $min_width
                            // (actually, something larger than that still may exist due to mitering or other causes)
                            let min_width = scale_((self.ext_perimeter_flow.nozzle_diameter() as f32 / 3.) as f64) as i64;
                            let expp = opening_ex(
                                // medial axis requires non-overlapping geometry
                                diff_ex(last.as_slice(), offset(offsets.as_slice(), (ext_perimeter_width as f64 / 2.) as f32 + CLIPPER_SAFETY_OFFSET).as_slice())
                                    .as_slice(),
                                (min_width as f64 / 2.) as f32,
                            );
                            // the maximum thickness of our thin wall area is equal to the minimum thickness of a single loop
                            for ex in &expp {
                                medial_axis(ex, min_width as f64, (ext_perimeter_width + ext_perimeter_spacing2) as f64, &mut thin_walls);
                            }
                        } else {
                            let ext_perimeter_smaller_width = self.smaller_ext_perimeter_flow.scaled_width();
                            for expolygon in &last {
                                // BBS: judge whether it's narrow but not too long island which is hard to place two line
                                let offset_result = offset2_ex(
                                    std::slice::from_ref(expolygon),
                                    -((ext_perimeter_width as f64 / 2. + ext_min_spacing_smaller as f64 / 2.) as f32),
                                    (ext_min_spacing_smaller as f64 / 2.) as f32,
                                );
                                if offset_result.is_empty()
                                    && expolygon.area() < (ext_perimeter_width + ext_min_spacing_smaller) as f64 * scale_(NARROW_LOOP_LENGTH_THRESHOLD)
                                {
                                    // BBS: for narrow external loop, use smaller line width
                                    offsets_with_smaller_width.extend(offset_ex(expolygon, -((ext_perimeter_smaller_width as f64 / 2.) as f32)));
                                } else {
                                    //BBS: for not narrow loop, use normal external perimeter line width
                                    offsets.extend(offset_ex(expolygon, -((ext_perimeter_width as f64 / 2.) as f32)));
                                }
                            }
                        }
                        if self.m_spiral_vase && (offsets.len() > 1 || offsets_with_smaller_width.len() > 1) {
                            // Remove all but the largest area polygon.
                            libslic3r::geometry::keep_largest_contour_only(&mut offsets);
                            //BBS
                            if offsets.is_empty() {
                                //BBS: only have small width loop, then keep the largest in spiral vase mode
                                libslic3r::geometry::keep_largest_contour_only(&mut offsets_with_smaller_width);
                            } else {
                                //BBS: have large area, clean the small width loop
                                offsets_with_smaller_width.clear();
                            }
                        }
                    } else {
                        //FIXME Is this offset correct if the line width of the inner perimeters differs
                        // from the line width of the infill?
                        let distance = if i == 1 { ext_perimeter_spacing2 } else { perimeter_spacing };
                        //BBS: For internal perimeter, we should "enable" thin wall strategy in which offset2 is used to
                        // remove too closed line, so that gap fill can be used for such internal narrow area in following
                        // handling.
                        offsets = offset2_ex(last.as_slice(), -((distance as f64 + min_spacing as f64 / 2. - 1.) as f32), (min_spacing as f64 / 2. - 1.) as f32);
                        // look for gaps
                        if has_gap_fill {
                            // not using safety offset here would "detect" very narrow gaps
                            // (but still long enough to escape the area threshold) that gap fill
                            // won't be able to fill but we'd still remove from infill area
                            gaps.extend(diff_ex(
                                offset(last.as_slice(), -((0.5 * distance as f64) as f32)).as_slice(),
                                offset(offsets.as_slice(), (0.5 * distance as f64 + 10.) as f32).as_slice(), // safety offset
                            ));
                        }
                    }
                    if offsets.is_empty() && offsets_with_smaller_width.is_empty() {
                        // Store the number of loops actually generated.
                        loop_number = i - 1;
                        // No region left to be filled in.
                        last.clear();
                        break;
                    } else if i > loop_number {
                        // If i > loop_number, we were looking just for gaps.
                        break;
                    }
                    let depth = i as usize;
                    let mut add = |expolygons: &[ExPolygon], is_smaller_width: bool| {
                        for expolygon in expolygons {
                            // Outer contour may overlap with an inner contour,
                            // inner contour may overlap with another inner contour,
                            // outer contour may overlap with itself.
                            //FIXME evaluate the overlaps, annotate each point with an overlap depth,
                            // compensate for the depth of intersection.
                            contours[depth].push(PerimeterGeneratorLoop::new(&expolygon.contour, depth, true, is_smaller_width));
                            holes[depth].extend(expolygon.holes.iter().map(|hole| PerimeterGeneratorLoop::new(hole, depth, false, is_smaller_width)));
                        }
                    };
                    add(&offsets, false);
                    //BBS: save perimeter loop which use smaller width
                    if i == 0 {
                        add(&offsets_with_smaller_width, true);
                    }

                    last = offsets;

                    // ORCA: a thin wall hole has no room for gap fill or an inner wall anywhere beside its outer wall, a
                    // narrow wall hole none for an inner wall, the room the next loop is offset by below.
                    if i == 0 && !holes[0].is_empty() {
                        let reach = |room: f64| to_polygons(&offset2_ex(last.as_slice(), -(room as f32), room as f32 + scaled_epsilon() as f32));
                        let out_of_reach = |hole: &Polygon, reach: &Polygons| {
                            let mut bbox = BoundingBox::from_points(&hole.points);
                            bbox_offset_scaled_epsilon(&mut bbox);
                            let centerline = [hole.split_at_first_point()];
                            intersection_pl(centerline.as_slice(), clip_clipper_polygons_with_subject_bbox_polygons(reach, &bbox).as_slice()).is_empty()
                        };
                        // Only Inner/Outer/Inner orders narrow wall holes apart.
                        let narrow_holes_ordered = wall_sequence == wall_sequence::INNER_OUTER_INNER;
                        let gap_fill_reach = reach(0.5 * (ext_perimeter_spacing2 as f64 + gap_fill_min_width));
                        let inner_wall_reach =
                            if narrow_holes_ordered { reach(ext_perimeter_spacing2 as f64 + min_spacing as f64 / 2.) } else { Polygons::new() };
                        for hole in &mut holes[0] {
                            hole.is_thin_wall_hole = out_of_reach(&hole.polygon, &gap_fill_reach);
                            hole.is_narrow_wall_hole = narrow_holes_ordered && out_of_reach(&hole.polygon, &inner_wall_reach);
                        }
                    }

                    //BBS: refer to superslicer
                    //store surface for top infill if only_one_wall_top
                    if i == 0 && i != loop_number && only_one_wall_top && !is_bridge(surface) && self.upper_slices.is_some() {
                        if self.top_fill_replaces_inner_walls() {
                            // ORCA: take the top fill and the keep-out region but leave `last` as the real geometry,
                            // so the onion follows it and the walls over the top are reduced in one step below.
                            self.split_top_surfaces(&last, &mut top_fills, &mut fill_clip);
                            apply_one_wall_top = !top_fills.is_empty();
                            // All the top fill covers, see docs/HLSD/only-one-wall-top.md.
                            if apply_one_wall_top {
                                one_wall_top_region = top_fill_area(&top_fills, &fill_clip, ext_perimeter_spacing);
                            }
                        } else {
                            // Onion the not-top region only, so the remaining walls stop at the top boundary.
                            last = self.split_top_surfaces(&last, &mut top_fills, &mut fill_clip);
                        }
                    }

                    if i == loop_number && (!has_gap_fill || sparse_infill_density == 0.) {
                        // The last run of this loop is executed to collect gaps for gap fill.
                        // As the gap fill is either disabled or not
                        break;
                    }
                    i += 1;
                }

                // ORCA: only_one_wall_top reduction - drop the inner walls (depth > 0) running over the top surface and
                // take that space back from the gaps, leaving the top with the outer wall and the top infill. Classic
                // perimeters are closed loops, so a wall can only be kept or dropped whole; one that merely grazes the
                // top (same tolerance as the Arachne clip) is kept and withheld from the top fill instead.
                if apply_one_wall_top {
                    let mut top_region_bbox = get_extents(&one_wall_top_region);
                    bbox_offset_scaled_epsilon(&mut top_region_bbox);
                    let grazing_tolerance = 2. * perimeter_width as f64;
                    // The band a wall covers, taken around its centerline so the orientation of holes does not matter.
                    let wall_band = |poly: &Polygon| -> Polygons {
                        let mut centerline = poly.clone();
                        centerline.make_counter_clockwise();
                        diff(
                            offset(&centerline, perimeter_spacing as f32 / 2.).as_slice(),
                            offset(&centerline, -(perimeter_spacing as f32) / 2.).as_slice(),
                        )
                    };
                    let mut dropped_wall_bands = Polygons::new();
                    for d in 1..=loop_number as usize {
                        for loops in [&mut contours[d], &mut holes[d]] {
                            loops.retain(|loop_| {
                                if !BoundingBox::from_points(&loop_.polygon.points).overlap(&top_region_bbox) {
                                    return true; // too far from the top to run over it
                                }
                                let centerline = loop_.polygon.split_at_first_point();
                                let over = over_top_length(&centerline, &one_wall_top_region, &top_region_bbox);
                                if over <= 0. {
                                    return true; // no part of the wall runs over the top
                                }
                                // A wall wholly over the top goes. One that merely grazes it is kept whole, its footprint
                                // withheld from the top fill instead of slitting the loop open.
                                if over < loop_.polygon.length() - scaled_epsilon() && over < grazing_tolerance {
                                    one_wall_top_kept_bands.extend(wall_band(&loop_.polygon));
                                    return true;
                                }
                                dropped_wall_bands.extend(wall_band(&loop_.polygon));
                                false
                            });
                        }
                    }
                    if !gaps.is_empty() {
                        gaps = diff_ex(gaps.as_slice(), one_wall_top_region.as_slice());
                    }
                    if !dropped_wall_bands.is_empty() {
                        one_wall_top_reclaimed = diff_ex(dropped_wall_bands.as_slice(), one_wall_top_region.as_slice());
                    }
                }

                nest_loops(&mut contours, &mut holes, loop_number);

                // at this point, all loops should be in contours[0]
                // Skip steep overhang detection no reverse is specified
                let overhang_reverse = self.config.boolean("overhang_reverse");
                let mut steep_overhang_contour = !overhang_reverse;
                let mut steep_overhang_hole = !overhang_reverse;
                let mut entities = self.traverse_loops(&contours[0], &mut thin_walls, &mut steep_overhang_contour, &mut steep_overhang_hole);
                // All walls are counter-clockwise initially, so we don't need to reorient it if that's what we want
                if overhang_reverse {
                    reorient_perimeters(
                        &mut entities,
                        steep_overhang_contour,
                        steep_overhang_hole,
                        // Reverse internal only if the wall direction is auto
                        self.config.boolean("overhang_reverse_internal_only"),
                    );
                }

                // if brim will be printed, reverse the order of perimeters so that
                // we continue inwards after having finished the brim
                let is_outer_wall_first = wall_sequence == wall_sequence::OUTER_INNER;
                // Orca: a contour with only a narrow wall hole beside it has nothing to sandwich, and prints the hole first,
                // then the contour, then the gap fill between them, as Arachne does.
                let island_loops = &contours[0];
                let narrow_wall_hole_island = island_loops.len() == 1 && island_loops[0].children.len() == 1 && island_loops[0].children[0].is_narrow_wall_hole;
                if is_outer_wall_first || self.outer_walls_first_for_brim() {
                    reverse_entities(&mut entities);
                }
                // Orca: sandwich mode. Apply after 1st layer.
                else if wall_sequence == wall_sequence::INNER_OUTER_INNER && self.layer_id > 0 && !narrow_wall_hole_island {
                    reverse_entities(&mut entities); // reverse all entities - order them from external to internal
                    if entities.len() > 2 {
                        // 3 walls minimum needed to do inner outer inner ordering
                        sandwich_order(&mut entities);
                    }
                }

                self.defer_unsupported_loops(&mut entities);

                // append perimeters for this slice as a collection
                if !entities.is_empty() {
                    let mut collection = ExtrusionEntityCollection::new();
                    collection.entities = entities.into_iter().map(Entity::into_wall).collect();
                    self.loops.push(collection);
                }
            } // for each loop of an island

            // fill gaps
            if !gaps.is_empty() {
                // collapse
                let min = gap_fill_min_width;
                let max = 2. * perimeter_spacing as f64;
                let mut gaps_ex = diff_ex(
                    //FIXME offset2 would be enough and cheaper.
                    opening_ex(gaps.as_slice(), (min / 2.) as f32).as_slice(),
                    offset2_ex(gaps.as_slice(), -((max / 2.) as f32), (max / 2. + CLIPPER_SAFETY_OFFSET as f64) as f32).as_slice(),
                );
                let mut polylines = ThickPolylines::new();
                for ex in &mut gaps_ex {
                    //BBS: Use DP simplify to avoid duplicated points and accelerate medial-axis calculation as well.
                    ex.contour.douglas_peucker(surface_simplify_resolution);
                    for hole in &mut ex.holes {
                        hole.douglas_peucker(surface_simplify_resolution);
                    }
                    medial_axis(ex, min, max, &mut polylines);
                }

                // SoftFever: filter out tiny gap fills
                let filter_out_gap_fill = scale_(self.config.float("filter_out_gap_fill"));
                polylines.retain(|p| !(p.length() < filter_out_gap_fill));

                if !polylines.is_empty() {
                    let mut gap_fill: Vec<ExtrusionEntityType> = Vec::new();
                    variable_width(&polylines, ExtrusionRole::GapFill, &self.solid_infill_flow, &mut gap_fill);
                    /*  Make sure we don't infill narrow parts that are already gap-filled
                        (we only consider this surface's gaps to reduce the diff() complexity).
                        Growing actual extrusions ensures that gaps not filled by medial axis
                        are not subtracted from fill surfaces (they might be too short gaps
                        that medial axis skips but infill might join with other infill regions
                        and use zigzag).  */
                    //FIXME Vojtech: This grows by a rounded extrusion width, not by line spacing,
                    // therefore it may cover the area, but no the volume.
                    let gap_fill_covered = polygons_covered_by_width(&gap_fill, 10.);
                    last = diff_ex(last.as_slice(), gap_fill_covered.as_slice());
                    if !one_wall_top_reclaimed.is_empty() {
                        one_wall_top_reclaimed = diff_ex(one_wall_top_reclaimed.as_slice(), gap_fill_covered.as_slice());
                    }
                    self.gap_fill.extend(gap_fill);
                }
            }

            // create one more offset to be used as boundary for fill
            // we offset by half the perimeter spacing (to get to the actual infill boundary)
            // and then we offset back and forth by half the infill spacing to only consider the
            // non-collapsing regions
            let mut inset = if loop_number < 0 {
                0
            } else if loop_number == 0 {
                // one loop
                ext_perimeter_spacing / 2
            } else {
                // two or more loops?
                perimeter_spacing / 2
            };

            // only apply infill overlap if we actually have one perimeter
            let mut infill_peri_overlap = 0i64;
            let mut top_infill_peri_overlap = 0i64;
            if inset > 0 {
                let overlap = |key: &str| scale_(percent_abs_value(self.config.float(key), unscale_((inset + solid_infill_spacing / 2) as f64))) as i64;
                if self.layer_id == 0 || self.upper_slices.is_none() {
                    infill_peri_overlap = overlap("top_bottom_infill_wall_overlap");
                } else {
                    infill_peri_overlap = overlap("infill_wall_overlap");
                    top_infill_peri_overlap = overlap("top_bottom_infill_wall_overlap");
                }
                inset -= infill_peri_overlap;
            }
            // simplify infill contours according to resolution
            let mut pp = Polygons::new();
            for ex in &last {
                pp.extend(simplify_p(ex, self.m_scaled_resolution));
            }
            let not_filled_exp = union_ex_polygons(&pp);
            // collapse too narrow infill areas
            let min_perimeter_infill_spacing = (solid_infill_spacing as f64 * (1. - INSET_OVERLAP_TOLERANCE)) as i64;

            let mut infill_exp = offset2_ex(
                not_filled_exp.as_slice(),
                ((-inset) as f64 - min_perimeter_infill_spacing as f64 / 2.) as f32,
                (min_perimeter_infill_spacing as f64 / 2.) as f32,
            );
            // append infill areas to fill_surfaces
            //if any top_fills, grow them by ext_perimeter_spacing/2 to have the real un-anchored fill
            let mut top_infill_exp = top_fill_area(&top_fills, &fill_clip, ext_perimeter_spacing);
            // ORCA: only_one_wall_top - route the top fill around the walls kept despite grazing the top.
            if !one_wall_top_kept_bands.is_empty() {
                top_infill_exp = diff_ex(top_infill_exp.as_slice(), one_wall_top_kept_bands.as_slice());
            }
            if !top_fills.is_empty() {
                infill_exp = union_ex_2(&infill_exp, &offset_ex(top_infill_exp.as_slice(), top_infill_peri_overlap as f32));
            }
            // ORCA: only_one_wall_top - what the top fill does not cover of the dropped walls goes to infill.
            if !one_wall_top_reclaimed.is_empty() {
                infill_exp = union_ex_2(&infill_exp, &one_wall_top_reclaimed);
            }
            self.append_fill_surfaces(&infill_exp);

            self.apply_extra_perimeters(&infill_exp);

            // BBS: get the no-overlap infill expolygons
            {
                let mut poly_without_overlap = if min_perimeter_infill_spacing / 2 > infill_peri_overlap {
                    offset2_ex(
                        not_filled_exp.as_slice(),
                        ((-inset) as f64 - min_perimeter_infill_spacing as f64 / 2.) as f32,
                        (min_perimeter_infill_spacing / 2 - infill_peri_overlap) as f32,
                    )
                } else {
                    offset_ex(not_filled_exp.as_slice(), (-inset - infill_peri_overlap) as f32)
                };
                if !top_fills.is_empty() {
                    poly_without_overlap = union_ex_2(&poly_without_overlap, &top_infill_exp);
                }
                if !one_wall_top_reclaimed.is_empty() {
                    poly_without_overlap = union_ex_2(&poly_without_overlap, &one_wall_top_reclaimed);
                }
                self.fill_no_overlap.extend(poly_without_overlap);
            }
        } // for each island
    }
    /// PerimeterGenerator.cpp:1321-1352 `void PerimeterGenerator::apply_extra_perimeters(ExPolygons &infill_area)`
    pub(crate) fn apply_extra_perimeters(&mut self, infill_area: &ExPolygons) {
        if !self.m_spiral_vase
            && self.lower_slices.is_some()
            && self.config.boolean("detect_overhang_wall")
            && self.config.boolean("extra_perimeters_on_overhangs")
            && self.config.int("wall_loops") > 0
            && self.above_first_object_layer()
        {
            // Generate extra perimeters on overhang areas, and cut them to these parts only, to save print time and material
            let (extra_perimeters, filled_area) =
                generate_extra_perimeters_over_overhangs(infill_area, &self.m_lower_slices_polygons, self.config.int("wall_loops"), &self.overhang_flow, EXTERNAL_INFILL_MARGIN);
            if !extra_perimeters.is_empty() {
                let this_islands_perimeters = self.loops.last_mut().expect("an island has walls");
                let mut new_perimeters: Vec<ExtrusionEntityType> = extra_perimeters.into_iter().flatten().map(ExtrusionEntityType::Path).collect();
                new_perimeters.append(&mut this_islands_perimeters.entities);
                this_islands_perimeters.entities = new_perimeters;

                for surface in std::mem::take(&mut self.fill_surfaces) {
                    for expolygon in diff_ex(&surface.expolygon, filled_area.as_slice()) {
                        let mut new_surface = surface.clone();
                        new_surface.expolygon = expolygon;
                        self.fill_surfaces.push(new_surface);
                    }
                }
            }
        }
    }
}

/// Surface.hpp:108 `bool is_bridge() const`
pub(crate) fn is_bridge(surface: &Surface) -> bool {
    surface.surface_type == SurfaceType::BottomBridge || surface.surface_type == SurfaceType::InternalBridge
}

/// PerimeterGenerator.cpp:3201-3204 `bool brim_puts_outer_walls_first(BrimType brim_type, double brim_width)`.
/// ORCA: a brim against the outer walls makes the first layer print them first, whatever the wall sequence, so the
/// brim runs straight on into the outer wall. Auto, ear and painted brims may leave the outer walls bare.
pub fn brim_puts_outer_walls_first(brim_type: i32, brim_width: f64) -> bool {
    brim_width > 0.
        && (brim_type == BrimType::BtOuterOnly as i32 || brim_type == BrimType::BtOuterAndInner as i32 || brim_type == BrimType::BtLeadingEdgeOnly as i32)
}

/// PerimeterGenerator.cpp:702-707 `static double over_top_length(const Polyline &centerline, const ExPolygons &top_region,
/// const BoundingBox &top_region_bbox)`.
/// ORCA: only_one_wall_top - how much of a wall runs over the top surface, measured along its centerline. The
/// vertices alone do not tell: a wall can cross the top between two vertices that both sit next to a feature
/// that keeps rising, which is what a long straight wall along a wide ledge looks like.
pub(crate) fn over_top_length(centerline: &Polyline, top_region: &ExPolygons, top_region_bbox: &BoundingBox) -> f64 {
    if !BoundingBox::from_points(&centerline.points).overlap(top_region_bbox) {
        return 0.;
    }
    total_length_polylines(&intersection_pl(std::slice::from_ref(centerline), top_region.as_slice()))
}

/// PerimeterGenerator.cpp:710-713 `static ExPolygons top_fill_area(const ExPolygons &top_fills, const ExPolygons
/// &fill_clip, coord_t ext_perimeter_spacing)`.
/// ORCA: the area the top fill takes, the top fills grown by half the outer wall spacing to meet the outer wall.
fn top_fill_area(top_fills: &ExPolygons, fill_clip: &ExPolygons, ext_perimeter_spacing: i64) -> ExPolygons {
    intersection_ex(fill_clip.as_slice(), offset_ex(top_fills.as_slice(), (ext_perimeter_spacing / 2) as f32).as_slice())
}

/// PerimeterGenerator.cpp:1384-1393 `static bool is_unsupported_loop(const ExtrusionEntity *entity)`: a loop made of
/// nothing but overhang paths lies entirely off the lower layer.
fn is_unsupported_loop(entity: &ExtrusionEntityType) -> bool {
    match entity {
        ExtrusionEntityType::Loop(eloop) => !eloop.paths.is_empty() && eloop.paths.iter().all(|path| path.role == ExtrusionRole::OverhangPerimeter),
        _ => false,
    }
}

/// `ExtrusionMultiPath::as_polyline()` (ExtrusionEntity.cpp): the points of the paths, the shared ones once.
fn paths_points(paths: &[ExtrusionPath]) -> Vec<Point> {
    let mut out: Vec<Point> = paths.first().map(|path| path.polyline.first_point()).into_iter().collect();
    for path in paths {
        out.extend(path.polyline.points.iter().skip(1));
    }
    out
}

/// `ExtrusionLoop::as_polyline()` (ExtrusionEntity.hpp:528-532)
fn loop_points(eloop: &ExtrusionLoop) -> Vec<Point> {
    if eloop.paths.is_empty() || eloop.length() <= 0. {
        return Vec::new();
    }
    eloop.polygon().split_at_first_point().points
}

/// `to_lines(polylines)` of `entity->collect_polylines(polylines)`
fn collect_lines(entity: &ExtrusionEntityType, out: &mut Vec<Line>) {
    let mut add = |points: &[Point]| out.extend(points.windows(2).map(|w| Line::new(w[0], w[1])));
    match entity {
        ExtrusionEntityType::Path(path) => add(&path.polyline.points),
        ExtrusionEntityType::MultiPath(multi_path) => add(&paths_points(&multi_path.paths)),
        ExtrusionEntityType::Loop(eloop) => add(&loop_points(eloop)),
        ExtrusionEntityType::Collection(_) => unreachable!("the walls of an island are paths, multi-paths and loops"),
    }
}

/// PerimeterGenerator.cpp:1757-1817, the nesting of the loops of an island: afterwards all loops should be in `contours[0]`.
fn nest_loops(contours: &mut [PerimeterGeneratorLoops], holes: &mut [PerimeterGeneratorLoops], loop_number: i32) {
    let loops = (loop_number + 1) as usize;
    // Hands the loop to the first of `parents` that contains it, else back.
    fn nest(parents: &mut PerimeterGeneratorLoops, loop_: PerimeterGeneratorLoop) -> Option<PerimeterGeneratorLoop> {
        match parents.iter_mut().find(|p| p.polygon.contains(&loop_.polygon.first_point())) {
            Some(parent) => {
                parent.children.push(loop_);
                None
            }
            None => Some(loop_),
        }
    }
    // nest loops: holes first
    for d in 0..loops {
        // loop through all holes having depth == d
        for hole in std::mem::take(&mut holes[d]) {
            let mut hole = Some(hole);
            // find the hole loop that contains this one, if any
            for t in d + 1..loops {
                hole = hole.and_then(|h| nest(&mut holes[t], h));
            }
            // if no hole contains this hole, find the contour loop that contains it
            for t in (0..loops).rev() {
                hole = hole.and_then(|h| nest(&mut contours[t], h));
            }
            holes[d].extend(hole);
        }
    }
    // nest contour loops
    for d in (1..loops).rev() {
        // loop through all contours having depth == d
        for contour in std::mem::take(&mut contours[d]) {
            let mut contour = Some(contour);
            // find the contour loop that contains it
            for t in (0..d).rev() {
                contour = contour.and_then(|c| nest(&mut contours[t], c));
            }
            contours[d].extend(contour);
        }
    }
}
