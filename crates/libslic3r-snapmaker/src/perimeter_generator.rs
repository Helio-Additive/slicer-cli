//! PerimeterGenerator.cpp: the classic walls. The Arachne walls are in [`crate::perimeter_generator_arachne`], the
//! extra walls on overhangs in [`crate::perimeter_generator_extra`].

use crate::clipper_utils::*;
use crate::config_access::ConfigAccess;
use crate::fuzzy_skin::{group_region_by_fuzzify, FuzzySkinConfig};
use crate::libslic3r::*;
use crate::print_config::enums::{BrimType, WallDirection};
use crate::variable_width::variable_width;
use libslic3r::clipper::JoinType;
use libslic3r::clipper_utils::cpp::{Offset2Ex, OffsetEx, OffsetPolyline, DEFAULT_LINE_JOIN_TYPE, DEFAULT_LINE_MITER_LIMIT};
use libslic3r::clipper_utils::{clip_clipper_polygons_with_subject_bbox_expolygons, clip_clipper_polygons_with_subject_bbox_polygons};
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionPath, ExtrusionRole};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{get_extents, BoundingBox, ExPolygon, ExPolygons, Point, Polygon, Polygons, ThickPolylines};
use libslic3r::libslic3r::PointRound;
use libslic3r::overhang_detector::extrusion_paths_append;
use libslic3r::perimeter_generator::{entity_reverse_inplace, pg_thick_polyline, pgcu::simplify_p};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::surface::{Surface, SurfaceType};

/// PerimeterGenerator.cpp:22
pub(crate) const OVERHANG_SAMPLING_NUMBER: i32 = 6;
/// PerimeterGenerator.cpp:23
const NARROW_LOOP_LENGTH_THRESHOLD: f64 = 10.;
//BBS: when the width of expolygon is smaller than
//ext_perimeter_width + ext_perimeter_spacing  * (1 - SMALLER_EXT_INSET_OVERLAP_TOLERANCE),
//we think it's small detail area and will generate smaller line width for it
/// PerimeterGenerator.cpp:27
const SMALLER_EXT_INSET_OVERLAP_TOLERANCE: f64 = 0.22;

/// PrintConfig.hpp:99 `enum class WallSequence`
pub(crate) mod wall_sequence {
    pub const INNER_OUTER: i32 = 0;
    pub const OUTER_INNER: i32 = 1;
    pub const INNER_OUTER_INNER: i32 = 2;
}

/// PrintConfig.hpp:433 `enum CounterboreHoleBridgingOption`
mod counterbore_hole_bridging {
    pub const CHB_NONE: i32 = 0;
    pub const CHB_BRIDGES: i32 = 1;
    pub const CHB_FILLED: i32 = 2;
}

/// `ClipperUtils::clip_clipper_polygons_with_subject_bbox(const ExPolygons &, const BoundingBox &)`
pub(crate) fn clip_to_bbox(src: &[ExPolygon], bbox: &BoundingBox) -> Polygons {
    clip_clipper_polygons_with_subject_bbox_expolygons(src, bbox, false)
}

/// `BoundingBox::offset(SCALED_EPSILON)`: the corners move by a `Point(double, double)`, which is rounded.
pub(crate) fn bbox_offset_scaled_epsilon(bbox: &mut BoundingBox) {
    let delta = scaled_epsilon().point_round() as i64;
    bbox.min = Point::new(bbox.min.x - delta, bbox.min.y - delta);
    bbox.max = Point::new(bbox.max.x + delta, bbox.max.y + delta);
}

/// An entity with `ExtrusionEntity::inset_idx` (ExtrusionEntity.hpp:142, -1 where nothing sets it). The shared loops and
/// multi-paths have that member as well: a finished wall keeps it there, for the G-code writer.
#[derive(Debug, Clone)]
pub(crate) struct Entity {
    pub entity: ExtrusionEntityType,
    pub inset_idx: i32,
}

impl Entity {
    /// The entity of a finished wall.
    pub fn into_wall(self) -> ExtrusionEntityType {
        let mut entity = self.entity;
        match &mut entity {
            ExtrusionEntityType::Loop(eloop) => eloop.inset_idx = self.inset_idx,
            ExtrusionEntityType::MultiPath(multi_path) => multi_path.inset_idx = self.inset_idx,
            _ => {}
        }
        entity
    }
}

/// `ExtrusionEntityCollection::reverse()` (ExtrusionEntityCollection.cpp:65-73)
fn reverse_entities(entities: &mut [Entity]) {
    for e in entities.iter_mut() {
        // Don't reverse it if it's a loop, as it doesn't change anything in terms of elements ordering
        // and caller might rely on winding order
        entity_reverse_inplace(&mut e.entity);
    }
    entities.reverse();
}

/// PerimeterGenerator.cpp:34-56 `class PerimeterGeneratorLoop`: hierarchy of perimeters.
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
    /// Children contour, may be both CCW and CW oriented (outer contours or holes).
    children: Vec<PerimeterGeneratorLoop>,
}

type PerimeterGeneratorLoops = Vec<PerimeterGeneratorLoop>;

impl PerimeterGeneratorLoop {
    fn new(polygon: &Polygon, depth: usize, is_contour: bool, is_smaller_width_perimeter: bool) -> Self {
        Self { polygon: polygon.clone(), is_contour, is_smaller_width_perimeter, depth: depth as u16, children: Vec::new() }
    }

    /// External perimeter. It may be CCW or CW oriented (outer contour or hole contour).
    fn is_external(&self) -> bool {
        self.depth == 0
    }

    /// PerimeterGenerator.cpp:2553-2562: an island, which may have holes, but it does not have another internal island.
    fn is_internal_contour(&self) -> bool {
        // An internal contour is a contour containing no other contours
        self.is_contour && !self.children.iter().any(|l| l.is_contour)
    }
}

/// PerimeterGenerator.hpp:64-188 `class PerimeterGenerator`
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

    pub m_spiral_vase: bool,
    pub m_scaled_resolution: f64,
    pub m_ext_mm3_per_mm: f64,
    pub m_mm3_per_mm: f64,
    pub m_mm3_per_mm_overhang: f64,
    pub m_ext_mm3_per_mm_smaller_width: f64,
    pub m_lower_slices_polygons: Polygons,
}

fn mm3_per_mm(flow: &Flow) -> f64 {
    flow.mm3_per_mm().expect("Flow::mm3_per_mm()")
}

/// PerimeterGenerator.cpp:60-101 `static bool detect_steep_overhang(config, is_contour, extrusion_bboxs, extrusion_width,
/// extrusion, lower_slices, steep_overhang_contour, steep_overhang_hole)`. `outside` is `! diff_pl(extrusion, polygons).empty()`.
pub(crate) fn detect_steep_overhang(
    config: &DynamicPrintConfig,
    is_contour: bool,
    extrusion_bboxs: &BoundingBox,
    extrusion_width: f64,
    outside: &dyn Fn(&Polygons) -> bool,
    lower_slices: Option<&ExPolygons>,
    steep_overhang_contour: &mut bool,
    steep_overhang_hole: &mut bool,
) -> bool {
    let threshold = config.float_or_percent("overhang_reverse_threshold").get_abs_value(extrusion_width);
    // Special case: reverse on every even (from GUI POV) layer
    let steep = threshold < libslic3r::libslic3r::EPSILON || {
        let lower_slcier_chopped =
            clip_clipper_polygons_with_subject_bbox_expolygons(lower_slices.expect("a layer above the raft has lower slices"), extrusion_bboxs, true);

        // All we need to check is whether we have lines outside `threshold`
        let off = (-0.5f64).mul_add(extrusion_width, threshold);

        outside(&offset(lower_slcier_chopped.as_slice(), scale_(off) as f32))
    };
    if steep {
        if is_contour {
            *steep_overhang_contour = true;
        } else {
            *steep_overhang_hole = true;
        }
    }
    steep
}

/// PerimeterGenerator.cpp:1101-1127 `static void reorient_perimeters(ExtrusionEntityCollection &entities, bool
/// steep_overhang_contour, bool steep_overhang_hole, bool reverse_internal_only)`: reorient loop direction.
pub(crate) fn reorient_perimeters(entities: &mut [Entity], steep_overhang_contour: bool, steep_overhang_hole: bool, reverse_internal_only: bool) {
    if steep_overhang_hole || steep_overhang_contour {
        for e in entities {
            if let ExtrusionEntityType::Loop(eloop) = &mut e.entity {
                // Only reverse when needed
                let need_reverse = if eloop.loop_role.contains(ExtrusionLoopRole::PERIMETER_HOLE) { steep_overhang_hole } else { steep_overhang_contour };

                let is_external = reverse_internal_only && eloop.paths.iter().any(|path| path.role == ExtrusionRole::ExternalPerimeter);

                if need_reverse && !is_external {
                    eloop.make_clockwise();
                }
            }
        }
    }
}

impl<'a> PerimeterGenerator<'a> {
    /// PerimeterGenerator.hpp:99-134, the constructor. The other inputs are set on the members.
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
            m_spiral_vase: spiral_mode,
            m_scaled_resolution: scale_(if resolution > libslic3r::libslic3r::EPSILON { resolution } else { libslic3r::libslic3r::EPSILON }),
            m_ext_mm3_per_mm: -1.,
            m_mm3_per_mm: -1.,
            m_mm3_per_mm_overhang: -1.,
            m_ext_mm3_per_mm_smaller_width: -1.,
            m_lower_slices_polygons: Polygons::new(),
        }
    }

    /// `print_config->nozzle_diameter.get_at(config->wall_filament - 1)`
    pub(crate) fn wall_nozzle_diameter(&self) -> f64 {
        self.print_config.float_at("nozzle_diameter", self.config.int("wall_filament").wrapping_sub(1) as usize)
    }

    /// `layer_id > object_config->raft_layers`
    pub(crate) fn above_first_object_layer(&self) -> bool {
        self.layer_id > self.object_config.int("raft_layers")
    }

    /// The `fill_surfaces->append(expolygons, stInternal)` of the C++.
    pub(crate) fn append_fill_surfaces(&mut self, expolygons: &[ExPolygon]) {
        self.fill_surfaces.extend(expolygons.iter().map(|e| Surface::new(SurfaceType::Internal, e.clone())));
    }

    /// `config->gap_infill_speed.values.front() > 0`
    fn has_gap_fill(&self) -> bool {
        self.config.floats("gap_infill_speed")[0] > 0.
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

    /// PerimeterGenerator.cpp:559-652 `void PerimeterGenerator::split_top_surfaces(const ExPolygons &orig_polygons,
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
        let mut offset_top_surface = if crate::pin_e8f1aa0!("INFILL_MARGIN") {
            // PerimeterGenerator.cpp:573-578
            let max_perimeters_width = unscale_((ext_perimeter_width + perimeter_spacing * (wall_loops - 1)) as f64);
            let margin = scale_(self.config.float_or_percent("external_infill_margin").get_abs_value(if wall_loops == 0 { 0. } else { max_perimeters_width })) as i64;
            if (margin as f64) < crate::libslic3r::scaled_epsilon() {
                scale_(1.5 * max_perimeters_width) as i64
            } else {
                margin
            }
        } else {
            scale_(0.9 * (if wall_loops == 0 { 0. } else { unscale_((ext_perimeter_width + perimeter_spacing * (wall_loops - 1)) as f64) })) as i64
        };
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

    /// PerimeterGenerator.cpp:103-268 `static ExtrusionEntityCollection traverse_loops(const PerimeterGenerator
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
                    eloop.make_counter_clockwise();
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

    /// PerimeterGenerator.cpp:2565-2590 `std::vector<Polygons> PerimeterGenerator::generate_lower_polygons_series(float width)`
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

    /// `m_lower_slices_polygons` (PerimeterGenerator.cpp:1158-1164, 2126-2132): we consider overhang any part where the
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
        if self.print_config.boolean("enable_arc_fitting") && !self.has_fuzzy_skin {
            0.2 * self.m_scaled_resolution
        } else {
            self.m_scaled_resolution
        }
    }

    /// PerimeterGenerator.cpp:1129-1678 `void PerimeterGenerator::process_classic()`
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
        let only_one_wall_top = self.config.boolean("only_one_wall_top");
        for surface in surface_order.iter().map(|i| &all_surfaces[*i]) {
            // detect how many perimeters must be generated for this island
            let mut loop_number = self.config.int("wall_loops") + surface.extra_perimeters as i32 - 1; // 0-indexed loops
            if self.config.boolean("alternate_extra_wall") && self.layer_id % 2 == 1 && !self.m_spiral_vase && sparse_infill_density as i32 > 0 {
                // add alternating extra wall
                loop_number += 1;
            }
            if self.layer_id == self.object_config.int("raft_layers") && self.config.boolean("only_one_wall_first_layer") {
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

                    //BBS: refer to superslicer
                    //store surface for top infill if only_one_wall_top
                    if i == 0 && i != loop_number && only_one_wall_top && !is_bridge(surface) && self.upper_slices.is_some() {
                        last = self.split_top_surfaces(&last, &mut top_fills, &mut fill_clip);
                    }

                    if i == loop_number && (!has_gap_fill || sparse_infill_density == 0.) {
                        // The last run of this loop is executed to collect gaps for gap fill.
                        // As the gap fill is either disabled or not
                        break;
                    }
                    i += 1;
                }

                nest_loops(&mut contours, &mut holes, loop_number);

                // at this point, all loops should be in contours[0]
                let wall_direction = self.config.int("wall_direction");
                // Skip steep overhang detection if wall direction is specified
                let mut steep_overhang_contour = wall_direction != WallDirection::Auto as i32;
                let mut steep_overhang_hole = steep_overhang_contour;
                let mut entities = self.traverse_loops(&contours[0], &mut thin_walls, &mut steep_overhang_contour, &mut steep_overhang_hole);
                // All walls are counter-clockwise initially, so we don't need to reorient it if that's what we want
                if wall_direction != WallDirection::CounterClockwise as i32 {
                    reorient_perimeters(
                        &mut entities,
                        steep_overhang_contour,
                        steep_overhang_hole,
                        // Reverse internal only if the wall direction is auto
                        self.config.boolean("overhang_reverse_internal_only") && wall_direction == WallDirection::Auto as i32,
                    );
                }

                // if brim will be printed, reverse the order of perimeters so that
                // we continue inwards after having finished the brim
                // TODO: add test for perimeter order
                let is_outer_wall_first = wall_sequence == wall_sequence::OUTER_INNER;
                if is_outer_wall_first
                    //BBS: always print outer wall first when there indeed has brim.
                    || (self.layer_id == 0
                        && self.object_config.int("brim_type") == BrimType::BtOuterOnly as i32
                        && self.object_config.float("brim_width") > 0.)
                {
                    reverse_entities(&mut entities);
                }
                // Orca: sandwich mode. Apply on all layers incl.
                else if wall_sequence == wall_sequence::INNER_OUTER_INNER {
                    reverse_entities(&mut entities); // reverse all entities - order them from external to internal
                    if entities.len() > 2 {
                        // 3 walls minimum needed to do inner outer inner ordering
                        sandwich_order(&mut entities);
                    }
                }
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
                let min = 0.2 * perimeter_width as f64 * (1. - INSET_OVERLAP_TOLERANCE);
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
                    last = diff_ex(last.as_slice(), polygons_covered_by_width(&gap_fill, 10.).as_slice());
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
            let top_infill_exp = intersection_ex(fill_clip.as_slice(), offset_ex(top_fills.as_slice(), (ext_perimeter_spacing / 2) as f32).as_slice());
            if !top_fills.is_empty() {
                infill_exp = union_ex_2(&infill_exp, &offset_ex(top_infill_exp.as_slice(), top_infill_peri_overlap as f32));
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
                self.fill_no_overlap.extend(poly_without_overlap);
            }
        } // for each island
    }

    /// PerimeterGenerator.cpp:1713-1928 `void PerimeterGenerator::process_no_bridge(Surfaces& all_surfaces, coord_t
    /// perimeter_spacing, coord_t ext_perimeter_width)`. Orca: sacrificial bridge layer algorithm ported from SuperSlicer.
    ///
    /// The C++ keeps `Surface* surface = &all_surfaces[surface_idx]` over insertions into the vector; this reads
    /// `all_surfaces[surface_idx]`, which is what the pointer names wherever it is still valid.
    pub(crate) fn process_no_bridge(&mut self, all_surfaces: &mut Vec<Surface>, perimeter_spacing: i64, ext_perimeter_width: i64) {
        use counterbore_hole_bridging::*;
        let counterbore_hole_bridging = self.config.int("counterbore_hole_bridging");
        //store surface for bridge infill to avoid unsupported perimeters (but the first one, this one is always good)
        let Some(lower_slices) = self.lower_slices else { return };
        if counterbore_hole_bridging == CHB_NONE || lower_slices.is_empty() {
            return;
        }
        let enable_support = self.object_config.boolean("enable_support");
        let bridged_infill_margin = scale_(BRIDGE_INFILL_MARGIN);

        let mut surface_idx = 0usize;
        while surface_idx < all_surfaces.len() {
            let mut last: ExPolygons = vec![all_surfaces[surface_idx].expolygon.clone()];
            //compute our unsupported surface
            let unsupported = diff_ex_safety(last.as_slice(), lower_slices.as_slice());
            if !unsupported.is_empty() {
                //remove small overhangs
                let mut unsupported_filtered = offset2_ex(unsupported.as_slice(), (-perimeter_spacing) as f32, perimeter_spacing as f32);
                if !unsupported_filtered.is_empty() {
                    //extract only the useful part of the lower layer. The safety offset is really needed here.
                    let support = diff_ex_safety(last.as_slice(), unsupported.as_slice());
                    //only consider the part that can be bridged (really, by the bridge algorithm)
                    //first, separate into islands (ie, each ExPlolygon)
                    //only consider the bottom layer that intersect unsupported, to be sure it's only on our island.
                    //a detector per island
                    let mut bridgeable = ExPolygons::new();
                    for unsupported in &unsupported_filtered {
                        let mut detector = libslic3r::bridge_detector::BridgeDetector::new(unsupported.clone(), &support, perimeter_spacing);
                        if detector.detect_angle(std::f64::consts::PI * self.config.float("bridge_angle") / 180.) {
                            bridgeable.extend(union_ex_polygons(&detector.coverage_unclipped(-1., true)));
                        }
                    }
                    if bridgeable.is_empty() {
                        unsupported_filtered.clear();
                    } else if counterbore_hole_bridging == CHB_FILLED {
                        //check if we get everything or just the bridgeable area
                        //we bridge everything, even the not-bridgeable bits
                        let mut i = 0usize;
                        while i < unsupported_filtered.len() {
                            let poly_unsupp = &unsupported_filtered[i];
                            // Polygon.cpp `Polygon::simplify(double tolerance)` is `ExPolygon::simplify_p` of the contour alone.
                            let contour_simplified = simplify_p(&ExPolygon { contour: poly_unsupp.contour.clone(), holes: Vec::new() }, perimeter_spacing as f64);
                            let mut poly_unsupp_bigger = poly_unsupp.clone();
                            let contour_bigger = offset(&poly_unsupp_bigger.contour, bridged_infill_margin as f32);
                            if contour_bigger.len() == 1 {
                                poly_unsupp_bigger.contour = contour_bigger[0].clone();
                            }

                            //check convex, has some bridge, not overhang
                            if contour_simplified.len() == 1
                                && contour_bigger.len() == 1
                                && contour_simplified[0].concave_points(0.).is_empty()
                                && !intersection_ex(bridgeable.as_slice(), std::slice::from_ref(poly_unsupp)).is_empty()
                                && diff_ex_safety(
                                    std::slice::from_ref(&poly_unsupp_bigger),
                                    union_ex_2(&last, &offset_ex(bridgeable.as_slice(), (bridged_infill_margin + (perimeter_spacing / 2) as f64) as f32)).as_slice(),
                                )
                                .is_empty()
                            {
                                //ok, keep it
                                i += 1;
                            } else {
                                unsupported_filtered.remove(i);
                            }
                        }
                        unsupported_filtered = intersection_ex(
                            last.as_slice(),
                            offset2_ex(
                                unsupported_filtered.as_slice(),
                                (-perimeter_spacing / 2) as f32,
                                (bridged_infill_margin + (perimeter_spacing / 2) as f64) as f32,
                            )
                            .as_slice(),
                        );
                        for expol in &mut unsupported_filtered {
                            //check if the holes won't be covered by the upper layer
                            //TODO: if we want to do that, we must modify the geometry before making perimeters.
                            expol.holes.clear();

                            //detect inside volume
                            let mut surface_idx_other = 0usize;
                            while surface_idx_other < all_surfaces.len() {
                                if surface_idx != surface_idx_other
                                    && !intersection_ex(std::slice::from_ref(&*expol), std::slice::from_ref(&all_surfaces[surface_idx_other].expolygon)).is_empty()
                                {
                                    //this means that other_surf was inside an expol holes
                                    //as we removed them, we need to add a new one
                                    let new_poly = offset2_ex(
                                        std::slice::from_ref(&all_surfaces[surface_idx_other].expolygon),
                                        (-bridged_infill_margin - perimeter_spacing as f64) as f32,
                                        perimeter_spacing as f32,
                                    );
                                    for poly in &new_poly {
                                        let mut hole = poly.contour.clone();
                                        hole.make_clockwise();
                                        expol.holes.push(hole);
                                    }
                                    if new_poly.len() == 1 {
                                        all_surfaces[surface_idx_other].expolygon = new_poly[0].clone();
                                    } else {
                                        for poly in &new_poly {
                                            let mut new_surf = all_surfaces[surface_idx_other].clone();
                                            new_surf.expolygon = poly.clone();
                                            all_surfaces.push(new_surf);
                                        }
                                        all_surfaces.remove(surface_idx_other);
                                        if surface_idx_other < surface_idx {
                                            surface_idx -= 1;
                                        }
                                        surface_idx_other = surface_idx_other.wrapping_sub(1);
                                    }
                                }
                                surface_idx_other = surface_idx_other.wrapping_add(1);
                            }
                        }
                        //TODO: add other polys as holes inside this one (-margin)
                    } else if counterbore_hole_bridging == CHB_BRIDGES {
                        //simplify to avoid most of artefacts from printing lines.
                        let mut bridgeable_simplified = ExPolygons::new();
                        for poly in &bridgeable {
                            bridgeable_simplified.extend(union_ex_polygons(&simplify_p(poly, perimeter_spacing as f64)));
                        }
                        let w = ext_perimeter_width;
                        bridgeable_simplified = offset2_ex(bridgeable_simplified.as_slice(), (-w) as f32, w as f32);
                        //offset by perimeter spacing because the simplify may have reduced it a bit.
                        //it's not dangerous as it will be intersected by 'unsupported' later

                        let mut unbridgeable = unsupported_filtered.clone();
                        for expol in &mut unbridgeable {
                            expol.holes.clear();
                        }
                        unbridgeable = diff_ex(unbridgeable.as_slice(), bridgeable_simplified.as_slice());
                        unbridgeable = offset2_ex(unbridgeable.as_slice(), (-w * 2) as f32, (w * 2) as f32);
                        let mut bridges_temp = offset2_ex(
                            intersection_ex_safety(last.as_slice(), diff_ex(unsupported_filtered.as_slice(), unbridgeable.as_slice()).as_slice()).as_slice(),
                            (-w / 4) as f32,
                            (w / 4) as f32,
                        );
                        //remove the overhangs section from the surface polygons
                        let reference = last.clone();
                        // When support is enabled, do not remove the bridge area from the model surface,
                        // so that perimeters and overhang walls can still be generated for the supported overhang.
                        if !enable_support {
                            last = diff_ex(last.as_slice(), unsupported_filtered.as_slice());
                        }
                        let mut offset_to_do = bridged_infill_margin;
                        unbridgeable = diff_ex(unbridgeable.as_slice(), offset_ex(bridges_temp.as_slice(), w as f32).as_slice());
                        while offset_to_do > w as f64 * 1.5 {
                            unbridgeable = unbridgeable.offset2_ex((-w / 4) as f32, (w as f64 * 2.25) as f32, JoinType::jtSquare, DEFAULT_MITER_LIMIT);
                            bridges_temp = diff_ex(bridges_temp.as_slice(), unbridgeable.as_slice());
                            bridges_temp = bridges_temp.offset_ex(w as f32, JoinType::jtMiter, 6.);
                            unbridgeable = diff_ex(unbridgeable.as_slice(), offset_ex(bridges_temp.as_slice(), w as f32).as_slice());
                            offset_to_do -= w as f64;
                        }
                        unbridgeable = unbridgeable.offset_ex((w as f64 + offset_to_do) as f32, JoinType::jtSquare, DEFAULT_MITER_LIMIT);
                        bridges_temp = diff_ex(bridges_temp.as_slice(), unbridgeable.as_slice());
                        unsupported_filtered = offset_ex(bridges_temp.as_slice(), offset_to_do as f32);
                        unsupported_filtered = intersection_ex(unsupported_filtered.as_slice(), reference.as_slice());
                    } else {
                        unsupported_filtered.clear();
                    }

                    if !unsupported_filtered.is_empty() {
                        if !enable_support {
                            // Support is disabled: remove the bridge area from the model surface
                            // to prevent unsupported perimeters, and add the full area to fill_surfaces
                            // to ensure the gap is still filled.
                            self.append_fill_surfaces(&unsupported_filtered);
                            last = diff_ex_safety(last.as_slice(), unsupported_filtered.as_slice());
                            //remove "thin air" polygons (note: it assumes that all polygons below will be extruded)
                            let mut i = 0usize;
                            while i < last.len() {
                                if intersection_ex(support.as_slice(), std::slice::from_ref(&last[i])).is_empty() {
                                    let thin_air = last.remove(i);
                                    self.append_fill_surfaces(std::slice::from_ref(&thin_air));
                                } else {
                                    i += 1;
                                }
                            }
                        } else {
                            // Support is enabled: keep the model surface intact so that perimeters
                            // and overhang walls are generated normally. Shrink the bridge fill area
                            // inward by the perimeter zone width before appending, to avoid overlap
                            // with the perimeter walls.
                            let wall_loops = self.config.int("wall_loops").max(1) as i64;
                            let perimeter_zone = ext_perimeter_width / 2 + perimeter_spacing * (wall_loops - 1) + perimeter_spacing / 2;
                            let fill_safe = offset_ex(unsupported_filtered.as_slice(), (-perimeter_zone) as f32);
                            self.append_fill_surfaces(&fill_safe);
                        }
                    }
                }
            }
            if last.is_empty() {
                all_surfaces.remove(surface_idx);
            } else {
                all_surfaces[surface_idx].expolygon = last[0].clone();
                for expolygon in &last[1..] {
                    let mut surface = all_surfaces[surface_idx].clone();
                    surface.expolygon = expolygon.clone();
                    all_surfaces.push(surface);
                }
                surface_idx += 1;
            }
        }
    }
}

/// `ConfigOptionPercent::get_abs_value(double ratio_over)`: `ratio_over * this->value / 100`
pub(crate) fn percent_abs_value(value: f64, ratio_over: f64) -> f64 {
    ratio_over * value / 100.
}

/// `union_ex(const ExPolygons &poly1, const ExPolygons &poly2)`
pub(crate) fn union_ex_2(poly1: &[ExPolygon], poly2: &[ExPolygon]) -> ExPolygons {
    use libslic3r::clipper_utils::cpp::UnionEx;
    poly1.union_ex((poly2, false))
}

/// Surface.hpp:108 `bool is_bridge() const`
fn is_bridge(surface: &Surface) -> bool {
    surface.surface_type == SurfaceType::BottomBridge || surface.surface_type == SurfaceType::InternalBridge
}

/// `ExPolygon::medial_axis(double min_width, double max_width, ThickPolylines* polylines) const`
pub(crate) fn medial_axis(expolygon: &ExPolygon, min_width: f64, max_width: f64, polylines: &mut ThickPolylines) {
    let mut pp = Vec::new();
    expolygon.medial_axis_thick_polylines(min_width, max_width, &mut pp);
    polylines.extend(pp.iter().filter_map(pg_thick_polyline));
}

/// `ExtrusionEntityCollection::polygons_covered_by_width(const float scaled_epsilon)` (ExtrusionEntity.cpp:54-57, 85-89,
/// 326-330, ExtrusionEntityCollection.cpp:99-103)
fn polygons_covered_by_width(entities: &[ExtrusionEntityType], scaled_epsilon: f32) -> Polygons {
    let mut out = Polygons::new();
    let mut add = |path: &ExtrusionPath| {
        out.extend(path.polyline.offset(
            scale_((path.width as f32 / 2.) as f64) as f32 + scaled_epsilon,
            DEFAULT_LINE_JOIN_TYPE,
            DEFAULT_LINE_MITER_LIMIT,
            libslic3r::clipper_utils::cpp::DEFAULT_END_TYPE,
        ))
    };
    for entity in entities {
        match entity {
            ExtrusionEntityType::Path(path) => add(path),
            ExtrusionEntityType::Loop(l) => l.paths.iter().for_each(&mut add),
            ExtrusionEntityType::MultiPath(m) => m.paths.iter().for_each(&mut add),
            ExtrusionEntityType::Collection(_) => unreachable!("gap fill is paths and loops"),
        }
    }
    out
}

/// PerimeterGenerator.cpp:1365-1421, the nesting of the loops of an island: afterwards all loops should be in `contours[0]`.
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

/// PerimeterGenerator.cpp:1458-1556, the inner-outer-inner order of the walls of an island, which come ordered from external
/// to internal.
fn sandwich_order(entities: &mut [Entity]) {
    // Initiate reorder sequence to bring any index 1 (first internal) perimeters ahead of any second internal perimeters
    // Leaving these out of order will result in print defects on the external wall as they will be extruded prior to any
    // external wall. To do the re-ordering, we are creating two extrusion arrays - reordered_extrusions which will contain
    // the reordered extrusions and skipped_extrusions will contain the ones that were skipped in the scan
    let mut reordered_extrusions: Vec<Entity> = Vec::new();
    let mut skipped_extrusions: Vec<Entity> = Vec::new();
    let mut found_second_internal = false; // helper variable to indicate the start of a new island

    for extrusion_to_reorder in entities.iter() {
        //scan the perimeters to reorder
        match extrusion_to_reorder.inset_idx {
            0 => {
                // external perimeter
                if found_second_internal {
                    //new island - move skipped extrusions to reordered array
                    reordered_extrusions.append(&mut skipped_extrusions);
                }
                reordered_extrusions.push(extrusion_to_reorder.clone());
            }
            // first internal perimeter
            1 => reordered_extrusions.push(extrusion_to_reorder.clone()),
            _ => {
                // second internal+ perimeter -> put them in the skipped extrusions array
                skipped_extrusions.push(extrusion_to_reorder.clone());
                found_second_internal = true;
            }
        }
    }
    if entities.len() > reordered_extrusions.len() {
        // we didnt find any more islands, so lets move the remaining skipped perimeters to the reordered extrusions list.
        reordered_extrusions.append(&mut skipped_extrusions);
    }

    // Now start the sandwich mode wall re-ordering using the reordered_extrusions as the basis
    // scan to find the external perimeter, first internal, second internal and last perimeter in the island.
    // We then advance the position index to move to the second "island" and continue until there are no more
    // perimeters left.
    let size = reordered_extrusions.len() as i32;
    let mut position = 0i32; // index to run the re-ordering for multiple external perimeters in a single island.
    while position < size {
        // initialise all index values to -1
        let mut outer = -1i32;
        let mut first_internal = -1i32;
        let mut second_internal = -1i32;
        let mut max_internal = size - 1; // initialise the maximum internal perimeter to the last perimeter on the extrusion list
        // run through the walls to get the index values that need re-ordering until the first one for each
        // is found. Start at "position" index to enable the for loop to iterate for multiple external
        // perimeters in a single island
        let mut arr_i = position;
        while arr_i < size {
            let inset_idx = reordered_extrusions[arr_i as usize].inset_idx;
            match inset_idx {
                0 if outer == -1 => outer = arr_i,
                1 if first_internal == -1 && arr_i > outer && outer != -1 => first_internal = arr_i,
                2 if second_internal == -1 && arr_i > first_internal && outer != -1 => second_internal = arr_i,
                _ => {}
            }
            if outer > -1 && first_internal > -1 && second_internal > -1 && inset_idx == 0 {
                // found a new external perimeter after we've found all three perimeters to re-order -> this means we entered a new island.
                arr_i -= 1; //step back one perimeter
                max_internal = arr_i; // new maximum internal perimeter is now this as we have found a new external perimeter, hence a new island.
                break; // exit the for loop
            }
            arr_i += 1;
        }

        if outer > -1 && first_internal > -1 && second_internal > -1 {
            // found perimeters to re-order?
            let mut inner_outer_extrusions: Vec<Entity> = Vec::new(); // temporary collection to hold extrusions for reordering

            // go inside out towards the external perimeter (perimeters in reverse order) and store all internal perimeters until the first one identified with inset index 2
            for arr_j in (position..=max_internal).rev() {
                if arr_j >= second_internal {
                    inner_outer_extrusions.push(reordered_extrusions[arr_j as usize].clone());
                }
            }

            // go outside in and map the remaining perimeters (external and first internal wall(s)) using the outside in wall order
            for arr_j in position..second_internal {
                inner_outer_extrusions.push(reordered_extrusions[arr_j as usize].clone());
            }

            // replace perimeter array with the new re-ordered array
            for arr_j in position..=max_internal {
                entities[arr_j as usize] = inner_outer_extrusions[(arr_j - position) as usize].clone();
            }
        } else {
            break;
        }
        // go to the next perimeter from the current position to continue scanning for external walls in the same island
        position = arr_i + 1;
    }
}
