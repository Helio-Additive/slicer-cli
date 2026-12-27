//! Fill/FillBase.hpp and Fill/FillBase.cpp: the parameters of an infill, `class Fill`, and how infill lines are connected,
//! doubled and joined. `connect_base_support` and the graph of the line ends on the boundary are the shared crate's.

use crate::clipper_utils::*;
use crate::adaptive_infill_field::AdaptiveInfillField;
use crate::fill_corner_smoothing::{corner_smoothing_tolerance, CornerSmoothing};
use crate::infill_pattern::{AdaptiveInfillGradient, AdaptiveInfillMode, CenterOfSurfacePattern, InfillPattern, SurfaceFillOrder};
use crate::libslic3r::SCALING_FACTOR;
use crate::pellet_single_path::{pellet_chain_or_connect_infill, pellet_connect_infill};
use crate::variable_width::variable_width;
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::clipper::{libcxx_sort, EndType, JoinType};
use libslic3r::clipper_utils::cpp::{Clipper2Utils, MultiPointsProvider, Provider};
use libslic3r::extrusion_entity::{extrusion_entities_append_loops_and_paths, extrusion_entities_append_paths, is_bridge, ExtrusionEntity, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionRole};
use libslic3r::fill::fill_adaptive::Octree;
use libslic3r::fill::fill_base::{
    closed_contour_distance_ccw, closed_contour_distance_cw, could_connect_next, could_connect_prev, create_boundary_infill_graph,
    get_and_update_merged_with, path_length_along_contour_ccw, take, take_limited, BoundaryInfillGraph, Fill as SharedFill, BOUNDARY_IDX_UNCONNECTED,
};
use libslic3r::fill::lightning::generator::Generator;
use libslic3r::flow::Flow;
use libslic3r::geometry::{segments_intersect, BoundingBox, ExPolygon, ExPolygons, Line, Point, Points, Polygon, Polyline, Polylines, ThickPolyline, ThickPolylines};
use libslic3r::libslic3r::{EPSILON, RESOLUTION};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::shortest_path::{chain_points, chain_polylines, entity_first_point, entity_last_point};
use libslic3r::surface::{Surface, SurfaceType};
use libslic3r::{Coord, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::fill_base::polygons_covered_by_spacing;
pub use libslic3r_snapmaker::fill_base::{rotate_back, set_reverse, InfillFailedException, InfillResult, LockRegionParam};
use libslic3r_snapmaker::libslic3r::{scale_, INSET_OVERLAP_TOLERANCE};
use libslic3r_snapmaker::perimeter_generator::medial_axis;
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

/// libslic3r.h:109 `SCALED_EPSILON`
pub(crate) const SCALED_EPSILON: f64 = EPSILON / SCALING_FACTOR;

/// PrintConfig.hpp:209-211 `enum GapFillTarget`
const GFT_EVERYWHERE: i32 = 0;
const GFT_NOWHERE: i32 = 2;

/// FillBase.hpp:57-139 `struct FillParams`
#[derive(Clone)]
pub struct FillParams<'a> {
    /// Fill density, fraction in <0, 1>
    pub density: f32,
    pub multiline: i32,
    /// Length of an infill anchor along the perimeter.
    /// 1000mm is roughly the maximum length line that fits into a 32bit coord_t.
    pub anchor_length: f32,
    pub anchor_length_max: f32,
    /// G-code resolution.
    pub resolution: f64,
    /// Don't adjust spacing to fill the space evenly.
    pub dont_adjust: bool,
    /// Monotonic infill - strictly left to right for better surface quality of top infills.
    pub monotonic: bool,
    /// For Concentric infill, to switch between Classic and Arachne.
    pub use_arachne: bool,
    /// Layer height for Concentric infill with Arachne.
    pub layer_height: f64,
    /// For Gyroid: when true, use the parameterized "optimized" variant.
    pub gyroid_optimized: bool,
    /// For TPMS: grade the density from the surface to the interior of the object. Density fraction.
    pub adaptive_infill_mode: AdaptiveInfillMode,
    pub adaptive_infill_interior_density: f32,
    pub adaptive_infill_gradient: AdaptiveInfillGradient,
    /// Orca: corner smoothing factor in the range [0, 1].
    pub smooth_factor: f64,
    /// For Lateral lattice
    pub lateral_lattice_angle_1: f64,
    pub lateral_lattice_angle_2: f64,
    pub pattern: InfillPattern,
    /// For Lateral Honeycomb
    pub infill_overhang_angle: f32,
    pub flow: Flow,
    pub extrusion_role: ExtrusionRole,
    pub using_internal_flow: bool,
    /// BBS: only used for new top surface pattern
    pub no_extrusion_overlap: f32,
    /// `const PrintRegionConfig* config`
    pub config: Option<&'a DynamicPrintConfig>,
    /// do not sort the lines, just simply connect them
    pub dont_sort: bool,
    pub can_reverse: bool,
    /// Orca: forced print order of surface fill loops/fragments for center-based patterns
    /// (Concentric, Archimedean Chords, Octagram Spiral). Default keeps shortest-path ordering.
    pub fill_order: SurfaceFillOrder,
    /// move infill to get cross zag pattern
    pub horiz_move: f32,
    pub symmetric_infill_y_axis: bool,
    pub infill_complete_top: bool,
    pub symmetric_y_axis: i64,
    pub locked_zag: bool,
    pub infill_lock_depth: f32,
    pub skin_infill_depth: f32,
    pub center_of_surface_pattern: CenterOfSurfacePattern,
    /// Pellet printers (GingerSlicer), see pellet_single_path.rs: join the infill into one path along the inner wall
    pub connect_polygons: bool,
    /// the joined line is doubled later, not printed itself
    pub multiline_intermediate: bool,
    /// prefer the path that covers the most wall
    pub sparse_wall_lining: bool,
}

impl Default for FillParams<'_> {
    fn default() -> Self {
        Self {
            density: 0.,
            multiline: 1,
            anchor_length: 1000.,
            anchor_length_max: 1000.,
            resolution: 0.0125,
            dont_adjust: true,
            monotonic: false,
            use_arachne: false,
            layer_height: 0.,
            gyroid_optimized: false,
            adaptive_infill_mode: AdaptiveInfillMode::Disabled,
            adaptive_infill_interior_density: 0.,
            adaptive_infill_gradient: AdaptiveInfillGradient::Linear,
            smooth_factor: 0.,
            lateral_lattice_angle_1: 0.,
            lateral_lattice_angle_2: 0.,
            pattern: InfillPattern::Rectilinear,
            infill_overhang_angle: 60.,
            flow: Flow::default_constructed(),
            extrusion_role: ExtrusionRole::None,
            using_internal_flow: false,
            no_extrusion_overlap: 0.,
            config: None,
            dont_sort: false,
            can_reverse: true,
            fill_order: SurfaceFillOrder::Default,
            horiz_move: 0.,
            symmetric_infill_y_axis: false,
            infill_complete_top: false,
            symmetric_y_axis: 0,
            locked_zag: false,
            infill_lock_depth: 0.,
            skin_infill_depth: 0.,
            center_of_surface_pattern: CenterOfSurfacePattern::EachSurface,
            connect_polygons: false,
            multiline_intermediate: false,
            sparse_wall_lining: false,
        }
    }
}

impl FillParams<'_> {
    pub fn full_infill(&self) -> bool {
        self.density > 0.9999f32
    }

    /// Don't connect the fill lines around the inner perimeter.
    pub fn dont_connect(&self) -> bool {
        self.anchor_length_max < 0.05f32
    }

    /// FillBase.hpp:103. The corner smoothing in scaled coordinates.
    pub fn corner_smoothing(&self) -> CornerSmoothing {
        CornerSmoothing { factor: self.smooth_factor, tolerance: scale_(corner_smoothing_tolerance(self.resolution)) }
    }

    /// The members that the shared functions read.
    pub fn shared(&self) -> libslic3r::fill::FillParams {
        let mut params = libslic3r::fill::FillParams::new();
        params.density = self.density as f64;
        params.multiline = self.multiline;
        params.anchor_length = self.anchor_length as f64;
        params.anchor_length_max = self.anchor_length_max as f64;
        params.resolution = self.resolution;
        params.dont_adjust = self.dont_adjust;
        params.monotonic = self.monotonic;
        params.use_arachne = self.use_arachne;
        params.layer_height = self.layer_height;
        params.flow = self.flow;
        params.extrusion_role = self.extrusion_role;
        params.using_internal_flow = self.using_internal_flow;
        params.dont_sort = self.dont_sort;
        params.can_reverse = self.can_reverse;
        params.horiz_move = self.horiz_move;
        params.symmetric_infill_y_axis = self.symmetric_infill_y_axis;
        params.symmetric_y_axis = self.symmetric_y_axis;
        params.locked_zag = self.locked_zag;
        params
    }
}

/// FillBase.hpp:142-277 `class Fill` and the classes made from it: `pattern` says which one this is.
pub struct Fill<'a> {
    pub pattern: InfillPattern,
    /// `layer_id`, `z`, `spacing`, `overlap`, `angle`, `link_max_length`, `loop_clipping`, `bounding_box`
    pub base: SharedFill,
    /// Orca: Fill direction is fixed absolute angle if SurfaceFillParams.fixed_angle or config.ironing_angle_fixed
    pub fixed_angle: bool,
    /// Octree builds on mesh for usage in the adaptive cubic infill
    pub adapt_fill_octree: Option<&'a Octree>,
    /// Orca: the density field of the object for the TPMS patterns
    pub adaptive_infill_field: Option<&'a AdaptiveInfillField>,
    /// FillLightning.hpp:25 `Generator *generator`
    pub generator: Option<&'a Generator>,
    /// PrintConfig and PrintObjectConfig are used by infills that use Arachne (Concentric and FillEnsuring).
    /// Orca: also used by gap fill function.
    pub print_config: Option<&'a DynamicPrintConfig>,
    pub print_object_config: Option<&'a DynamicPrintConfig>,
    /// BBS: all no overlap expolygons in same layer
    pub no_overlap_expolygons: ExPolygons,
    /// FillRectilinear.hpp:224 `LockRegionParam lock_param` of `FillLockedZag`
    pub lock_param: LockRegionParam,
    pub dont_alternate_fill_direction: bool,
}

impl<'a> Fill<'a> {
    /// FillBase.cpp:65-104 `Fill::new_from_type(const InfillPattern type)`
    pub fn new_from_type(pattern: InfillPattern) -> Self {
        Self {
            pattern,
            base: SharedFill::new(),
            fixed_angle: false,
            adapt_fill_octree: None,
            adaptive_infill_field: None,
            generator: None,
            print_config: None,
            print_object_config: None,
            no_overlap_expolygons: ExPolygons::new(),
            lock_param: LockRegionParam::default(),
            dont_alternate_fill_direction: false,
        }
    }

    /// FillBase.hpp:162 and 157 `use_bridge_flow()`: no pattern returns true.
    pub fn use_bridge_flow(_pattern: InfillPattern) -> bool {
        false
    }

    /// FillBase.hpp:165 and its overrides. Do not sort the fill lines to optimize the print head path?
    pub fn no_sort(&self) -> bool {
        use InfillPattern::*;
        matches!(self.pattern, Monotonic | MonotonicLine | Concentric | SpiralInset | ConcentricInternal)
    }

    /// FillBase.hpp of the pellet printers. Whether an infill joined into one path may be entered from either end although
    /// `no_sort()` is set.
    fn reversible_when_connected(&self) -> bool {
        matches!(self.pattern, InfillPattern::Concentric | InfillPattern::Monotonic | InfillPattern::MonotonicLine)
    }

    /// FillBase.hpp:170 and its overrides. Return true if infill has a consistent pattern between layers.
    pub fn has_consistent_pattern(&self) -> bool {
        use InfillPattern::*;
        matches!(self.pattern, ZigZag | CrossZag | LockedZag)
    }

    /// FillBase.hpp:213 and its overrides. Orca: Is the pattern laid out from the origin instead of the bounding box center?
    pub fn aligned_to_origin(&self) -> bool {
        use InfillPattern::*;
        matches!(self.pattern, Honeycomb | Honeycomb3D | CrossHatch | Gyroid | TpmsD | TpmsFK)
    }

    /// FillBase.hpp:256 and its overrides
    fn _layer_angle(&self, idx: usize) -> f32 {
        use InfillPattern::*;
        match self.pattern {
            AlignedRectilinear | Grid | LateralLattice | Triangles | Stars | Cubic | QuarterCubic | LateralHoneycomb | SupportBase
            | ArchimedeanChords | HilbertCurve | OctagramSpiral => 0.,
            Honeycomb => (PI / 3.) as f32 * (idx % 3) as f32,
            _ => {
                if !self.fixed_angle && idx & 1 != 0 {
                    (PI / 2.) as f32
                } else {
                    0.
                }
            }
        }
    }

    /// FillBase.cpp:421-466 `Fill::_infill_direction(const Surface *surface) const`. Returns orientation of the infill and
    /// the reference point of the infill pattern.
    pub fn _infill_direction(&self, surface: &Surface) -> (f32, Point) {
        //Orca: Do not alternate direction if Fill.fixed_angle is true
        self.base._infill_direction_with(surface, |idx| if self.fixed_angle || self.dont_alternate_fill_direction { 0. } else { self._layer_angle(idx) })
    }

    /// FillBase.cpp:1715-1729 `Fill::extended_object_bounding_box() const`
    pub fn extended_object_bounding_box(&self) -> BoundingBox {
        // Orca: Extend about the box center, which separated infills move off the origin.
        let c = self.base.bounding_box.center();
        let mut out = self.base.bounding_box;
        out.translate(Point::new(-c.x, -c.y));
        out.merge_point(Point::new(out.min.y, out.min.x));
        out.merge_point(Point::new(out.max.y, out.max.x));

        // The bounding box is scaled by sqrt(2.) to ensure that the bounding box
        // covers any possible rotations.
        out = out.scaled(2f64.sqrt());
        out.translate(c);
        out
    }

    /// BoundingBox.hpp `empty(this->bounding_box)`
    pub(crate) fn bounding_box_empty(&self) -> bool {
        let bb = &self.base.bounding_box;
        !bb.is_defined() || bb.min.x >= bb.max.x || bb.min.y >= bb.max.y
    }

    /// `scale_(this->spacing)`
    pub(crate) fn scaled_spacing(&self) -> f64 {
        scale_(self.base.spacing)
    }

    /// `float(scale_(this->overlap - c * this->spacing))`, one fused operation.
    pub(crate) fn overlap_less_spacing(&self, c: f64) -> f32 {
        scale_((-c).mul_add(self.base.spacing, self.base.overlap)) as f32
    }

    /// `Fill::fill_surface(const Surface *surface, const FillParams &params)`, the one of the class.
    pub fn fill_surface(&mut self, surface: &Surface, params: &FillParams) -> InfillResult<Polylines> {
        use InfillPattern::*;
        match self.pattern {
            Rectilinear | AlignedRectilinear | ZigZag | CrossZag | LockedZag | Monotonic | MonotonicLine | Grid | LateralLattice | Triangles
            | Stars | Cubic | QuarterCubic | LateralHoneycomb | SupportBase => self.fill_surface_rectilinear(surface, params),
            _ => {
                // FillBase.cpp:131-150 Perform offset.
                let mut expp = offset_ex(&surface.expolygon, self.overlap_less_spacing(0.5));
                // Orca: Separated infills move the box center onto each body; origin-aligned patterns follow it.
                let shift = if self.aligned_to_origin() && !self.bounding_box_empty() { self.base.bounding_box.center() } else { Point::new(0, 0) };
                expp.iter_mut().for_each(|expoly| expoly.translate(Point::new(-shift.x, -shift.y)));
                // Create the infills for each of the regions.
                let mut polylines_out = Polylines::new();
                for expoly in expp {
                    let direction = self._infill_direction(surface);
                    self._fill_surface_single(params, surface.thickness_layers, direction, expoly, &mut polylines_out)?;
                }
                polylines_out.iter_mut().for_each(|pl| pl.translate(shift));
                Ok(polylines_out)
            }
        }
    }

    /// `_fill_surface_single(const FillParams &, unsigned int, const std::pair<float, Point> &, ExPolygon, Polylines &)` of
    /// the class
    fn _fill_surface_single(
        &mut self,
        params: &FillParams,
        thickness_layers: usize,
        direction: (f32, Point),
        expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) -> InfillResult<()> {
        use InfillPattern::*;
        match self.pattern {
            Concentric => crate::fill_concentric::fill_surface_single(self, params, direction, expolygon, polylines_out),
            SpiralInset => crate::fill_spiral_inset::fill_surface_single(self, params, direction, expolygon, polylines_out),
            // FillConcentricInternal has only the one of Arachne
            ConcentricInternal => {}
            Honeycomb => crate::fill_honeycomb::fill_surface_single(self, params, direction, expolygon, polylines_out),
            Honeycomb3D => crate::fill_3d_honeycomb::fill_surface_single(self, params, thickness_layers, expolygon, polylines_out),
            Gyroid => crate::fill_gyroid::fill_surface_single(self, params, expolygon, polylines_out),
            TpmsD => crate::fill_tpms_d::fill_surface_single(self, params, expolygon, polylines_out),
            TpmsFK => crate::fill_tpms_fk::fill_surface_single(self, params, expolygon, polylines_out),
            CrossHatch => crate::fill_cross_hatch::fill_surface_single(self, params, expolygon, polylines_out),
            Line => crate::fill_line::fill_surface_single(self, params, direction, expolygon, polylines_out),
            ArchimedeanChords | HilbertCurve | OctagramSpiral => {
                crate::fill_plane_path::fill_surface_single(self, params, direction, expolygon, polylines_out)
            }
            AdaptiveCubic | SupportCubic => crate::fill_adaptive::fill_surface_single(self, params, thickness_layers, expolygon, polylines_out),
            Lightning => crate::fill_lightning::fill_surface_single(self, params, expolygon, polylines_out),
            Rectilinear | AlignedRectilinear | ZigZag | CrossZag | LockedZag | Monotonic | MonotonicLine | Grid | LateralLattice | Triangles
            | Stars | Cubic | QuarterCubic | LateralHoneycomb | SupportBase => unreachable!("FillRectilinear has its own fill_surface"),
        }
        Ok(())
    }

    /// FillBase.cpp:152-161 `Fill::fill_surface_arachne`
    pub fn fill_surface_arachne(&mut self, surface: &Surface, params: &FillParams) -> Result<ThickPolylines> {
        // Perform offset.
        let expp = offset_ex(&surface.expolygon, self.overlap_less_spacing(0.5));
        // Create the infills for each of the regions.
        let mut thick_polylines_out = ThickPolylines::new();
        for expoly in expp {
            // (Only FillConcentric and FillSpiralInset have a `_fill_surface_single` for thick lines.)
            match self.pattern {
                InfillPattern::Concentric => crate::fill_concentric::fill_surface_single_arachne(self, params, expoly, &mut thick_polylines_out)?,
                InfillPattern::SpiralInset => crate::fill_spiral_inset::fill_surface_single_arachne(self, params, expoly, &mut thick_polylines_out)?,
                _ => {}
            }
        }
        Ok(thick_polylines_out)
    }

    /// FillBase.cpp:164-229 `Fill::fill_surface_extrusion`. BBS: this method is used to fill the ExtrusionEntityCollection.
    /// It call fill_surface by default
    pub fn fill_surface_extrusion(&mut self, surface: &Surface, params: &FillParams, out: &mut Vec<ExtrusionEntityType>) -> Result<()> {
        match self.pattern {
            InfillPattern::LockedZag => return self.fill_surface_extrusion_locked_zag(surface, params, out),
            InfillPattern::ConcentricInternal => return crate::fill_concentric_internal::fill_surface_extrusion(self, params, out),
            _ => {}
        }
        let mut polylines = Polylines::new();
        let mut thick_polylines = ThickPolylines::new();
        if params.use_arachne {
            thick_polylines = self.fill_surface_arachne(surface, params)?;
        } else if let Ok(lines) = self.fill_surface(surface, params) {
            polylines = lines;
        }

        if !polylines.is_empty() || !thick_polylines.is_empty() {
            // calculate actual flow from spacing (which might have been adjusted by the infill
            // pattern generator)
            let (flow_mm3_per_mm, flow_width) = self.actual_flow(&params.flow, params)?;
            // Save into layer.
            let mut eec = ExtrusionEntityCollection::new();
            // Only concentric fills are not sorted.
            eec.no_sort = self.no_sort() && !(params.connect_polygons && self.reversible_when_connected());
            // ORCA: special flag for flow rate calibration
            let is_flow_calib = params.extrusion_role == ExtrusionRole::TopSolidInfill && self.calib_flowrate_topinfill_special_order();
            // Orca: a forced surface fill order must survive the G-code path planner, which would
            // otherwise re-chain and possibly reverse the paths. The same applies to the flow rate
            // calibration's special toolpath order.
            let keep_fill_order = params.fill_order != SurfaceFillOrder::Default;
            if is_flow_calib || keep_fill_order {
                eec.no_sort = true;
            }
            if params.use_arachne {
                let new_flow = params.flow.with_spacing(self.base.spacing)?;
                variable_width(&thick_polylines, params.extrusion_role, &new_flow, &mut eec.entities);
            } else if params.connect_polygons {
                // Pellet printers (GingerSlicer): a closed path is a loop, which can start where the last wall ends.
                extrusion_entities_append_loops_and_paths(&mut eec.entities, polylines, params.extrusion_role, flow_mm3_per_mm, flow_width as f32, params.flow.height() as f32);
            } else {
                // Orca: sparse infill lines whose ends are next to each other print as one path, without a travel between them.
                if params.extrusion_role == ExtrusionRole::InternalInfill && !eec.no_sort {
                    join_close_ends(&mut polylines, scale_(2. * self.base.spacing), params.can_reverse);
                }
                extrusion_entities_append_paths(&mut eec.entities, polylines, params.extrusion_role, flow_mm3_per_mm, flow_width as f32, params.flow.height() as f32);
            }
            if !params.can_reverse || is_flow_calib || keep_fill_order {
                eec.entities.iter_mut().for_each(set_reverse);
            }

            // Orca: run gap fill
            self._create_gap_fill(surface, params, &mut eec)?;
            out.push(ExtrusionEntityType::Collection(Box::new(eec)));
        }
        Ok(())
    }

    /// FillBase.cpp:178-193, FillRectilinear.cpp: `flow_mm3_per_mm` and `flow_width`.
    pub(crate) fn actual_flow(&self, flow: &Flow, params: &FillParams) -> Result<(f64, f64)> {
        if params.using_internal_flow {
            // if we used the internal flow we're not doing a solid infill
            // so we can safely ignore the slight variation that might have
            // been applied to f->spacing
            Ok((flow.mm3_per_mm()?, flow.width()))
        } else {
            let new_flow = flow.with_spacing(self.base.spacing)?;
            Ok((new_flow.mm3_per_mm()?, new_flow.width()))
        }
    }

    /// `this->print_object_config->has("calib_flowrate_topinfill_special_order") && ...->getBool()`
    pub(crate) fn calib_flowrate_topinfill_special_order(&self) -> bool {
        self.print_object_config.is_some_and(|config| config.boolean("calib_flowrate_topinfill_special_order"))
    }

    /// FillBase.cpp:341-394 `Fill::_create_gap_fill`. Orca: Dedicated function to calculate gap fill lines for the provided
    /// surface, according to the print object parameters and append them to the out ExtrusionEntityCollection.
    fn _create_gap_fill(&self, surface: &Surface, params: &FillParams, out: &mut ExtrusionEntityCollection) -> Result<()> {
        //Orca: just to be safe, check against null pointer for the print object config and if NULL return.
        let Some(print_object_config) = self.print_object_config else {
            return Ok(());
        };

        // Orca: Enable gap fill as per the user preference. Return early if gap fill is to not be applied.
        let gap_fill_target = print_object_config.int("gap_fill_target");
        if gap_fill_target == GFT_NOWHERE || (surface.surface_type == SurfaceType::InternalSolid && gap_fill_target != GFT_EVERYWHERE) {
            return Ok(());
        }

        let new_flow = params.flow;
        let unextruded_areas = diff_ex(
            self.no_overlap_expolygons.as_slice(),
            union_ex_polygons(&polygons_covered_by_spacing(&out.entities, 10.)?).as_slice(),
        );
        let mut gapfill_areas = union_ex(unextruded_areas.as_slice());
        if !self.no_overlap_expolygons.is_empty() {
            gapfill_areas = intersection_ex(gapfill_areas.as_slice(), self.no_overlap_expolygons.as_slice());
        }

        if !gapfill_areas.is_empty() && params.density >= 1. {
            let min = 0.2 * new_flow.scaled_spacing() as f64 * (1. - INSET_OVERLAP_TOLERANCE);
            let max = 2. * new_flow.scaled_spacing() as f64;
            let gaps_ex = diff_ex(
                opening_ex(gapfill_areas.as_slice(), (min / 2.) as f32).as_slice(),
                offset2_ex(gapfill_areas.as_slice(), -((max / 2.) as f32), (max / 2. + CLIPPER_SAFETY_OFFSET as f64) as f32).as_slice(),
            );
            //BBS: sort the gap_ex to avoid mess travel
            let ordering_points: Points = gaps_ex.iter().map(|ex| ex.contour.points[0]).collect();
            let order2 = chain_points(&ordering_points, None);

            let mut polylines = ThickPolylines::new();
            for i in order2 {
                let mut ex = gaps_ex[i].clone();
                //BBS: Use DP simplify to avoid duplicated points and accelerate medial-axis calculation as well.
                let tolerance = RESOLUTION / SCALING_FACTOR * 0.1;
                ex.contour.douglas_peucker(tolerance);
                for hole in &mut ex.holes {
                    hole.douglas_peucker(tolerance);
                }
                medial_axis(&ex, min, max, &mut polylines);
            }

            if !polylines.is_empty() && !is_bridge(params.extrusion_role) {
                let config = params.config.expect("the gap fill reads the configuration of the region");
                let filter_out_gap_fill = scale_(config.float("filter_out_gap_fill"));
                polylines.retain(|p| !(p.length() < filter_out_gap_fill));

                if out.no_sort {
                    insert_gap_fill(&polylines, &params.flow, &mut out.entities);
                } else {
                    variable_width(&polylines, ExtrusionRole::GapFill, &params.flow, &mut out.entities);
                }
            }
        }
        Ok(())
    }

    /// FillBase.cpp:2088-2098 `Fill::chain_or_connect_infill`
    pub(crate) fn chain_or_connect_infill(infill_ordered: Polylines, boundary: &ExPolygon, polylines_out: &mut Polylines, spacing: f64, params: &FillParams) {
        if !infill_ordered.is_empty() {
            if params.dont_connect() {
                if infill_ordered.len() > 1 {
                    polylines_out.extend(chain_polylines(infill_ordered, None));
                } else {
                    polylines_out.extend(infill_ordered);
                }
            } else if params.connect_polygons {
                pellet_chain_or_connect_infill(infill_ordered, boundary, polylines_out, spacing, params);
            } else {
                connect_infill_expolygon(infill_ordered, boundary, polylines_out, spacing, params);
            }
        }
    }
}

/// FillBase.cpp:232-337 `static void insert_gap_fill(const ThickPolylines &gaps, const Flow &flow, ExtrusionEntitiesPtr
/// &entities)`: puts the gap fill between the extrusions of a fill whose order is kept, each gap where it adds the least
/// travel after the last extrusion that borders it, unless appending all of them travels no farther.
fn insert_gap_fill(gaps: &[ThickPolyline], flow: &Flow, entities: &mut Vec<ExtrusionEntityType>) {
    if entities.is_empty() {
        variable_width(&gaps.to_vec(), ExtrusionRole::GapFill, flow, entities);
        return;
    }
    const NPOS: usize = usize::MAX;
    // An extrusion of the fill, or gaps[gap], with the points where the nozzle enters and leaves it.
    #[derive(Clone, Copy)]
    struct Item {
        in_: Point,
        out: Point,
        gap: usize,
        reversed: bool,
    }
    let distance = |a: Point, b: Point| distance_f64(a, b);
    let first_point = |gap: usize| gaps[gap].points[0];
    let last_point = |gap: usize| gaps[gap].points[gaps[gap].points.len() - 1];
    let closed = |gap: usize| first_point(gap) == last_point(gap);
    // GCode::extrude_loop starts a loop at its point nearest the nozzle.
    let travel = |seq: &[Item]| {
        let mut sum = 0.;
        let mut at = seq[0].out;
        for it in &seq[1..] {
            let loops = it.gap != NPOS && closed(it.gap);
            let in_ = if loops { closest_point(&gaps[it.gap].points, at) } else { it.in_ };
            sum += distance(at, in_);
            at = if loops { in_ } else { it.out };
        }
        sum
    };

    // The last extrusion of the fill that borders each gap: the gap fill goes after it.
    let mut after = vec![NPOS; gaps.len()];
    {
        let mut lines: Vec<Line> = Vec::new();
        let mut owner: Vec<usize> = Vec::new();
        for (i, entity) in entities.iter().enumerate() {
            for pl in as_polylines(entity) {
                for line in pl.points.windows(2) {
                    lines.push(Line::new(line[0], line[1]));
                    owner.push(i);
                }
            }
        }
        let distancer = LinesDistancer::new(lines);
        let spacing = flow.scaled_spacing() as f64;
        for (gap, pl) in gaps.iter().enumerate() {
            if pl.widths.is_empty() {
                continue;
            }
            let max_width = pl.widths.iter().copied().fold(pl.widths[0], |a, b| if a < b { b } else { a });
            let radius = 0.5f64.mul_add(max_width, spacing);
            for pts in pl.points.windows(2) {
                let a = (pts[0].x as f64, pts[0].y as f64);
                let b = (pts[1].x as f64, pts[1].y as f64);
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let steps = (((dx * dx + dy * dy).sqrt() / (0.5 * spacing)).ceil() as usize).max(1);
                for k in 0..=steps {
                    let t = k as f64 / steps as f64;
                    for line in distancer.all_lines_in_radius(Point::new((a.0 + t * dx) as Coord, (a.1 + t * dy) as Coord), radius) {
                        if after[gap] == NPOS || owner[line] > after[gap] {
                            after[gap] = owner[line];
                        }
                    }
                }
            }
        }
    }

    let mut items: Vec<Item> = Vec::with_capacity(entities.len() + gaps.len());
    for ee in entities.iter() {
        items.push(Item { in_: entity_first_point(ee), out: entity_last_point(ee), gap: NPOS, reversed: false });
    }
    let mut appended = items.clone();
    for gap in 0..gaps.len() {
        appended.push(Item { in_: first_point(gap), out: last_point(gap), gap, reversed: false });
        let mut best = f64::MAX;
        let mut best_slot = 0;
        let mut best_item = Item { in_: Point::new(0, 0), out: Point::new(0, 0), gap: 0, reversed: false };
        let mut extrusions_before = 0;
        for slot in 0..=items.len() {
            if slot > 0 && items[slot - 1].gap == NPOS {
                extrusions_before += 1;
            }
            if after[gap] != NPOS && extrusions_before <= after[gap] {
                continue;
            }
            let prev = (slot > 0).then(|| items[slot - 1].out);
            let next = (slot < items.len()).then(|| items[slot].in_);
            let mut consider = |in_: Point, out: Point, reversed: bool| {
                let added = prev.map_or(0., |prev| distance(prev, in_)) + next.map_or(0., |next| distance(out, next))
                    - match (prev, next) {
                        (Some(prev), Some(next)) => distance(prev, next),
                        _ => 0.,
                    };
                if added < best {
                    best = added;
                    best_slot = slot;
                    best_item = Item { in_, out, gap, reversed };
                }
            };
            if closed(gap) {
                let entry = closest_point(&gaps[gap].points, prev.or(next).expect("a slot has an extrusion on one side"));
                consider(entry, entry, false);
            } else {
                consider(first_point(gap), last_point(gap), false);
                consider(last_point(gap), first_point(gap), true);
            }
        }
        items.insert(best_slot, best_item);
    }
    if travel(&appended) <= travel(&items) {
        items = appended;
    }

    let mut out: Vec<ExtrusionEntityType> = Vec::with_capacity(entities.len() + gaps.len());
    let mut next_entity = std::mem::take(entities).into_iter();
    for item in &items {
        if item.gap == NPOS {
            out.extend(next_entity.next());
        } else {
            let mut gap = vec![gaps[item.gap].clone()];
            if item.reversed {
                gap[0].reverse();
            }
            variable_width(&gap, ExtrusionRole::GapFill, flow, &mut out);
        }
    }
    *entities = out;
}

/// `(b - a).cast<double>().norm()`
fn distance_f64(a: Point, b: Point) -> f64 {
    let (x, y) = ((b.x - a.x) as f64, (b.y - a.y) as f64);
    (x * x + y * y).sqrt()
}

/// MultiPoint.hpp `const Point* closest_point(const Point &point) const`: the first of the nearest points.
fn closest_point(points: &[Point], point: Point) -> Point {
    let mut closest = points[0];
    let mut dist_min = distance_f64(closest, point);
    for &pt in &points[1..] {
        let d = distance_f64(point, pt);
        if d < dist_min {
            dist_min = d;
            closest = pt;
        }
    }
    closest
}

/// `ExtrusionEntity::as_polylines()`
fn as_polylines(entity: &ExtrusionEntityType) -> Polylines {
    match entity {
        ExtrusionEntityType::Path(path) => path.as_polylines(),
        ExtrusionEntityType::Loop(l) => l.as_polylines(),
        ExtrusionEntityType::MultiPath(multi_path) => multi_path.as_polylines(),
        ExtrusionEntityType::Collection(collection) => collection.entities.iter().flat_map(as_polylines).collect(),
    }
}

/// FillBase.cpp:1389-1398 `Fill::connect_infill(Polylines &&infill_ordered, const ExPolygon &boundary_src, ..)`
pub fn connect_infill_expolygon(infill_ordered: Polylines, boundary_src: &ExPolygon, polylines_out: &mut Polylines, spacing: f64, params: &FillParams) {
    let polygons_src: Vec<&Polygon> = std::iter::once(&boundary_src.contour).chain(&boundary_src.holes).collect();
    connect_infill(infill_ordered, &polygons_src, &boundary_src.contour.bounding_box(), polylines_out, spacing, params);
}

/// FillBase.cpp:1400-1407 `Fill::connect_infill(Polylines &&infill_ordered, const Polygons &boundary_src, const BoundingBox &bbox, ..)`
pub fn connect_infill_polygons(infill_ordered: Polylines, boundary_src: &[Polygon], bbox: &BoundingBox, polylines_out: &mut Polylines, spacing: f64, params: &FillParams) {
    let polygons_src: Vec<&Polygon> = boundary_src.iter().collect();
    connect_infill(infill_ordered, &polygons_src, bbox, polylines_out, spacing, params);
}

/// FillBase.cpp:1731-2086 `void Fill::connect_infill(Polylines &&infill_ordered, const std::vector<const Polygon*> &boundary_src,
/// const BoundingBox &bbox, Polylines &polylines_out, const double spacing, const FillParams &params)`
pub fn connect_infill(mut infill_ordered: Polylines, boundary_src: &[&Polygon], bbox: &BoundingBox, polylines_out: &mut Polylines, spacing: f64, params: &FillParams) {
    if params.connect_polygons {
        pellet_connect_infill(infill_ordered, boundary_src, bbox, polylines_out, spacing, params);
        return;
    }

    let anchor_length = scale_(params.anchor_length as f64);
    let anchor_length_max = scale_(params.anchor_length_max as f64);

    let mut graph = create_boundary_infill_graph(&infill_ordered, boundary_src, bbox, spacing);

    let mut merged_with: Vec<usize> = (0..infill_ordered.len()).collect();

    let line_half_width = 0.5 * scale_(spacing);
    // Two ends whose anchors would meet are joined instead, with about as much wall.
    let join_length = if anchor_length > SCALED_EPSILON { anchor_length_max.max(2. * (anchor_length + line_half_width)) } else { anchor_length_max };
    let multiline_gap = scale_(spacing) * params.multiline as f64;

    // Line ends not yet joined to another line along the contour. (The end of a T-joint is its index in the graph.)
    let mut open_end = vec![true; graph.map_infill_end_point_to_boundary.len()];

    #[derive(Clone, Copy)]
    struct Arc {
        intersection: usize,
        arc_length: f64,
    }
    let mut arches: Vec<Arc> = Vec::new();
    if !params.dont_sort {
        arches.reserve(graph.map_infill_end_point_to_boundary.len());
        for (idx, cp) in graph.map_infill_end_point_to_boundary.iter().enumerate() {
            if cp.contour_idx != BOUNDARY_IDX_UNCONNECTED && cp.next_on_contour != idx && could_connect_next(&graph.map_infill_end_point_to_boundary, idx) {
                arches.push(Arc { intersection: idx, arc_length: length_to_next(&graph, idx) });
            }
        }
        libcxx_sort(&mut arches, |l: &Arc, r: &Arc| l.arc_length < r.arc_length);

        // Lines the arcs would join in this order.
        let count_joins = |order: &[Arc]| -> usize {
            let cps = &graph.map_infill_end_point_to_boundary;
            let mut consumed: Vec<bool> = cps.iter().map(|cp| cp.consumed).collect();
            let mut parent: Vec<usize> = (0..infill_ordered.len()).collect();
            let mut joins = 0;
            for arc in order {
                let (end1, end2) = (arc.intersection, cps[arc.intersection].next_on_contour);
                if consumed[end1] || consumed[end2] || (params.multiline > 1 && arc.arc_length < multiline_gap) {
                    continue;
                }
                let (polyline1, polyline2) = (find(&mut parent, end1 / 2), find(&mut parent, end2 / 2));
                if polyline1 == polyline2 {
                    continue;
                }
                if arc.arc_length < join_length {
                    parent[polyline2] = polyline1;
                    joins += 1;
                } else if anchor_length <= SCALED_EPSILON {
                    continue;
                }
                consumed[end1] = true;
                consumed[end2] = true;
            }
            // The last pass joins the open ends next to each other, also those of a multiline group.
            for end in 0..consumed.len() {
                let cp = &cps[end];
                if consumed[end] || cp.contour_idx == BOUNDARY_IDX_UNCONNECTED {
                    continue;
                }
                let open = |other: usize, trimmed: bool| other != end && !consumed[other] && !trimmed;
                let lprev =
                    if open(cp.prev_on_contour, cp.prev_trimmed || cps[cp.prev_on_contour].next_trimmed) { length_to_next_of(&graph, cp.prev_on_contour, end) } else { f64::MAX };
                let lnext = if open(cp.next_on_contour, cp.next_trimmed || cps[cp.next_on_contour].prev_trimmed) { length_to_next(&graph, end) } else { f64::MAX };
                consumed[end] = anchor_length > SCALED_EPSILON;
                for l in [lprev.min(lnext), lprev.max(lnext)] {
                    if l > join_length {
                        break;
                    }
                    let other = if l == lprev { cp.prev_on_contour } else { cp.next_on_contour };
                    let (polyline1, polyline2) = (find(&mut parent, end / 2), find(&mut parent, other / 2));
                    if polyline1 == polyline2 {
                        continue;
                    }
                    parent[polyline2] = polyline1;
                    consumed[end] = true;
                    consumed[other] = true;
                    joins += 1;
                    break;
                }
            }
            joins
        };
        // Equal arcs taken along the contour pair a wall in one phase; keep the order that joins the most lines.
        let mut best_joins = count_joins(&arches);
        let bucket = 0.5 * scale_(spacing);
        for backwards in [false, true] {
            let mut along_contour = arches.clone();
            libcxx_sort(&mut along_contour, |l: &Arc, r: &Arc| {
                // `std::llround`
                let (bucket_l, bucket_r) = ((l.arc_length / bucket).round() as i64, (r.arc_length / bucket).round() as i64);
                if bucket_l != bucket_r {
                    return bucket_l < bucket_r;
                }
                let cps = &graph.map_infill_end_point_to_boundary;
                let (l, r) = (&cps[l.intersection], &cps[r.intersection]);
                if l.contour_idx != r.contour_idx {
                    return l.contour_idx < r.contour_idx;
                }
                if backwards {
                    l.param > r.param
                } else {
                    l.param < r.param
                }
            });
            let joins = count_joins(&along_contour);
            if joins > best_joins {
                best_joins = joins;
                arches = along_contour;
            }
        }
    }

    //FIXME improve the Traveling Salesman problem with 2-opt and 3-opt local optimization.
    for arc in &arches {
        let cp1 = arc.intersection;
        let cp2 = graph.map_infill_end_point_to_boundary[cp1].next_on_contour;
        if graph.map_infill_end_point_to_boundary[cp1].consumed || graph.map_infill_end_point_to_boundary[cp2].consumed {
            continue;
        }
        let polyline_idx1 = get_and_update_merged_with(&mut merged_with, cp1 / 2);
        let polyline_idx2 = get_and_update_merged_with(&mut merged_with, cp2 / 2);

        // Orca: If multiline infill is requested, skip connections that are too short.
        if params.multiline > 1 && arc.arc_length < multiline_gap {
            continue;
        }

        if polyline_idx1 == polyline_idx2 {
            continue;
        }
        if arc.arc_length < join_length {
            // Not closing a loop, connecting the lines.
            join(&mut graph, &mut infill_ordered, polyline_idx1, polyline_idx2, cp1, cp2, false);
            open_end[cp1] = false;
            open_end[cp2] = false;
            // Mark the second polygon as merged with the first one.
            if polyline_idx2 < polyline_idx1 {
                infill_ordered[polyline_idx2] = std::mem::take(&mut infill_ordered[polyline_idx1]);
                merged_with[polyline_idx1] = merged_with[polyline_idx2];
            } else {
                infill_ordered[polyline_idx2].points.clear();
                merged_with[polyline_idx2] = merged_with[polyline_idx1];
            }
        } else if anchor_length > SCALED_EPSILON {
            // Move along the perimeter, but don't take the whole arc.
            let contour_idx = graph.map_infill_end_point_to_boundary[cp1].contour_idx;
            let BoundaryInfillGraph { boundary, boundary_params, map_infill_end_point_to_boundary: cps, .. } = &mut graph;
            let (contour, contour_params) = (&boundary[contour_idx], &boundary_params[contour_idx]);
            take_limited(cps, &mut infill_ordered[polyline_idx1], contour, contour_params, cp1, cp2, false, anchor_length, line_half_width);
            take_limited(cps, &mut infill_ordered[polyline_idx2], contour, contour_params, cp2, cp1, true, anchor_length, line_half_width);
        }
    }

    // Connect the remaining open infill lines to the perimeter lines if possible.
    for contour_point in 0..graph.map_infill_end_point_to_boundary.len() {
        let cp = &graph.map_infill_end_point_to_boundary[contour_point];
        if cp.consumed || cp.contour_idx == BOUNDARY_IDX_UNCONNECTED {
            continue;
        }
        let contour_idx = cp.contour_idx;

        let lprev = if could_connect_prev(&graph.map_infill_end_point_to_boundary, contour_point) {
            length_to_next_of(&graph, cp.prev_on_contour, contour_point)
        } else {
            f64::MAX
        };
        let lnext = if could_connect_next(&graph.map_infill_end_point_to_boundary, contour_point) { length_to_next(&graph, contour_point) } else { f64::MAX };
        let polyline_idx = get_and_update_merged_with(&mut merged_with, contour_point / 2);
        let mut connected = false;
        for l in [lprev.min(lnext), lprev.max(lnext)] {
            if l == f64::MAX || l > join_length {
                break;
            }
            // Take the complete contour.
            let reversed = l == lprev;
            let cp = &graph.map_infill_end_point_to_boundary[contour_point];
            let cp2 = if reversed { cp.prev_on_contour } else { cp.next_on_contour };
            // Identify which end of the polyline touches the boundary.
            let polyline_idx2 = get_and_update_merged_with(&mut merged_with, cp2 / 2);
            if polyline_idx == polyline_idx2 {
                // Try the other side.
                continue;
            }
            // Not closing a loop.
            join(&mut graph, &mut infill_ordered, polyline_idx, polyline_idx2, contour_point, cp2, reversed);
            open_end[contour_point] = false;
            open_end[cp2] = false;
            if polyline_idx < polyline_idx2 {
                // Mark the second polyline as merged with the first one.
                merged_with[polyline_idx2] = polyline_idx;
                infill_ordered[polyline_idx2].points.clear();
            } else {
                // Mark the first polyline as merged with the second one.
                merged_with[polyline_idx] = polyline_idx2;
                infill_ordered[polyline_idx2] = std::mem::take(&mut infill_ordered[polyline_idx]);
            }
            connected = true;
            break;
        }
        if !connected && anchor_length > SCALED_EPSILON {
            // Hook toward the nearest open end of another polyline, where the next path likely starts.
            let cp = &graph.map_infill_end_point_to_boundary[contour_point];
            let (free_prev, free_next) = (cp.contour_not_taken_length_prev, cp.contour_not_taken_length_next);
            let to_prev = distance_to_open_end(&graph, &open_end, &mut merged_with, contour_point, polyline_idx, true);
            let to_next = distance_to_open_end(&graph, &open_end, &mut merged_with, contour_point, polyline_idx, false);
            let mut backwards = free_prev > free_next;
            if to_prev < to_next && free_prev > SCALED_EPSILON {
                backwards = true;
            } else if to_next < to_prev && free_next > SCALED_EPSILON {
                backwards = false;
            }
            // Orca: with multiline, a hook toward a copy stops short of it; the copy takes half a width over the sine of its wall angle.
            let mut length = anchor_length;
            let other = if backwards { cp.prev_on_contour } else { cp.next_on_contour };
            if params.multiline > 1 && other != contour_point {
                let contour = &graph.boundary[contour_idx];
                let polyline = &infill_ordered[polyline_idx].points;
                let end = contour[cp.point_idx];
                let mut dir = (0f64, 0f64);
                let squared_norm = |v: (f64, f64)| v.0 * v.0 + v.1 * v.1;
                let reach = 2. * scale_(spacing) * params.multiline as f64;
                let mut i = 1;
                while i < polyline.len() && squared_norm(dir) < reach * reach {
                    let pt = polyline[if polyline[0] == end { i } else { polyline.len() - 1 - i }];
                    dir = ((end.x - pt.x) as f64, (end.y - pt.y) as f64);
                    i += 1;
                }
                let other_point = contour[graph.map_infill_end_point_to_boundary[other].point_idx];
                let to_copy = ((other_point.x - end.x) as f64, (other_point.y - end.y) as f64);
                let across = if squared_norm(dir) > 0. {
                    // `std::abs(cross2(dir.normalized(), to_copy))`
                    let norm = squared_norm(dir).sqrt();
                    let dir = (dir.0 / norm, dir.1 / norm);
                    dir.0.mul_add(to_copy.1, -(dir.1 * to_copy.0)).abs()
                } else {
                    0.
                };
                if across > SCALED_EPSILON && across < multiline_gap {
                    let gap = if backwards { length_to_next_of(&graph, other, contour_point) } else { length_to_next_of(&graph, contour_point, other) };
                    length = length.min((-line_half_width).mul_add(1. + squared_norm(to_copy).sqrt() / across, gap));
                }
            }
            if (if backwards { free_prev } else { free_next }) > SCALED_EPSILON {
                let BoundaryInfillGraph { boundary, boundary_params, map_infill_end_point_to_boundary: cps, .. } = &mut graph;
                take_limited(
                    cps,
                    &mut infill_ordered[polyline_idx],
                    &boundary[contour_idx],
                    &boundary_params[contour_idx],
                    contour_point,
                    other,
                    backwards,
                    length.max(0.),
                    line_half_width,
                );
            }
        }
    }

    polylines_out.extend(infill_ordered.into_iter().filter(|pl| !pl.points.is_empty()));
}

/// `path_length_along_contour_ccw(cp1, cp2, graph.boundary_params[..].back())`
fn length_to_next_of(graph: &BoundaryInfillGraph, cp1: usize, cp2: usize) -> f64 {
    let cps = &graph.map_infill_end_point_to_boundary;
    let contour_length = *graph.boundary_params[cps[cp1].contour_idx].last().expect("a contour has its length");
    path_length_along_contour_ccw(cps, cp1, cp2, contour_length)
}

/// The same from a T-joint to the next one.
fn length_to_next(graph: &BoundaryInfillGraph, cp: usize) -> f64 {
    length_to_next_of(graph, cp, graph.map_infill_end_point_to_boundary[cp].next_on_contour)
}

/// FillBase.cpp:1861-1865 and 3082-3086, the lambda `find`: the root of a set, with path halving.
fn find(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

/// Turns both polylines so that they meet at the T-joints and takes the contour between them and the second polyline into the
/// first.
fn join(graph: &mut BoundaryInfillGraph, infill_ordered: &mut Polylines, polyline_idx1: usize, polyline_idx2: usize, cp1: usize, cp2: usize, clockwise: bool) {
    let BoundaryInfillGraph { boundary, map_infill_end_point_to_boundary: cps, .. } = graph;
    let contour = &boundary[cps[cp1].contour_idx];
    if infill_ordered[polyline_idx1].points.first() == Some(&contour[cps[cp1].point_idx]) {
        infill_ordered[polyline_idx1].reverse();
    }
    if infill_ordered[polyline_idx2].points.last() == Some(&contour[cps[cp2].point_idx]) {
        infill_ordered[polyline_idx2].reverse();
    }
    let polyline2 = std::mem::take(&mut infill_ordered[polyline_idx2]);
    take(&mut infill_ordered[polyline_idx1], &polyline2, contour, (&mut cps[..], cp1, cp2), clockwise);
}

/// FillBase.cpp:1980-1994, the lambda `distance_to_open_end`: distance along the contour to the nearest open end of another
/// polyline, within 64 ends.
fn distance_to_open_end(graph: &BoundaryInfillGraph, open_end: &[bool], merged_with: &mut [usize], from: usize, polyline_idx: usize, backwards: bool) -> f64 {
    let cps = &graph.map_infill_end_point_to_boundary;
    let length = *graph.boundary_params[cps[from].contour_idx].last().expect("a contour has its length");
    let mut distance = 0.;
    let mut cp = from;
    for _step in 0..64 {
        let other = if backwards { cps[cp].prev_on_contour } else { cps[cp].next_on_contour };
        if other == usize::MAX || other == from {
            break;
        }
        distance += if backwards {
            closed_contour_distance_cw(cps[cp].param, cps[other].param, length)
        } else {
            closed_contour_distance_ccw(cps[cp].param, cps[other].param, length)
        };
        if open_end[other] && get_and_update_merged_with(merged_with, other / 2) != polyline_idx {
            return distance;
        }
        cp = other;
    }
    f64::MAX
}

/// FillBase.cpp:2982-3034 `void multiline_fill(Polylines& polylines, const FillParams& params, float spacing)`. Fill Multiline
pub fn multiline_fill(polylines: &mut Polylines, params: &FillParams, spacing: f32) {
    if params.multiline <= 1 {
        return;
    }

    let n_lines = params.multiline;
    let mut all_polylines = Polylines::with_capacity(n_lines as usize * polylines.len());

    // Remove invalid polylines
    polylines.retain(|p| p.points.len() >= 2);

    if polylines.is_empty() {
        return;
    }

    let rings = n_lines / 2;

    // Compute offsets (in units of spacing)
    let mut offsets: Vec<f64> = Vec::with_capacity(n_lines as usize);

    if n_lines % 2 != 0 {
        // Odd: center line at offset = 0
        offsets.push(0.);

        for i in 1..=rings {
            offsets.push((i as f32 * spacing) as f64);
        }
    } else {
        // Even: no center, start at 0.5 * spacing
        let start = 0.5 * spacing as f64;
        for i in 0..rings {
            offsets.push(start + (i as f32 * spacing) as f64);
        }
    }

    for t in offsets {
        if t == 0. {
            // Center line (only applies when n_lines is odd)
            all_polylines.extend(polylines.iter().cloned());
            continue;
        }

        let delta = scale_(t) as f32;
        // Mitered corners keep the lines parallel; the round end caps take 1/500 of the offset, Clipper2's default.
        for ring in OrcaClipperUtils.offset_lines(&MultiPointsProvider::new(polylines.as_slice()).to_paths64(), delta, JoinType::jtMiter, DEFAULT_MITER_LIMIT, EndType::etOpenRound, 0.002 * delta as f64) {
            if ring.points.len() >= 3 {
                all_polylines.push(ring.split_at_first_point());
            }
        }
    }
    *polylines = all_polylines;
}

/// FillBase.cpp:3036-3153 `void join_close_ends(Polylines &polylines, double max_gap, bool can_reverse)`. Joins polylines whose
/// ends are at most max_gap apart, shortest gaps first and without closing a loop, so each such group prints as one path.
/// Without can_reverse only the end of one polyline joins the start of another.
pub fn join_close_ends(polylines: &mut Polylines, max_gap: f64, can_reverse: bool) {
    let n = polylines.len();
    if n < 2 || max_gap <= 0. {
        return;
    }
    const NPOS: usize = usize::MAX;
    // End 2 * i is the first point of polyline i, 2 * i + 1 its last.
    let end_point = |e: usize| -> Point {
        let points = &polylines[e >> 1].points;
        if e & 1 != 0 {
            points[points.len() - 1]
        } else {
            points[0]
        }
    };
    // Ends in cells of max_gap, so the ends within max_gap of one are in its cell or the eight around it.
    let cell_of = |p: Point| ((p.x as f64 / max_gap).floor() as i64, (p.y as f64 / max_gap).floor() as i64);
    let key = |x: i64, y: i64| ((x as u64) << 32) ^ (y as u32 as u64);
    let mut grid: HashMap<u64, Vec<usize>> = HashMap::new();
    for e in 0..2 * n {
        if polylines[e >> 1].points.len() >= 2 {
            let c = cell_of(end_point(e));
            grid.entry(key(c.0, c.1)).or_default().push(e);
        }
    }

    // The end of a polyline that comes last along its overall direction, taken along the dominant axis.
    let mut backwards = vec![false; n];
    for (pl, backwards) in polylines.iter().zip(&mut backwards) {
        if pl.points.len() >= 2 {
            let (front, back) = (pl.points[0], pl.points[pl.points.len() - 1]);
            let dir = ((back.x - front.x) as f64, (back.y - front.y) as f64);
            *backwards = if dir.0.abs() >= dir.1.abs() { dir.0 < 0. } else { dir.1 < 0. };
        }
    }
    let trailing = |e: usize| (e & 1 != 0) != backwards[e >> 1];
    // Ends that meet first, then shortest gaps between leading ends, then the others: the copies of neighboring multiline
    // groups are all joined at the same side, which leaves their open ends next to each other rather than on alternating walls.
    let mut gaps: Vec<(bool, bool, f64, usize, usize)> = Vec::new();
    for ends in grid.values() {
        let c = cell_of(end_point(ends[0]));
        for dx in -1..=1 {
            for dy in -1..=1 {
                let Some(others) = grid.get(&key(c.0 + dx, c.1 + dy)) else { continue };
                for &a in ends {
                    for &b in others {
                        if a < b && (a >> 1) != (b >> 1) && (can_reverse || (a & 1) != (b & 1)) {
                            let d = distance_f64(end_point(b), end_point(a));
                            if d <= max_gap {
                                gaps.push((d > SCALED_EPSILON, d > SCALED_EPSILON && (trailing(a) || trailing(b)), d, a, b));
                            }
                        }
                    }
                }
            }
        }
    }
    if gaps.is_empty() {
        return;
    }
    gaps.sort_unstable_by(|l, r| (l.0, l.1).cmp(&(r.0, r.1)).then(l.2.total_cmp(&r.2)).then((l.3, l.4).cmp(&(r.3, r.4))));

    let mut partner = vec![NPOS; 2 * n];
    let mut parent: Vec<usize> = (0..n).collect();
    // A join may not cross a line or another join; touching them at its own ends is fine, as where a line ends on another.
    // Only the segments through a cell next to a candidate join can cross one.
    let mut near_gaps: HashSet<u64> = HashSet::new();
    for &(_, _, _, a, b) in &gaps {
        for e in [a, b] {
            let c = cell_of(end_point(e));
            for dx in -1..=1 {
                for dy in -1..=1 {
                    near_gaps.insert(key(c.0 + dx, c.1 + dy));
                }
            }
        }
    }
    let mut near_lines: Vec<Line> = Vec::new();
    for pl in polylines.iter() {
        for pts in pl.points.windows(2) {
            let (c0, c1) = (cell_of(pts[0]), cell_of(pts[1]));
            let lo = (c0.0.min(c1.0), c0.1.min(c1.1));
            let hi = (c0.0.max(c1.0), c0.1.max(c1.1));
            let near = (hi.0 - lo.0).max(hi.1 - lo.1) > 3 || (lo.0..=hi.0).any(|x| (lo.1..=hi.1).any(|y| near_gaps.contains(&key(x, y))));
            if near {
                near_lines.push(Line::new(pts[0], pts[1]));
            }
        }
    }
    let lines = LinesDistancer::new(near_lines);
    let crosses = |partner: &[usize], a: usize, b: usize| -> bool {
        let (p, q) = (end_point(a), end_point(b));
        let (p, q) = ((p.x as f64, p.y as f64), (q.x as f64, q.y as f64));
        let d = (q.0 - p.0, q.1 - p.1);
        let length = (d.0 * d.0 + d.1 * d.1).sqrt();
        if length <= 2. * SCALED_EPSILON {
            return false;
        }
        let dir = (d.0 / length, d.1 / length);
        let inner = Line::new(
            Point::new((p.0 + SCALED_EPSILON * dir.0) as Coord, (p.1 + SCALED_EPSILON * dir.1) as Coord),
            Point::new((q.0 - SCALED_EPSILON * dir.0) as Coord, (q.1 - SCALED_EPSILON * dir.1) as Coord),
        );
        if !lines.get_lines().is_empty() && !lines.intersections_with_line::<false>(&inner).is_empty() {
            return true;
        }
        let c = cell_of(end_point(a));
        for dx in -3..=3 {
            for dy in -3..=3 {
                for &e in grid.get(&key(c.0 + dx, c.1 + dy)).into_iter().flatten() {
                    if partner[e] != NPOS && segments_intersect(inner.a, inner.b, end_point(e), end_point(partner[e])) {
                        return true;
                    }
                }
            }
        }
        false
    };
    for &(_, _, _, a, b) in &gaps {
        if partner[a] == NPOS && partner[b] == NPOS && find(&mut parent, a >> 1) != find(&mut parent, b >> 1) && !crosses(&partner, a, b) {
            partner[a] = b;
            partner[b] = a;
            let (root_a, root_b) = (find(&mut parent, a >> 1), find(&mut parent, b >> 1));
            parent[root_a] = root_b;
        }
    }

    // Walk each group from a polyline with a free end, entering the next polyline at the end joined to the last one.
    let mut out = Polylines::new();
    let mut done = vec![false; n];
    let mut walk = |first_end: usize, done: &mut [bool]| {
        let mut joined: Points = Points::new();
        let mut e = first_end;
        while e != NPOS {
            let pl = &mut polylines[e >> 1];
            done[e >> 1] = true;
            if e & 1 != 0 {
                pl.reverse();
            }
            let skip = (!joined.is_empty() && joined.last() == pl.points.first()) as usize;
            joined.extend_from_slice(&pl.points[skip..]);
            e = partner[e ^ 1];
        }
        out.push(Polyline::from_points(joined));
    };
    for i in 0..n {
        if !done[i] && partner[2 * i] == NPOS {
            walk(2 * i, &mut done);
        }
    }
    for i in 0..n {
        if !done[i] && partner[2 * i + 1] == NPOS {
            walk(2 * i + 1, &mut done);
        }
    }
    *polylines = out;
}

/// FillBase.cpp:3155-3159 `void join_cut_outlines(Polylines &polylines, const FillParams &params)`. Clipping also cuts a closed
/// outline of multiline_fill() at its first point, anywhere along a line. Joins those pieces back.
pub fn join_cut_outlines(polylines: &mut Polylines, params: &FillParams) {
    if params.multiline > 1 {
        join_close_ends(polylines, SCALED_EPSILON, true);
    }
}

/// What most patterns do with their clipped lines (FillGyroid.cpp): Remove very small bits, but be careful to not remove
/// infill lines connecting thin walls! The infill perimeter lines should be separated by around a single infill line width.
pub(crate) fn remove_short(this: &Fill, polylines: &mut Polylines) {
    let minlength = scale_(0.8 * this.base.spacing);
    polylines.retain(|pl| !(pl.length() < minlength));
}
