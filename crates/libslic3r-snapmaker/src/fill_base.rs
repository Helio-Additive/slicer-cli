//! Fill/FillBase.hpp and Fill/FillBase.cpp: the parameters of an infill and `class Fill`. What every pattern shares with
//! Bambu Studio's (`connect_infill`, `connect_base_support`, `multiline_fill`) is the shared crate's.

use crate::clipper_utils::*;
use crate::config_access::ConfigAccess;
use crate::infill_pattern::InfillPattern;
use crate::libslic3r::{scale_, INSET_OVERLAP_TOLERANCE, SCALING_FACTOR};
use crate::perimeter_generator::medial_axis;
use crate::variable_width::variable_width;
use libslic3r::clipper::libcxx_sort;
use libslic3r::clipper_utils::cpp::{OffsetPolyline, DEFAULT_END_TYPE, DEFAULT_LINE_JOIN_TYPE, DEFAULT_LINE_MITER_LIMIT};
use libslic3r::extrusion_entity::{extrusion_entities_append_paths, is_bridge, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionPath, ExtrusionRole};
use libslic3r::fill::fill_adaptive::Octree;
use libslic3r::fill::fill_base::Fill as SharedFill;
use libslic3r::fill::lightning::generator::Generator;
use libslic3r::flow::{Flow, FlowResult};
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Point, Points, Polygons, Polyline, Polylines, ThickPolylines};
use libslic3r::libslic3r::{EPSILON, RESOLUTION};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::shortest_path::{chain_points, chain_polylines};
use libslic3r::surface::{Surface, SurfaceType};
use libslic3r::Result;
use std::f64::consts::PI;

/// PrintConfig.hpp:209-211 `enum GapFillTarget`
const GFT_EVERYWHERE: i32 = 0;
const GFT_NOWHERE: i32 = 2;

/// FillBase.hpp:34-37 `class InfillFailedException`. Infill shall never fail, therefore the error is classified as
/// RuntimeError, not SlicingError. Who lays the infill catches it and goes on without the lines of the surface.
#[derive(Clone, Copy, Debug)]
pub struct InfillFailedException;

pub type InfillResult<T> = std::result::Result<T, InfillFailedException>;

/// FillBase.hpp:39-46 `struct LockRegionParam`. The maps are lists in the order of their keys: the density, and
/// `Flow::operator<`, which compares `mm3_per_mm()`.
#[derive(Clone, Debug, Default)]
pub struct LockRegionParam {
    pub skin_density_params: Vec<(f32, ExPolygons)>,
    pub skeleton_density_params: Vec<(f32, ExPolygons)>,
    pub skin_flow_params: Vec<(Flow, ExPolygons)>,
    pub skeleton_flow_params: Vec<(Flow, ExPolygons)>,
}

/// FillBase.hpp:48-110 `struct FillParams`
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
    /// Snapmaker: anchor bridge end lines at the surface's inner-contour edges
    /// (set only for external bridges >= 100% in Layer::make_fills).
    pub bridge_edge_anchor: bool,
    /// Monotonic infill - strictly left to right for better surface quality of top infills.
    pub monotonic: bool,
    /// For Concentric infill, to switch between Classic and Arachne.
    pub use_arachne: bool,
    /// Layer height for Concentric infill with Arachne.
    pub layer_height: f64,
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
    /// move infill to get cross zag pattern
    pub horiz_move: f32,
    pub symmetric_infill_y_axis: bool,
    pub symmetric_y_axis: i64,
    pub locked_zag: bool,
    pub infill_lock_depth: f32,
    pub skin_infill_depth: f32,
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
            bridge_edge_anchor: false,
            monotonic: false,
            use_arachne: false,
            layer_height: 0.,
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
            horiz_move: 0.,
            symmetric_infill_y_axis: false,
            symmetric_y_axis: 0,
            locked_zag: false,
            infill_lock_depth: 0.,
            skin_infill_depth: 0.,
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

/// FillBase.hpp:113-241 `class Fill` and the classes made from it: `pattern` says which one this is.
pub struct Fill<'a> {
    pub pattern: InfillPattern,
    /// `layer_id`, `z`, `spacing`, `overlap`, `angle`, `link_max_length`, `loop_clipping`, `bounding_box`
    pub base: SharedFill,
    /// Orca: is_using_template_angle
    pub is_using_template_angle: bool,
    /// True when the layer above (same print region) has top surfaces, i.e. solid
    /// infill of this layer sits directly below a top surface.
    pub solid_under_top: bool,
    /// Octree builds on mesh for usage in the adaptive cubic infill
    pub adapt_fill_octree: Option<&'a Octree>,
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
}

impl<'a> Fill<'a> {
    /// FillBase.cpp:41-79 `Fill::new_from_type(const InfillPattern type)`
    pub fn new_from_type(pattern: InfillPattern) -> Self {
        Self {
            pattern,
            base: SharedFill::new(),
            is_using_template_angle: false,
            solid_under_top: false,
            adapt_fill_octree: None,
            generator: None,
            print_config: None,
            print_object_config: None,
            no_overlap_expolygons: ExPolygons::new(),
            lock_param: LockRegionParam::default(),
        }
    }

    /// FillBase.hpp:165 and 160 `use_bridge_flow()`: no pattern returns true.
    pub fn use_bridge_flow(_pattern: InfillPattern) -> bool {
        false
    }

    /// FillBase.hpp:168 and its overrides. Do not sort the fill lines to optimize the print head path?
    pub fn no_sort(&self) -> bool {
        use InfillPattern::*;
        matches!(self.pattern, Monotonic | MonotonicLine | Concentric | ConcentricInternal)
    }

    /// FillBase.hpp:173 and its overrides. Return true if infill has a consistent pattern between layers.
    pub fn has_consistent_pattern(&self) -> bool {
        use InfillPattern::*;
        matches!(self.pattern, ZigZag | CrossZag | LockedZag)
    }

    /// FillBase.hpp:213 and its overrides
    fn _layer_angle(&self, idx: usize) -> f32 {
        use InfillPattern::*;
        match self.pattern {
            AlignedRectilinear | Grid | LateralLattice | Triangles | Stars | Cubic | QuarterCubic | LateralHoneycomb | SupportBase
            | ArchimedeanChords | HilbertCurve | OctagramSpiral => 0.,
            Honeycomb => (PI / 3.) as f32 * (idx % 3) as f32,
            _ => {
                if !self.is_using_template_angle && idx & 1 != 0 {
                    (PI / 2.) as f32
                } else {
                    0.
                }
            }
        }
    }

    /// FillBase.cpp:557-602 `Fill::_infill_direction(const Surface *surface) const`. Returns orientation of the infill and
    /// the reference point of the infill pattern.
    pub fn _infill_direction(&self, surface: &Surface) -> (f32, Point) {
        //Orca: if template angle is not empty, don't apply layer angle
        self.base._infill_direction_with(surface, |idx| if self.is_using_template_angle { 0. } else { self._layer_angle(idx) })
    }

    /// FillBase.cpp `Fill::extended_object_bounding_box() const`, `FillRectilinear::extended_object_bounding_box() const`
    /// (FillRectilinear.cpp:2740-2748)
    pub fn extended_object_bounding_box(&self) -> BoundingBox {
        self.base.extended_object_bounding_box()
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
                // FillBase.cpp:106-120 Perform offset.
                let expp = offset_ex(&surface.expolygon, self.overlap_less_spacing(0.5));
                // Create the infills for each of the regions.
                let mut polylines_out = Polylines::new();
                for expoly in expp {
                    let direction = self._infill_direction(surface);
                    self._fill_surface_single(params, surface.thickness_layers, direction, expoly, &mut polylines_out)?;
                }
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
            AdaptiveCubic | SupportCubic => crate::fill_adaptive::fill_surface_single(self, params, expolygon, polylines_out),
            Lightning => crate::fill_lightning::fill_surface_single(self, params, expolygon, polylines_out),
            Rectilinear | AlignedRectilinear | ZigZag | CrossZag | LockedZag | Monotonic | MonotonicLine | Grid | LateralLattice | Triangles
            | Stars | Cubic | QuarterCubic | LateralHoneycomb | SupportBase => unreachable!("FillRectilinear has its own fill_surface"),
        }
        Ok(())
    }

    /// FillBase.cpp:122-131 `Fill::fill_surface_arachne`
    pub fn fill_surface_arachne(&mut self, surface: &Surface, params: &FillParams) -> Result<ThickPolylines> {
        // Perform offset.
        let expp = offset_ex(&surface.expolygon, self.overlap_less_spacing(0.5));
        // Create the infills for each of the regions.
        let mut thick_polylines_out = ThickPolylines::new();
        for expoly in expp {
            // (Only FillConcentric has a `_fill_surface_single` for thick lines.)
            if self.pattern == InfillPattern::Concentric {
                crate::fill_concentric::fill_surface_single_arachne(self, params, expoly, &mut thick_polylines_out)?;
            }
        }
        Ok(thick_polylines_out)
    }

    /// FillBase.cpp:412-475 `Fill::fill_surface_extrusion`. BBS: this method is used to fill the ExtrusionEntityCollection.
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

        // FillBase.cpp:425-429
        if crate::pin_e8f1aa0!("FILL") && !polylines.is_empty() {
            let reorder = if surface.surface_type == SurfaceType::Top {
                params.config.is_some_and(|config| InfillPattern::from_int(config.int("top_surface_pattern")) != InfillPattern::Lightning)
            } else {
                surface.surface_type == SurfaceType::InternalSolid && self.solid_under_top && params.pattern != InfillPattern::Lightning
            };
            if reorder {
                reorder_top_infill_polylines(&mut polylines, self.base.angle, params.flow.width() as f32 / 0.45f32);
            }
        }

        if !polylines.is_empty() || !thick_polylines.is_empty() {
            // calculate actual flow from spacing (which might have been adjusted by the infill
            // pattern generator)
            let (flow_mm3_per_mm, flow_width) = self.actual_flow(&params.flow, params)?;
            // Save into layer.
            let mut eec = ExtrusionEntityCollection::new();
            // Only concentric fills are not sorted.
            eec.no_sort = self.no_sort();
            // ORCA: special flag for flow rate calibration
            let is_flow_calib = params.extrusion_role == ExtrusionRole::TopSolidInfill && self.calib_flowrate_topinfill_special_order();
            if is_flow_calib {
                eec.no_sort = true;
            }
            if params.use_arachne {
                let new_flow = params.flow.with_spacing(self.base.spacing)?;
                variable_width(&thick_polylines, params.extrusion_role, &new_flow, &mut eec.entities);
            } else {
                extrusion_entities_append_paths(&mut eec.entities, polylines, params.extrusion_role, flow_mm3_per_mm, flow_width as f32, params.flow.height() as f32);
            }
            if !params.can_reverse || is_flow_calib {
                eec.entities.iter_mut().for_each(set_reverse);
            }

            // Orca: run gap fill
            self._create_gap_fill(surface, params, &mut eec)?;
            out.push(ExtrusionEntityType::Collection(Box::new(eec)));
        }
        Ok(())
    }

    /// FillBase.cpp:432-447, FillRectilinear.cpp:3623-3636: `flow_mm3_per_mm` and `flow_width`.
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

    /// FillBase.cpp:477-532 `Fill::_create_gap_fill`. Orca: Dedicated function to calculate gap fill lines for the provided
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

                variable_width(&polylines, ExtrusionRole::GapFill, &params.flow, &mut out.entities);
            }
        }
        Ok(())
    }

    /// FillBase.cpp:2097-2107 `Fill::chain_or_connect_infill`
    pub(crate) fn chain_or_connect_infill(infill_ordered: Polylines, boundary: &ExPolygon, polylines_out: &mut Polylines, spacing: f64, params: &FillParams) {
        if !infill_ordered.is_empty() {
            if params.dont_connect() {
                if infill_ordered.len() > 1 {
                    polylines_out.extend(chain_polylines(infill_ordered, None));
                } else {
                    polylines_out.extend(infill_ordered);
                }
            } else {
                SharedFill::connect_infill_expolygon(infill_ordered, boundary, polylines_out, spacing, &params.shared());
            }
        }
    }
}

/// What most patterns do with their clipped lines (FillGyroid.cpp:187-194): Remove very small bits, but be careful to not remove
/// infill lines connecting thin walls! The infill perimeter lines should be separated by around a single infill line width.
pub(crate) fn remove_short(this: &Fill, polylines: &mut Polylines) {
    let minlength = scale_(0.8 * this.base.spacing);
    polylines.retain(|pl| !(pl.length() < minlength));
}

/// FillBase.cpp:135-140: scaled units: dy to treat the first line as vertical
const K_VERTICAL_TOL: f64 = 10.;
/// x scale_width: dy below which a segment joins a scan row
const K_ROW_JOIN_TOL: f32 = 10.;
/// x scale_width: dy within which points belong to one row
const K_ADJACENT_ROW_TOL: f32 = 20.;
/// scaled units: x span excess that splits a scan row
const K_ROW_SPLIT_GAP: i64 = 1800000;
/// scaled units: end asymmetry that splits a scan row
const K_ROW_ASYMMETRY_GAP: i64 = 2000000;
/// scaled units: min x distance to extend the anchor range
const K_ROW_ENDPOINT_GAP: i64 = 2800 * 1000;
/// FillBase.cpp:32 `LINE_WIDTH`
const LINE_WIDTH: f32 = 520.;

/// `Eigen::Rotation2D rotation(angle); rotation * point`: the product of the columns, the second one fused.
#[derive(Clone, Copy)]
struct Rotation2D {
    sin: f64,
    cos: f64,
}

impl Rotation2D {
    fn new(angle: f64) -> Self {
        Self { sin: angle.sin(), cos: angle.cos() }
    }

    fn rotate(self, p: Point) -> (f64, f64) {
        let (x, y) = (p.x as f64, p.y as f64);
        (y.mul_add(-self.sin, x * self.cos), y.mul_add(self.cos, x * self.sin))
    }

    /// `Point(rotated[0], rotated[1])`, which rounds
    fn rotated(self, p: Point) -> Point {
        let (x, y) = self.rotate(p);
        Point::new(x.round() as i64, y.round() as i64)
    }
}

/// FillBase.cpp:142-155. Keep the fill angle if the first polyline already runs close to vertical in
/// the rotated frame, otherwise rotate the scan frame by a quarter turn.
fn top_reorder_scan_angle(polylines: &[Polyline], fill_angle: f32) -> f64 {
    let fill_angle = fill_angle as f64;
    let Some([point1, point2, ..]) = polylines.first().map(|polyline| polyline.points.as_slice()) else {
        return fill_angle;
    };
    let rotation = Rotation2D::new(-fill_angle);
    let (_, y1) = rotation.rotate(*point1);
    let (_, y2) = rotation.rotate(*point2);
    if (y1 - y2).abs() < K_VERTICAL_TOL {
        fill_angle
    } else if fill_angle < PI / 2. {
        fill_angle + PI / 2.
    } else {
        fill_angle - PI / 2.
    }
}

/// The distance between the ends of a segment, along x
fn x_span(a: Point, b: Point) -> i64 {
    (a.x - b.x).abs()
}

/// The first and the last of four, sorted
fn x_range(xs: [i64; 4]) -> (i64, i64) {
    xs.iter().fold((i64::MAX, i64::MIN), |(front, back), &x| (front.min(x), back.max(x)))
}

/// FillBase.cpp:173-221. Split the rotated polylines into near-horizontal scan rows. Segments whose
/// vertical run is small are joined into the current row; a large x gap between
/// consecutive segments starts a new row.
fn top_reorder_split_rows(scan_lines: &[Polyline], scale_width: f32) -> Polylines {
    let mut rows = Polylines::new();
    for line in scan_lines {
        let mut cur = Polyline::new();
        let points = &line.points;
        if points.len() >= 2 {
            cur.points.extend_from_slice(&points[..2]);
            let mut j = 2;
            while j < points.len() {
                if j == points.len() - 1 {
                    cur.points.push(points[j]);
                    break;
                }

                let dist_y = (points[j].y - points[j + 1].y).abs();
                cur.points.push(points[j]);
                if (dist_y as f32) < K_ROW_JOIN_TOL * scale_width {
                    cur.points.push(points[j + 1]);
                    let [.., before_last, last] = cur.points[..] else { unreachable!("two points were added") };
                    let d1 = x_span(points[j], points[j + 1]);
                    let d2 = x_span(last, before_last);
                    let (front, back) = x_range([points[j].x, points[j + 1].x, last.x, before_last.x]);
                    let d = (back - front).abs();
                    if d >= d1 + d2 + K_ROW_SPLIT_GAP || (d1 - d2).abs() > K_ROW_ASYMMETRY_GAP {
                        cur = Polyline::new(); // gap too wide: start a new row
                    }
                    j += 1;
                }
                j += 1;
            }
        }
        rows.push(cur);
    }
    // A row needs at least one segment; drop point-only leftovers so the
    // chaining and merging stages below can index points[size() - 2] / points[1] safely.
    rows.retain(|p| p.points.len() >= 2);
    rows
}

/// FillBase.cpp:223-330. Greedy chaining: starting from row 0 (rows must be sorted by y), repeatedly
/// append the widest unvisited row whose entry point is vertically adjacent to
/// the current row's exit point and x-overlapping; when stuck, start a new chain.
fn top_reorder_chain_rows(rows: &[Polyline], scale_width: f32) -> Vec<Vec<usize>> {
    let row_tol = (LINE_WIDTH * scale_width) as f64 * 1000.;
    let same_row = |a: Point, b: Point| ((a.y - b.y).abs() as f32) < K_ADJACENT_ROW_TOL * scale_width;
    // Defensive: rows with fewer than two points cannot be chained; mark them as
    // consumed so they are never selected as candidates or chain anchors.
    let mut marked: Vec<bool> = rows.iter().map(|row| row.points.len() < 2).collect();
    let mut chains: Vec<Vec<usize>> = Vec::new();
    let Some(mut index_ptr) = marked.iter().position(|marked| !marked) else {
        return chains;
    };
    marked[index_ptr] = true;
    chains.push(vec![index_ptr]);
    loop {
        // Collect unvisited rows whose first flat segment is vertically adjacent to the current row's tail.
        let points = &rows[index_ptr].points;
        let p_size = points.len();
        let tail = points[p_size - 1];
        let candidates: Vec<(usize, usize)> = (0..rows.len())
            .filter(|&i| !marked[i])
            .filter_map(|i| {
                let row = &rows[i].points;
                let pi = row.windows(2).position(|segment| same_row(segment[0], segment[1])).unwrap_or(0);
                (((row[pi].y - tail.y).abs() as f64) < row_tol).then_some((i, pi))
            })
            .collect();

        // Anchor x range of the current row's tail, possibly extended by the
        // previous segment when its endpoints are far apart.
        let mut left = tail.x;
        let mut right = points[p_size - 2].x;
        if p_size >= 4 && same_row(points[p_size - 3], points[p_size - 4]) {
            let sorted = |a: i64, b: i64| (a.min(b), a.max(b));
            let x1 = sorted(points[p_size - 1].x, points[p_size - 2].x);
            let x2 = sorted(points[p_size - 3].x, points[p_size - 4].x);
            let tail_span = x_span(tail, points[p_size - 2]);
            for (a, b) in [(x1.0, x2.0), (x1.1, x2.1)] {
                if (a - b).abs() > K_ROW_ENDPOINT_GAP && (a - b).abs() > tail_span {
                    left = a.min(b);
                    right = a.max(b);
                }
            }
        }

        // Keep candidates whose x span overlaps the anchor range, pick the widest one.
        let mut index = None;
        let mut max_x_span = i64::MIN;
        for (i, pi) in candidates {
            let row = &rows[i].points;
            let bs = x_span(row[pi], row[pi + 1]);
            let ts = (left - right).abs();
            let (front, back) = x_range([row[pi].x, row[pi + 1].x, left, right]);
            let dd = back - front;
            if dd < bs + ts && (bs - ts) < ts {
                let x_span = x_span(row[0], row[1]);
                if x_span > max_x_span {
                    index = Some(i);
                    max_x_span = x_span;
                }
            }
        }
        if let Some(index) = index {
            chains.last_mut().expect("the first chain was added").push(index);
            marked[index] = true;
            index_ptr = index;
        }

        // When no row matched, start a new chain at the first unvisited row.
        let Some(unvisited) = marked.iter().position(|marked| !marked) else {
            break;
        };
        if index.is_none() {
            index_ptr = unvisited;
            chains.push(vec![unvisited]);
            marked[unvisited] = true;
        }
    }
    chains
}

/// FillBase.cpp:332-377. Splice chains together: when chain i's row n starts right above the tail of
/// an unconsumed chain j with overlapping x span, insert chain j between the
/// two halves of chain i.
fn top_reorder_merge_chains(chains: &[Vec<usize>], rows: &[Polyline], scale_width: f32) -> Vec<Vec<usize>> {
    let row_tol = (LINE_WIDTH * scale_width) as f64 * 1000.;
    let mut merged: Vec<Vec<usize>> = Vec::new();
    let mut consumed = vec![false; chains.len()];
    for (i, chain) in chains.iter().enumerate() {
        // Defensive: single-point rows carry no segment to splice on.
        let splice = (0..chain.len()).filter(|&n| rows[chain[n]].points.len() >= 2).find_map(|n| {
            let row = &rows[chain[n]].points;
            let j = (0..chains.len()).find(|&j| {
                let tail = &chains[j].last().map_or(&[][..], |&last| &rows[last].points[..]);
                let [.., before_last, last] = tail else { return false };
                if i == j || consumed[j] {
                    return false;
                }
                let by = row[0].y as f32;
                let ty = last.y as f32;
                if !(((by - ty) as f64) < row_tol && (by - ty) > 0.) {
                    return false;
                }
                let bs = x_span(row[0], row[1]);
                let ts = x_span(*last, *before_last);
                let (front, back) = x_range([row[0].x, row[1].x, last.x, before_last.x]);
                back - front < bs + ts
            })?;
            Some((n, j))
        });
        if let Some((n, j)) = splice {
            consumed[j] = true;
            merged.push(chain[..n].to_vec());
            merged.push(chains[j].clone());
            merged.push(chain[n..].to_vec());
        } else if !consumed[i] {
            merged.push(chain.clone());
        }
    }
    merged
}

/// FillBase.cpp:379-410 `void reorder_top_infill_polylines(Polylines &polylines, float fill_angle, float scale_width)`
fn reorder_top_infill_polylines(polylines: &mut Polylines, fill_angle: f32, scale_width: f32) {
    let turned = |polylines: &[Polyline], rotation: Rotation2D| -> Polylines {
        polylines.iter().map(|polyline| Polyline::from_points(polyline.points.iter().map(|&p| rotation.rotated(p)).collect())).collect()
    };
    let rot_angle = top_reorder_scan_angle(polylines, fill_angle);
    let mut rows = top_reorder_split_rows(&turned(polylines, Rotation2D::new(-rot_angle)), scale_width);
    if rows.is_empty() {
        return;
    }
    let mut order: Vec<usize> = (0..rows.len()).collect();
    libcxx_sort(&mut order, |&a, &b| rows[a].points[0].y < rows[b].points[0].y);
    let rows: Polylines = order.into_iter().map(|i| std::mem::take(&mut rows[i])).collect();

    let chains = top_reorder_chain_rows(&rows, scale_width);
    let merged = top_reorder_merge_chains(&chains, &rows, scale_width);

    // Rotate the rows back into the original frame and emit them in chained
    // order, keeping the first occurrence of each row.
    let mut rows: Vec<Option<Polyline>> = turned(&rows, Rotation2D::new(rot_angle)).into_iter().map(Some).collect();
    *polylines = merged.iter().flatten().filter_map(|&idx| rows[idx].take()).collect();
}

/// New paths of a filler that turned its expolygon by `-infill_angle` must be rotated back (FillGyroid.cpp:201-205).
pub(crate) fn rotate_back(infill_angle: f32, polylines: &mut [Polyline]) {
    if infill_angle.abs() as f64 >= EPSILON {
        for polyline in polylines {
            polyline.rotate(infill_angle as f64);
        }
    }
}

/// `ExtrusionEntity::set_reverse()`: a loop has none (ExtrusionEntity.hpp:113).
pub(crate) fn set_reverse(entity: &mut ExtrusionEntityType) {
    match entity {
        ExtrusionEntityType::Path(path) => path.set_reverse(),
        ExtrusionEntityType::MultiPath(multi_path) => multi_path.set_reverse(),
        ExtrusionEntityType::Collection(collection) => collection.set_reverse(),
        ExtrusionEntityType::Loop(_) => {}
    }
}

/// `ExtrusionEntityCollection::polygons_covered_by_spacing(const float scaled_epsilon)` (ExtrusionEntity.cpp:59-69, 91-95,
/// ExtrusionEntityCollection.cpp)
pub(crate) fn polygons_covered_by_spacing(entities: &[ExtrusionEntityType], scaled_epsilon: f32) -> FlowResult<Polygons> {
    fn path_covered(path: &ExtrusionPath, scaled_epsilon: f32, out: &mut Polygons) -> FlowResult<()> {
        // Instantiating the Flow class to get the line spacing.
        // Don't know the nozzle diameter, setting to zero. It shall not matter it shall be optimized out by the compiler.
        let flow = if is_bridge(path.role) { Flow::bridging_flow(path.width, 0.) } else { Flow::new(path.width, path.height, 0.)? };
        out.extend(path.polyline.offset(
            0.5f32.mul_add(flow.scaled_spacing() as f32, scaled_epsilon),
            DEFAULT_LINE_JOIN_TYPE,
            DEFAULT_LINE_MITER_LIMIT,
            DEFAULT_END_TYPE,
        ));
        Ok(())
    }
    let mut out = Polygons::new();
    for entity in entities {
        match entity {
            ExtrusionEntityType::Path(path) => path_covered(path, scaled_epsilon, &mut out)?,
            ExtrusionEntityType::Loop(l) => l.paths.iter().try_for_each(|path| path_covered(path, scaled_epsilon, &mut out))?,
            ExtrusionEntityType::MultiPath(m) => m.paths.iter().try_for_each(|path| path_covered(path, scaled_epsilon, &mut out))?,
            ExtrusionEntityType::Collection(c) => out.extend(polygons_covered_by_spacing(&c.entities, scaled_epsilon)?),
        }
    }
    Ok(out)
}
