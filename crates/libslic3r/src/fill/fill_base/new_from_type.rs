//! Fill/FillBase.cpp 30-190: `Fill::new_from_type`, `Fill::fill_surface`, `Fill::fill_surface_arachne` and
//! `Fill::fill_surface_extrusion`, over the filler classes of this directory.
//!
//! The C++ makes one object of a class derived from `Fill`. The classes of this crate keep the members of the base class they
//! read; `Filler` holds all of them with the members `Layer::make_fills` sets on a class, and lends them to the class of
//! `pattern` for each call.

use super::super::fill_rectilinear::{
    Fill2DLattice, FillCubic, FillGrid, FillLockedZag, FillMonotonic, FillMonotonicLineWGapFill, FillGlobalMonotonicLine, FillRectilinear,
    FillRectilinearClass, FillStars, FillSupportBase, FillTriangles,
};
use super::super::{fill3_d_honeycomb, fill_adaptive, fill_concentric, fill_concentric_internal, fill_cross_hatch, fill_floating_concentric};
use super::super::{fill_gyroid, fill_honeycomb, fill_lightning, fill_line, fill_plane_path, FillParams, LockRegionParam};
use super::Fill;
use crate::clipper_calls::offset_ex;
use crate::extrusion_entity::{extrusion_entities_append_paths, ExtrusionEntityCollection, ExtrusionEntityType};
use crate::geometry::{ExPolygon, ExPolygons, Point, Polygons, Polyline, ThickPolylines};
use crate::print_config::{InfillPattern, PrintConfig, PrintObjectConfig};
use crate::surface::Surface;

/// `class Fill` as `Fill::new_from_type` makes it.
#[derive(Clone)]
pub struct Filler<'a> {
    /// The class of the object.
    pub pattern: InfillPattern,
    pub base: Fill,
    /// FillBase.hpp:140 `FillAdaptive::Octree* adapt_fill_octree`
    pub adapt_fill_octree: Option<&'a fill_adaptive::Octree>,
    /// FillBase.hpp:143 `ExPolygons no_overlap_expolygons`
    pub no_overlap_expolygons: ExPolygons,
    /// FillLightning.hpp:25 `Generator *generator`
    pub generator: Option<&'a super::super::lightning::generator::Generator>,
    /// `print_config` and `print_object_config` of the concentric classes
    pub print_config: Option<&'a PrintConfig>,
    pub print_object_config: Option<&'a PrintObjectConfig>,
    /// FillFloatingConcentric.hpp:40-41
    pub lower_layer_unsupport_areas: ExPolygons,
    pub lower_sparse_polys: Polygons,
    /// FillRectilinear.hpp:135 `float gap_compensation_ratio` of FillMonotonicLineWGapFill
    pub gap_compensation_ratio: f32,
    /// FillRectilinear.hpp:182-184, the members of FillLockedZag
    pub lock_param: LockRegionParam,
    pub skin_pattern: InfillPattern,
    pub skeleton_pattern: InfillPattern,
}

/// `coord_t(..)`, `float(scale_(..))`: the double division by SCALING_FACTOR.
fn scale_(val: f64) -> f64 {
    val / crate::libslic3r::scaling_factor()
}

impl<'a> Filler<'a> {
    /// FillBase.cpp:33-73 `Fill* Fill::new_from_type(const InfillPattern type)`
    pub fn new_from_type(pattern: InfillPattern) -> Self {
        Self {
            pattern,
            base: Fill::new(),
            adapt_fill_octree: None,
            no_overlap_expolygons: ExPolygons::new(),
            generator: None,
            print_config: None,
            print_object_config: None,
            lower_layer_unsupport_areas: ExPolygons::new(),
            lower_sparse_polys: Polygons::new(),
            gap_compensation_ratio: 0.,
            lock_param: LockRegionParam::default(),
            skin_pattern: InfillPattern::Concentric,
            skeleton_pattern: InfillPattern::Concentric,
        }
    }

    /// FillBase.hpp:180-192 `virtual void copy_fill_data(const Fill *f)`
    pub fn copy_fill_data(&mut self, f: &Filler<'a>) {
        self.base.copy_fill_data(&f.base);
        self.adapt_fill_octree = f.adapt_fill_octree;
        self.no_overlap_expolygons = f.no_overlap_expolygons.clone();
    }

    /// FillBase.hpp:158 `virtual bool no_sort() const` and its overrides
    pub fn no_sort(&self) -> bool {
        use InfillPattern::*;
        matches!(self.pattern, Monotonic | MonotonicLine | GlobalMonotonicLine | Concentric | ConcentricInternal | FloatingConcentric)
    }

    /// FillBase.hpp:217 `virtual float _layer_angle(size_t idx) const` and its overrides
    fn _layer_angle(&self, idx: usize) -> f32 {
        use InfillPattern::*;
        match self.pattern {
            AlignedRectilinear | Grid | Triangles | Stars | Cubic | SupportBase | Lattice2D | HilbertCurve | ArchimedeanChords
            | IroningArchimedeanSpiral | OctagramSpiral => 0.,
            Honeycomb => (std::f64::consts::PI / 3.) as f32 * (idx % 3) as f32,
            _ => self.base._layer_angle(idx),
        }
    }

    /// FillBase.cpp:199-241 `Fill::_infill_direction(const Surface *surface) const`
    pub fn _infill_direction(&self, surface: &Surface) -> (f32, Point) {
        self.base._infill_direction_with(surface, |idx| self._layer_angle(idx))
    }

    /// The class of FillRectilinear.hpp the pattern names, with the members of the base class.
    fn rectilinear(&mut self, class: FillRectilinearClass) -> FillRectilinear {
        let mut f = FillRectilinear::with_class(class);
        f.base = std::mem::take(&mut self.base);
        f
    }

    /// `virtual Polylines fill_surface(const Surface *surface, const FillParams &params)`, the one of the class.
    pub fn fill_surface(&mut self, surface: &Surface, params: &FillParams) -> Vec<Polyline> {
        use FillRectilinearClass as C;
        use InfillPattern::*;
        // FillRectilinear.cpp:3075-3204
        macro_rules! of_class {
            ($class:ident, $name:ident) => {{
                let mut f = $name(self.rectilinear(C::$class));
                let polylines = f.fill_surface(surface, params);
                self.base = f.0.base;
                polylines
            }};
        }
        let class = match self.pattern {
            Monotonic => return of_class!(Monotonic, FillMonotonic),
            Grid => return of_class!(Grid, FillGrid),
            Triangles => return of_class!(Triangles, FillTriangles),
            Stars => return of_class!(Stars, FillStars),
            Cubic => return of_class!(Cubic, FillCubic),
            Lattice2D => return of_class!(Lattice2D, Fill2DLattice),
            SupportBase => return of_class!(SupportBase, FillSupportBase),
            Rectilinear => C::Rectilinear,
            AlignedRectilinear => C::AlignedRectilinear,
            ZigZag => C::ZigZag,
            CrossZag => C::CrossZag,
            LockedZag => C::LockedZag,
            _ => return self.fill_surface_base(surface, params),
        };
        let mut f = self.rectilinear(class);
        let polylines = f.fill_surface(surface, params);
        self.base = f.base;
        polylines
    }

    /// FillBase.cpp:99-113 `Polylines Fill::fill_surface(const Surface *surface, const FillParams &params)`
    fn fill_surface_base(&mut self, surface: &Surface, params: &FillParams) -> Vec<Polyline> {
        // Perform offset.
        let expp = offset_ex(&surface.expolygon, scale_((-0.5f64).mul_add(self.base.spacing, self.base.overlap)) as f32);
        // Create the infills for each of the regions.
        let mut polylines_out: Vec<Polyline> = Vec::new();
        let mut honeycomb = fill_honeycomb::FillHoneycomb::new(self.base.spacing);
        for expoly in expp {
            let direction = self._infill_direction(surface);
            self._fill_surface_single(params, surface.thickness_layers as u32, &direction, expoly, &mut honeycomb, &mut polylines_out);
        }
        polylines_out
    }

    /// `_fill_surface_single(const FillParams &, unsigned int, const std::pair<float, Point> &, ExPolygon, Polylines &)` of the
    /// class. (`honeycomb` is the object of FillHoneycomb, which keeps a cache between the calls.)
    fn _fill_surface_single(
        &mut self,
        params: &FillParams,
        thickness_layers: u32,
        direction: &(f32, Point),
        expolygon: ExPolygon,
        honeycomb: &mut fill_honeycomb::FillHoneycomb,
        out: &mut Vec<Polyline>,
    ) {
        use fill_plane_path::PlanPathPattern;
        use InfillPattern::*;
        let (angle, z, spacing) = (self.base.angle, self.base.z, self.base.spacing);
        match self.pattern {
            Concentric => {
                let mut f = self.concentric();
                f._fill_surface_single(params, thickness_layers, direction, expolygon, out);
                self.base.spacing = f.spacing;
            }
            Honeycomb => honeycomb.fill_surface_single(params, thickness_layers, direction, expolygon, out),
            Honeycomb3D => {
                let mut f = fill3_d_honeycomb::Fill3DHoneycomb { angle, spacing, z };
                f._fill_surface_single(params, thickness_layers, direction, expolygon, out);
                self.base.spacing = f.spacing;
            }
            Gyroid => {
                let mut f = fill_gyroid::FillGyroid::new(angle, z, spacing);
                f.fill_surface_single(params, thickness_layers, direction, expolygon, out);
                self.base.spacing = f.spacing;
            }
            CrossHatch => {
                let mut f = fill_cross_hatch::FillCrossHatch::new(angle, z, spacing);
                f.fill_surface_single(params, thickness_layers, direction, expolygon, out);
                self.base.spacing = f.spacing;
            }
            Line => {
                let mut f = fill_line::FillLine { spacing, _min_spacing: 0, _line_spacing: 0, _diagonal_distance: 0, _line_oscillation: 0 };
                f._fill_surface_single(params, thickness_layers, direction, expolygon, out);
                self.base.spacing = f.spacing;
            }
            HilbertCurve | ArchimedeanChords | IroningArchimedeanSpiral | OctagramSpiral => {
                let mut f = fill_plane_path::FillPlanePath::new(match self.pattern {
                    HilbertCurve => PlanPathPattern::HilbertCurve,
                    OctagramSpiral => PlanPathPattern::OctagramSpiral,
                    _ => PlanPathPattern::ArchimedeanChords,
                });
                f.spacing = spacing;
                f.bounding_box = self.base.bounding_box;
                f._fill_surface_single(params, thickness_layers, direction, expolygon, out);
                self.base.spacing = f.spacing;
            }
            AdaptiveCubic | SupportCubic => {
                // FillAdaptive.cpp:1335 `assert (this->adapt_fill_octree)`
                if self.adapt_fill_octree.is_some() {
                    fill_adaptive::Filler { z, spacing, adapt_fill_octree: self.adapt_fill_octree }
                        ._fill_surface_single(params, thickness_layers, direction, expolygon, out);
                }
            }
            Lightning => fill_lightning::Filler {
                layer_id: self.base.layer_id,
                spacing,
                overlap: self.base.overlap,
                generator: self.generator,
            }
            .fill_surface_single(params, thickness_layers, direction, expolygon, out),
            // FillBase.hpp:201-206: the empty one of the base class. FillConcentricInternal, FillFloatingConcentric and the
            // monotonic lines are laid by their fill_surface_extrusion; the classes of FillRectilinear have their own fill_surface.
            ConcentricInternal | FloatingConcentric | MonotonicLine | GlobalMonotonicLine | Rectilinear | AlignedRectilinear | Monotonic | Grid
            | Triangles | Stars | Cubic | SupportBase | ZigZag | CrossZag | LockedZag | Lattice2D => {}
        }
    }

    fn concentric(&self) -> fill_concentric::FillConcentric<'a> {
        fill_concentric::FillConcentric {
            spacing: self.base.spacing,
            loop_clipping: self.base.loop_clipping,
            print_config: self.print_config,
            print_object_config: self.print_object_config,
        }
    }

    /// FillBase.cpp:115-124 `ThickPolylines Fill::fill_surface_arachne(const Surface* surface, const FillParams& params)`. Only
    /// FillConcentric has a `_fill_surface_single` for thick lines.
    fn fill_surface_arachne(&mut self, surface: &Surface, params: &FillParams) -> ThickPolylines {
        if self.pattern != InfillPattern::Concentric {
            return ThickPolylines::new();
        }
        let mut f = self.concentric();
        let thick_polylines = f.fill_surface_arachne(surface, params, self.base.overlap);
        self.base.spacing = f.spacing;
        thick_polylines
    }

    /// `virtual void fill_surface_extrusion(const Surface *surface, const FillParams &params, ExtrusionEntitiesPtr &out)`, the
    /// one of the class. BBS: this method is used to fill the ExtrusionEntityCollection. It call fill_surface by default
    pub fn fill_surface_extrusion(&mut self, surface: &Surface, params: &FillParams, out: &mut Vec<ExtrusionEntityType>) {
        use InfillPattern::*;
        match self.pattern {
            ConcentricInternal => {
                let mut f = fill_concentric_internal::FillConcentricInternal {
                    layer_id: self.base.layer_id,
                    spacing: self.base.spacing,
                    loop_clipping: self.base.loop_clipping,
                    no_overlap_expolygons: std::mem::take(&mut self.no_overlap_expolygons),
                    print_config: self.print_config,
                    print_object_config: self.print_object_config,
                };
                f.fill_surface_extrusion(surface, params, out);
                self.no_overlap_expolygons = f.no_overlap_expolygons;
            }
            FloatingConcentric => {
                let mut f = fill_floating_concentric::FillFloatingConcentric {
                    spacing: self.base.spacing,
                    loop_clipping: self.base.loop_clipping,
                    no_overlap_expolygons: std::mem::take(&mut self.no_overlap_expolygons),
                    lower_layer_unsupport_areas: std::mem::take(&mut self.lower_layer_unsupport_areas),
                    lower_sparse_polys: std::mem::take(&mut self.lower_sparse_polys),
                    print_config: self.print_config,
                    print_object_config: self.print_object_config,
                };
                f.fill_surface_extrusion(surface, params, out);
                self.no_overlap_expolygons = f.no_overlap_expolygons;
                self.lower_layer_unsupport_areas = f.lower_layer_unsupport_areas;
                self.lower_sparse_polys = f.lower_sparse_polys;
            }
            MonotonicLine | GlobalMonotonicLine => {
                let mut f =
                    if self.pattern == GlobalMonotonicLine { FillGlobalMonotonicLine::new().0 } else { FillMonotonicLineWGapFill::new() };
                f.base = std::mem::take(&mut self.base);
                f.gap_compensation_ratio = self.gap_compensation_ratio;
                f.fill_surface_extrusion(surface, params, &self.no_overlap_expolygons, out);
                self.base = f.base;
            }
            LockedZag => {
                let mut f = FillLockedZag::new();
                f.lock_param = std::mem::take(&mut self.lock_param);
                f.skin_pattern = self.skin_pattern;
                f.skeleton_pattern = self.skeleton_pattern;
                f.fill_surface_extrusion(self, surface, params, out);
                self.lock_param = f.lock_param;
            }
            _ => self.fill_surface_extrusion_base(surface, params, out),
        }
    }

    /// FillBase.cpp:127-176 `void Fill::fill_surface_extrusion(const Surface* surface, const FillParams& params,
    /// ExtrusionEntitiesPtr& out)`
    fn fill_surface_extrusion_base(&mut self, surface: &Surface, params: &FillParams, out: &mut Vec<ExtrusionEntityType>) {
        let mut polylines: Vec<Polyline> = Vec::new();
        let mut thick_polylines = ThickPolylines::new();
        if params.use_arachne {
            thick_polylines = self.fill_surface_arachne(surface, params);
        } else {
            polylines = self.fill_surface(surface, params);
        }

        if !polylines.is_empty() || !thick_polylines.is_empty() {
            let (flow_mm3_per_mm, flow_width) = actual_flow(&params.flow, params, self.base.spacing);
            // Save into layer.
            let mut eec = ExtrusionEntityCollection::new();
            // Only concentric fills are not sorted.
            eec.no_sort = self.no_sort();
            if params.use_arachne {
                let new_flow = params.flow.with_spacing_thrown(self.base.spacing as f32 as f64);
                crate::variable_width::variable_width(&thick_polylines, params.extrusion_role, &new_flow, &mut eec.entities);
            } else {
                extrusion_entities_append_paths(
                    &mut eec.entities,
                    polylines,
                    params.extrusion_role,
                    flow_mm3_per_mm,
                    flow_width as f32,
                    params.flow.height() as f32,
                );
            }
            if !params.can_reverse {
                eec.entities.iter_mut().for_each(set_reverse);
            }
            out.push(ExtrusionEntityType::Collection(Box::new(eec)));
        }
    }
}

/// FillBase.cpp:141-154, FillRectilinear.cpp:4024-4036: calculate actual flow from spacing (which might have been adjusted by
/// the infill pattern generator): `flow_mm3_per_mm` and `flow_width`.
pub(crate) fn actual_flow(flow: &crate::flow::Flow, params: &FillParams, spacing: f64) -> (f64, f64) {
    let mm3_per_mm =
        |flow: &crate::flow::Flow| flow.mm3_per_mm().unwrap_or_else(|error| std::panic::panic_any(error));
    if params.using_internal_flow {
        // if we used the internal flow we're not doing a solid infill
        // so we can safely ignore the slight variation that might have
        // been applied to f->spacing
        (mm3_per_mm(flow), flow.width())
    } else {
        // (`flow_mm3_per_mm = params.flow.mm3_per_mm()` comes first in the C++ too, and may throw.)
        mm3_per_mm(flow);
        let new_flow = flow.with_spacing_thrown(spacing);
        (mm3_per_mm(&new_flow), new_flow.width())
    }
}

/// `virtual void set_reverse()` (ExtrusionEntity.hpp): a loop has the empty one of the base class.
pub(crate) fn set_reverse(entity: &mut ExtrusionEntityType) {
    match entity {
        ExtrusionEntityType::Path(e) => e.set_reverse(),
        ExtrusionEntityType::MultiPath(e) => e.set_reverse(),
        ExtrusionEntityType::Collection(e) => e.set_reverse(),
        _ => {}
    }
}
