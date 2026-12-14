//! Faithful 1:1 line-by-line port of BambuStudio
//! `src/libslic3r/Fill/FillConcentric.cpp` (+ `.hpp`).
//!
//! C++ Reference:
//! - Fill/FillConcentric.hpp
//! - Fill/FillConcentric.cpp
//!
//! `coord_t` -> `i64` (`Coord`), `coordf_t` -> `f64` (`CoordF`).
//!
//! Modelling notes (see also the per-line comments):
//! - The C++ class derives from `Fill`. There is no shared `Fill` base struct in
//!   the Rust port (the fill module is otherwise procedural), so the base members
//!   this fill reads/writes — `spacing` (unscaled), `loop_clipping` (scaled) — and
//!   the `FillConcentric`-specific `print_config`/`print_object_config` pointers
//!   (FillConcentric.hpp:31-32) are carried directly on this struct, exactly as the
//!   sibling `FillConcentricInternal` port does.
//! - C++ `print_config->nozzle_diameter.values` is a `ConfigOptionFloats` (a vector,
//!   one per extruder). The Rust `PrintConfig::nozzle_diameter` is a single scalar
//!   (`CoordF`), so `std::min_element(...)` over that single value is just the value
//!   itself. See the `min_nozzle_diameter` line.
//! - BLOCKED: `union_pt_chained_outside_in` (ClipperUtils.cpp:1019) requires the
//!   legacy `ClipperLib::PolyTree` produced by `union_pt` plus the recursive
//!   outside-in traversal `traverse_pt_outside_in`/`chain_clipper_polynodes`. The
//!   crate's Clipper backend is Clipper2, which exposes neither a `PolyTree64`
//!   traversal nor `chain_clipper_polynodes`, so the exact loop ORDERING cannot be
//!   reproduced byte-for-byte yet. We perform the boolean union of the collected
//!   loops (so the geometry is correct) but the chained order is not byte-exact;
//!   this is annotated inline at the call site.

// FillConcentric.cpp:1-8
// #include "../ClipperUtils.hpp"
// #include "../ExPolygon.hpp"
// #include "../Surface.hpp"
// #include "../VariableWidth.hpp"
// #include "Arachne/WallToolPaths.hpp"
// #include "FillConcentric.hpp"
// #include <libslic3r/ShortestPath.hpp>
use crate::arachne::utils::extrusion_line::{to_thick_polyline, ExtrusionLine, VariableWidthLines};
use crate::arachne::wall_tool_paths::{WallToolPaths, WallToolPathsParams};
use crate::clipper2_utils::{offset2_ex_2, offset_ex_2, union_ex_2};
use crate::geometry::{
    to_polygons as expolygons_to_polygons, BoundingBox, ExPolygon, ExPolygons, Point, Polygons,
    Polyline, Polylines, ThickPolyline, ThickPolylines,
};
use crate::print_config::{PrintConfig, PrintObjectConfig};
use crate::shortest_path::reorder_by_shortest_traverse;
use crate::{scale, scaled, unscale, Coord};

use super::{adjust_solid_spacing, FillParams};

// FillConcentric.cpp:10
// namespace Slic3r {

/// FillConcentric.hpp:8-35  class FillConcentric : public Fill
///
/// Carries the `Fill` base members this fill reads/writes plus the
/// `FillConcentric`-specific config pointers (FillConcentric.hpp:31-32).
pub struct FillConcentric<'a> {
    // Fill base (FillBase.hpp): `coordf_t spacing;` — in unscaled coordinates.
    pub spacing: f64,
    // Fill base (FillBase.hpp): `coord_t loop_clipping;` — in scaled coordinates.
    pub loop_clipping: Coord,
    // FillConcentric.hpp:31  const PrintConfig *print_config = nullptr;
    pub print_config: Option<&'a PrintConfig>,
    // FillConcentric.hpp:32  const PrintObjectConfig *print_object_config = nullptr;
    pub print_object_config: Option<&'a PrintObjectConfig>,
}

impl<'a> FillConcentric<'a> {
    /// FillConcentric.hpp:12  bool is_self_crossing() override { return false; }
    pub fn is_self_crossing(&self) -> bool {
        false
    }

    /// FillConcentric.hpp:29  bool no_sort() const override { return true; }
    pub fn no_sort(&self) -> bool {
        true
    }

    /// FillConcentric.cpp:12-65
    /// void FillConcentric::_fill_surface_single(
    ///     const FillParams &params, unsigned int thickness_layers,
    ///     const std::pair<float, Point> &direction, ExPolygon expolygon,
    ///     Polylines &polylines_out)
    pub fn _fill_surface_single(
        &mut self,
        params: &FillParams,
        _thickness_layers: u32,
        _direction: &(f32, Point),
        expolygon: ExPolygon,
        polylines_out: &mut Polylines,
    ) {
        // no rotation is supported for this infill pattern
        // FillConcentric.cpp:20  BoundingBox bounding_box = expolygon.contour.bounding_box();
        let bounding_box: BoundingBox = expolygon.contour.bounding_box();

        // FillConcentric.cpp:22  coord_t min_spacing = scale_(this->spacing);
        // `scale_` is a double (libslic3r.h `val / SCALING_FACTOR`) and the conversion to coord_t truncates;
        // `crate::scale` rounds (0.4570796 mm: 45707 against 45708, and every loop of a concentric fill drifts by
        // a unit more). R1031 FILL_CONCENTRIC_MIN_SPACING_TRUNC (faithful); `=0`: rounded as before.
        let min_spacing: Coord = if crate::faithful_gate("FILL_CONCENTRIC_MIN_SPACING_TRUNC") {
            (self.spacing / crate::libslic3r::scaling_factor()) as Coord
        } else {
            scale(self.spacing)
        };
        // FillConcentric.cpp:23  coord_t distance = coord_t(min_spacing / params.density);
        // `min_spacing / params.density` is coord_t over float: a float division (FillParams::density is a
        // float, FillBase.hpp:45). Gate FILL_CONCENTRIC_LOOPS_PIN (faithful): the float division, the
        // ClipperLib miter offset2_ex and union_pt_chained_outside_in below; off: the earlier arm.
        let loops_pin = crate::faithful_gate("FILL_CONCENTRIC_LOOPS_PIN");
        let mut distance: Coord = if loops_pin {
            ((min_spacing as f32) / (params.density as f32)) as Coord
        } else {
            (min_spacing as f64 / params.density as f64) as Coord
        };

        // FillConcentric.cpp:25  if (params.density > 0.9999f && !params.dont_adjust) {
        if params.density > 0.9999 && !params.dont_adjust {
            // FillConcentric.cpp:26  distance = this->_adjust_solid_spacing(bounding_box.size()(0), distance);
            distance = adjust_solid_spacing(bounding_box.size().x(), distance);
            // FillConcentric.cpp:27  this->spacing = unscale<double>(distance);
            self.spacing = unscale(distance);
        }

        // FillConcentric.cpp:30  Polygons loops = to_polygons(expolygon);
        let mut loops: Polygons = expolygon.to_polygons();
        // FillConcentric.cpp:31  ExPolygons last { std::move(expolygon) };
        let mut last: ExPolygons = vec![expolygon];
        // FillConcentric.cpp:32  while (! last.empty()) {
        while !last.is_empty() {
            // FillConcentric.cpp:33  last = offset2_ex(last, -(distance + min_spacing/2), +min_spacing/2);
            //
            // FIDELITY-NOTE(F1): geo/Clipper2 join-type approximation. C++ `offset2_ex`
            // defaults to `ClipperLib::jtMiter` (ClipperUtils.hpp:31,397 `DefaultJoinType`),
            // i.e. sharp/mitered corners. The crate's `offset2_ex_2` runs the faithful
            // Clipper2 FFI but with `JoinType::Round` (Clipper2Utils.cpp:186). Rounded vs
            // mitered corners change the inset contour geometry slightly. Re-routing to a
            // miter-join Clipper path is a cross-cutting backend change, not a per-file fix.
            // The integer `coord_t` deltas are negated in integer space (matching C++) then
            // widened to f64; for integral values `-(x as f64) == (-x) as f64`.
            last = if loops_pin {
                // ClipperUtils.cpp:581-584, the default join type jtMiter and miter limit 3
                // (ClipperUtils.hpp:31-37, 397); the coord_t deltas converted to float.
                crate::clipper_utils::cpp::Offset2Ex::offset2_ex(
                    last.as_slice(),
                    (-(distance + min_spacing / 2)) as f32,
                    (min_spacing / 2) as f32,
                    crate::clipper_utils::cpp::DEFAULT_JOIN_TYPE,
                    crate::clipper_utils::cpp::DEFAULT_MITER_LIMIT,
                )
            } else {
                offset2_ex_2(
                    &last,
                    -(distance + min_spacing / 2) as f64,
                    (min_spacing / 2) as f64,
                )
            };
            // FillConcentric.cpp:34  append(loops, to_polygons(last));
            loops.extend(expolygons_to_polygons(&last));
        }

        // generate paths from the outermost to the innermost, to avoid
        // adhesion problems of the first central tiny loops
        // FillConcentric.cpp:39  loops = union_pt_chained_outside_in(loops);
        //
        // FIDELITY-NOTE(F1): geo/Clipper2 backend. `union_pt_chained_outside_in` relies
        // on the legacy `ClipperLib::PolyTree` (`union_pt`) plus the recursive outside-in
        // chaining `traverse_pt_outside_in`/`chain_clipper_polynodes`, neither of which the
        // Clipper2 FFI exposes. The helper below performs the boolean union (correct loop
        // GEOMETRY) and reverses holes to CCW exactly as the C++ traversal does; only the
        // nearest-neighbour sibling ORDER from `chain_clipper_polynodes` is not reproduced.
        loops = if loops_pin { crate::clipper_utils::cpp::union_pt_chained_outside_in(&loops) } else { union_pt_chained_outside_in(&loops) };

        // split paths using a nearest neighbor search
        // FillConcentric.cpp:42  size_t iPathFirst = polylines_out.size();
        let i_path_first: usize = polylines_out.len();
        // FillConcentric.cpp:43  Point last_pos(0, 0);
        let mut last_pos: Point = Point::new(0, 0);
        // FillConcentric.cpp:44  for (const Polygon &loop : loops) {
        for loop_ in loops.iter() {
            // FillConcentric.cpp:45  polylines_out.emplace_back(loop.split_at_index(last_pos.nearest_point_index(loop.points)));
            polylines_out.push(loop_.split_at_index(last_pos.nearest_point_index(&loop_.points)));
            // FillConcentric.cpp:46  last_pos = polylines_out.back().last_point();
            last_pos = polylines_out.last().unwrap().last_point();
        }

        // clip the paths to prevent the extruder from getting exactly on the first point of the loop
        // Keep valid paths only.
        // FillConcentric.cpp:51  size_t j = iPathFirst;
        let mut j: usize = i_path_first;
        // FillConcentric.cpp:52  for (size_t i = iPathFirst; i < polylines_out.size(); ++ i) {
        for i in i_path_first..polylines_out.len() {
            // FillConcentric.cpp:53  polylines_out[i].clip_end(this->loop_clipping);
            polylines_out[i].clip_end(self.loop_clipping as f64);
            // FillConcentric.cpp:54  if (polylines_out[i].is_valid()) {
            if polylines_out[i].is_valid() {
                // FillConcentric.cpp:55-56  if (j < i) polylines_out[j] = std::move(polylines_out[i]);
                if j < i {
                    polylines_out[j] = std::mem::take(&mut polylines_out[i]);
                }
                // FillConcentric.cpp:57  ++ j;
                j += 1;
            }
        }
        // FillConcentric.cpp:60-61  if (j < polylines_out.size()) polylines_out.erase(begin()+j, end());
        if j < polylines_out.len() {
            polylines_out.truncate(j);
        }
        //TODO: return ExtrusionLoop objects to get better chained paths,
        // otherwise the outermost loop starts at the closest point to (0, 0).
        // We want the loops to be split inside the G-code generator to get optimum path planning.
    }

    /// FillBase.cpp:99-113
    /// Polylines Fill::fill_surface(const Surface *surface, const FillParams &params)
    ///
    /// The base's method as this filler inherits it. `overlap` is `Fill::overlap`
    /// (FillBase.hpp: 0 unless the caller sets it; `Layer::make_fills` leaves it).
    pub fn fill_surface(
        &mut self,
        surface: &crate::surface::Surface,
        params: &FillParams,
        overlap: f64,
    ) -> Polylines {
        // FillBase.cpp:102  Slic3r::ExPolygons expp = offset_ex(surface->expolygon, float(scale_(this->overlap - 0.5 * this->spacing)));
        let delta = ((-0.5f64).mul_add(self.spacing, overlap) / crate::libslic3r::scaling_factor()) as f32;
        let expp: ExPolygons = crate::clipper_utils::offset_expolygons_clib_scaled(
            std::slice::from_ref(&surface.expolygon),
            delta as f64,
            crate::clipper_utils::OffsetJoinType::Miter,
        );
        // FillBase.cpp:104-112. `_infill_direction(surface)` (FillBase.cpp:205-230): this filler
        // reads neither the angle nor the reference point ("no rotation is supported").
        let direction: (f32, Point) = (0.0, Point::new(0, 0));
        let mut polylines_out: Polylines = Polylines::new();
        for expoly in expp.into_iter() {
            self._fill_surface_single(
                params,
                surface.thickness_layers as u32,
                &direction,
                expoly,
                &mut polylines_out,
            );
        }
        polylines_out
    }

    /// FillBase.cpp:115-124
    /// ThickPolylines Fill::fill_surface_arachne(const Surface* surface, const FillParams& params)
    pub fn fill_surface_arachne(
        &mut self,
        surface: &crate::surface::Surface,
        params: &FillParams,
        overlap: f64,
    ) -> ThickPolylines {
        // FillBase.cpp:118  Slic3r::ExPolygons expp = offset_ex(surface->expolygon, float(scale_(this->overlap - 0.5 * this->spacing)));
        let delta = ((-0.5f64).mul_add(self.spacing, overlap) / crate::libslic3r::scaling_factor()) as f32;
        let expp: ExPolygons = crate::clipper_utils::offset_expolygons_clib_scaled(
            std::slice::from_ref(&surface.expolygon),
            delta as f64,
            crate::clipper_utils::OffsetJoinType::Miter,
        );
        // FillBase.cpp:120-123
        let direction: (f32, Point) = (0.0, Point::new(0, 0));
        let mut thick_polylines_out: ThickPolylines = ThickPolylines::new();
        for expoly in expp.into_iter() {
            self._fill_surface_single_thick(
                params,
                surface.thickness_layers as u32,
                &direction,
                expoly,
                &mut thick_polylines_out,
            );
        }
        thick_polylines_out
    }

    /// FillBase.cpp:127-176
    /// void Fill::fill_surface_extrusion(const Surface* surface, const FillParams& params, ExtrusionEntitiesPtr& out)
    pub fn fill_surface_extrusion(
        &mut self,
        surface: &crate::surface::Surface,
        params: &FillParams,
        overlap: f64,
        out: &mut Vec<crate::extrusion_entity::ExtrusionEntityType>,
    ) {
        // FillBase.cpp:129-138 (no InfillFailedException is thrown by this filler)
        let mut polylines: Polylines = Polylines::new();
        let mut thick_polylines: ThickPolylines = ThickPolylines::new();
        if params.use_arachne {
            thick_polylines = self.fill_surface_arachne(surface, params, overlap);
        } else {
            polylines = self.fill_surface(surface, params, overlap);
        }

        // FillBase.cpp:140
        if !polylines.is_empty() || !thick_polylines.is_empty() {
            // FillBase.cpp:141-154: the flow from the spacing the pattern may have adjusted
            let mut flow_mm3_per_mm: f64 = params.flow.mm3_per_mm().unwrap_or(0.0);
            let mut flow_width: f64 = params.flow.width();
            if params.using_internal_flow {
                // not a solid infill: the slight variation of the spacing is ignored
            } else {
                let new_flow = params.flow.with_spacing(self.spacing).expect("with_spacing");
                flow_mm3_per_mm = new_flow.mm3_per_mm().unwrap_or(0.0);
                flow_width = new_flow.width();
            }
            // FillBase.cpp:155-160: "Only concentric fills are not sorted."
            let mut eec = crate::extrusion_entity::ExtrusionEntityCollection::new();
            eec.no_sort = self.no_sort();
            let idx: usize = eec.entities.len();
            // FillBase.cpp:161-171
            if params.use_arachne {
                let new_flow = params
                    .flow
                    .with_spacing(self.spacing as f32 as f64)
                    .expect("with_spacing");
                crate::variable_width::variable_width(
                    &thick_polylines,
                    params.extrusion_role,
                    &new_flow,
                    &mut eec.entities,
                );
                thick_polylines.clear();
            } else {
                crate::extrusion_entity::extrusion_entities_append_paths(
                    &mut eec.entities,
                    polylines,
                    params.extrusion_role,
                    flow_mm3_per_mm,
                    flow_width as f32,
                    params.flow.height() as f32,
                );
            }
            // FillBase.cpp:172-175
            if !params.can_reverse {
                for i in idx..eec.entities.len() {
                    match &mut eec.entities[i] {
                        crate::extrusion_entity::ExtrusionEntityType::Path(e) => e.set_reverse(),
                        crate::extrusion_entity::ExtrusionEntityType::MultiPath(e) => e.set_reverse(),
                        crate::extrusion_entity::ExtrusionEntityType::Collection(e) => e.set_reverse(),
                        _ => {}
                    }
                }
            }
            // FillBase.cpp:157  out.push_back(eec = new ExtrusionEntityCollection());
            out.push(crate::extrusion_entity::ExtrusionEntityType::Collection(Box::new(eec)));
        }
    }

    /// FillConcentric.cpp:67-145
    /// void FillConcentric::_fill_surface_single(const FillParams& params,
    ///     unsigned int thickness_layers, const std::pair<float, Point>& direction,
    ///     ExPolygon expolygon, ThickPolylines& thick_polylines_out)
    ///
    /// (Rust has no overloading; the `ThickPolylines` overload is suffixed `_thick`.)
    pub fn _fill_surface_single_thick(
        &mut self,
        params: &FillParams,
        thickness_layers: u32,
        direction: &(f32, Point),
        expolygon: ExPolygon,
        thick_polylines_out: &mut ThickPolylines,
    ) {
        // FillConcentric.cpp:73  assert(params.use_arachne);
        assert!(params.use_arachne);
        // FillConcentric.cpp:74  assert(this->print_config != nullptr && this->print_object_config != nullptr);
        assert!(self.print_config.is_some() && self.print_object_config.is_some());
        let print_config = self.print_config.unwrap();

        // no rotation is supported for this infill pattern
        // FillConcentric.cpp:77  Point bbox_size = expolygon.contour.bounding_box().size();
        let bbox_size: Point = expolygon.contour.bounding_box().size();
        // FillConcentric.cpp:78  coord_t min_spacing = scaled<coord_t>(this->spacing);
        let min_spacing: Coord = scaled(self.spacing);

        // FillConcentric.cpp:80  if (params.density > 0.9999f && !params.dont_adjust) {
        if params.density > 0.9999 && !params.dont_adjust {
            // FillConcentric.cpp:81  coord_t loops_count = std::max(bbox_size.x(), bbox_size.y()) / min_spacing + 1;
            let loops_count: Coord = std::cmp::max(bbox_size.x(), bbox_size.y()) / min_spacing + 1;
            // FillConcentric.cpp:82  Polygons polygons = offset(expolygon, float(min_spacing) / 2.f);
            // ClipperUtils.cpp:559-560: the ClipperLib offset of an ExPolygon with DefaultJoinType
            // (jtMiter) and DefaultMiterLimit, the raw paths as polygons. (Until R929 this was the
            // Clipper2 offset with round joins of Clipper2Utils; nothing live reached it then: the
            // only caller is Layer::make_fills behind FILL_CONCENTRIC_PIN.)
            let polygons: Polygons = crate::clipper_utils::cpp::Offset::offset(
                &expolygon,
                min_spacing as f32 / 2.0,
                crate::clipper_utils::cpp::DEFAULT_JOIN_TYPE,
                crate::clipper_utils::cpp::DEFAULT_MITER_LIMIT,
            );

            // FillConcentric.cpp:84  double min_nozzle_diameter = *std::min_element(nozzle_diameter.values...);
            // The Rust PrintConfig holds a single nozzle diameter, so the min over the
            // (one-element) `values` is that value itself.
            let min_nozzle_diameter: f64 = print_config.nozzle_diameter;
            // FillConcentric.cpp:85  Arachne::WallToolPathsParams input_params;
            let mut input_params = WallToolPathsParams::default();
            // FillConcentric.cpp:86  input_params.min_bead_width = 0.85 * min_nozzle_diameter;
            input_params.min_bead_width = (0.85 * min_nozzle_diameter) as f32;
            // FillConcentric.cpp:87  input_params.min_feature_size = 0.25 * min_nozzle_diameter;
            input_params.min_feature_size = (0.25 * min_nozzle_diameter) as f32;
            // FillConcentric.cpp:88  input_params.wall_transition_length = 1.0 * min_nozzle_diameter;
            input_params.wall_transition_length = (1.0 * min_nozzle_diameter) as f32;
            // FillConcentric.cpp:89  input_params.wall_transition_angle = 10;
            input_params.wall_transition_angle = 10.0;
            // FillConcentric.cpp:90  input_params.wall_transition_filter_deviation = 0.25 * min_nozzle_diameter;
            input_params.wall_transition_filter_deviation = (0.25 * min_nozzle_diameter) as f32;
            // FillConcentric.cpp:91  input_params.wall_distribution_count = 1;
            input_params.wall_distribution_count = 1;

            // FillConcentric.cpp:93  Arachne::WallToolPaths wallToolPaths(polygons, min_spacing, min_spacing, loops_count, 0, params.layer_height, input_params);
            let mut wall_tool_paths = WallToolPaths::new(
                polygons,
                min_spacing,
                min_spacing,
                loops_count as usize,
                0,
                params.layer_height,
                input_params,
            );

            // FillConcentric.cpp:95  std::vector<Arachne::VariableWidthLines> loops = wallToolPaths.getToolPaths();
            let loops: Vec<VariableWidthLines> = wall_tool_paths.get_tool_paths().clone();
            // FillConcentric.cpp:96  std::vector<const Arachne::ExtrusionLine*> all_extrusions;
            let mut all_extrusions: Vec<&ExtrusionLine> = Vec::new();
            // FillConcentric.cpp:97  for (Arachne::VariableWidthLines& loop : loops) {
            for loop_ in loops.iter() {
                // FillConcentric.cpp:98-99  if (loop.empty()) continue;
                if loop_.is_empty() {
                    continue;
                }
                // FillConcentric.cpp:100-101  for (const Arachne::ExtrusionLine& wall : loop) all_extrusions.emplace_back(&wall);
                for wall in loop_.iter() {
                    all_extrusions.push(wall);
                }
            }

            // Split paths using a nearest neighbor search.
            // FillConcentric.cpp:105  size_t firts_poly_idx = thick_polylines_out.size();
            let firts_poly_idx: usize = thick_polylines_out.len();
            // FillConcentric.cpp:106  Point last_pos(0, 0);
            let mut last_pos: Point = Point::new(0, 0);
            // FillConcentric.cpp:107  for (const Arachne::ExtrusionLine* extrusion : all_extrusions) {
            for extrusion in all_extrusions.iter() {
                // FillConcentric.cpp:108-109  if (extrusion->empty()) continue;
                if extrusion.is_empty() {
                    continue;
                }

                // FillConcentric.cpp:111  ThickPolyline thick_polyline = Arachne::to_thick_polyline(*extrusion);
                let mut thick_polyline = to_thick_polyline(extrusion);
                // FillConcentric.cpp:112  if (extrusion->is_closed && points.front() == points.back() && width.front() == width.back()) {
                if extrusion.is_closed
                    && thick_polyline.points.first() == thick_polyline.points.last()
                    && thick_polyline.widths.first() == thick_polyline.widths.last()
                {
                    // FillConcentric.cpp:113  thick_polyline.points.pop_back();
                    thick_polyline.points.pop();
                    // FillConcentric.cpp:114  assert(thick_polyline.points.size() * 2 == thick_polyline.width.size());
                    debug_assert!(thick_polyline.points.len() * 2 == thick_polyline.widths.len());
                    // FillConcentric.cpp:115  int nearest_idx = last_pos.nearest_point_index(thick_polyline.points);
                    let nearest_idx: i32 = last_pos.nearest_point_index(&thick_polyline.points);
                    // FillConcentric.cpp:116  std::rotate(points.begin(), points.begin() + nearest_idx, points.end());
                    thick_polyline.points.rotate_left(nearest_idx as usize);
                    // FillConcentric.cpp:117  std::rotate(width.begin(), width.begin() + 2 * nearest_idx, width.end());
                    thick_polyline.widths.rotate_left(2 * nearest_idx as usize);
                    // FillConcentric.cpp:118  thick_polyline.points.emplace_back(thick_polyline.points.front());
                    let front = thick_polyline.points[0];
                    thick_polyline.points.push(front);
                }
                // FillConcentric.cpp:120  thick_polylines_out.emplace_back(std::move(thick_polyline));
                thick_polylines_out.push(thick_polyline);
                // FillConcentric.cpp:121  last_pos = thick_polylines_out.back().last_point();
                last_pos = *thick_polylines_out.last().unwrap().last_point().unwrap();
            }

            // clip the paths to prevent the extruder from getting exactly on the first point of the loop
            // Keep valid paths only.
            // FillConcentric.cpp:126  size_t j = firts_poly_idx;
            let mut j: usize = firts_poly_idx;
            // FillConcentric.cpp:127  for (size_t i = firts_poly_idx; i < thick_polylines_out.size(); ++i) {
            for i in firts_poly_idx..thick_polylines_out.len() {
                // FillConcentric.cpp:128  thick_polylines_out[i].clip_end(this->loop_clipping);
                thick_polylines_out[i].clip_end(self.loop_clipping as f64);
                // FillConcentric.cpp:129  if (thick_polylines_out[i].is_valid()) {
                if thick_polylines_out[i].is_valid() {
                    // FillConcentric.cpp:130-131  if (j < i) thick_polylines_out[j] = std::move(thick_polylines_out[i]);
                    if j < i {
                        thick_polylines_out[j] = std::mem::take(&mut thick_polylines_out[i]);
                    }
                    // FillConcentric.cpp:132  ++j;
                    j += 1;
                }
            }
            // FillConcentric.cpp:135-136  if (j < thick_polylines_out.size()) thick_polylines_out.erase(begin()+int(j), end());
            if j < thick_polylines_out.len() {
                thick_polylines_out.truncate(j);
            }

            // FillConcentric.cpp:138  reorder_by_shortest_traverse(thick_polylines_out);
            reorder_by_shortest_traverse(thick_polylines_out);
        } else {
            // FillConcentric.cpp:141  Polylines polylines;
            let mut polylines: Polylines = Polylines::new();
            // FillConcentric.cpp:142  this->_fill_surface_single(params, thickness_layers, direction, expolygon, polylines);
            self._fill_surface_single(
                params,
                thickness_layers,
                direction,
                expolygon,
                &mut polylines,
            );
            // FillConcentric.cpp:143  append(thick_polylines_out, to_thick_polylines(std::move(polylines), min_spacing));
            let mut converted = to_thick_polylines(polylines, min_spacing as f64);
            thick_polylines_out.append(&mut converted);
        }
    }
}

/// Polyline.hpp:276
/// inline ThickPolylines to_thick_polylines(Polylines&& polylines, const coordf_t width)
/// {
///     ThickPolylines out;
///     out.reserve(polylines.size());
///     for (Polyline& polyline : polylines) {
///         out.emplace_back();
///         out.back().width.assign((polyline.points.size() - 1) * 2, width);
///         out.back().points = std::move(polyline.points);
///     }
///     return out;
/// }
pub fn to_thick_polylines(polylines: Polylines, width: f64) -> ThickPolylines {
    // Polyline.hpp:278  ThickPolylines out; out.reserve(polylines.size());
    let mut out: ThickPolylines = ThickPolylines::with_capacity(polylines.len());
    // Polyline.hpp:280  for (Polyline& polyline : polylines) {
    for polyline in polylines.into_iter() {
        // Polyline.hpp:281  out.emplace_back();
        let mut tp = ThickPolyline::new();
        // Polyline.hpp:282  out.back().width.assign((polyline.points.size() - 1) * 2, width);
        tp.widths = vec![width; (polyline.points.len() - 1) * 2];
        // Polyline.hpp:283  out.back().points = std::move(polyline.points);
        tp.points = polyline.points;
        out.push(tp);
    }
    // Polyline.hpp:286  return out;
    out
}

/// ClipperUtils.cpp:1019  Polygons union_pt_chained_outside_in(const Polygons &subject)
///
/// C++:
///     Polygons retval;
///     traverse_pt_outside_in(union_pt(subject).Childs, &retval);
///     return retval;
///
/// `traverse_pt_outside_in` (ClipperUtils.cpp:999) walks the `union_pt` PolyTree
/// depth-first, pushing each node's contour and, for each hole node
/// (`node->IsHole()`), reversing the pushed contour to CCW (ClipperUtils.cpp:1010-1013):
///     for (PolyNode *node : chain_clipper_polynodes(ordering_points, nodes)) {
///         retval->emplace_back(std::move(node->Contour));
///         if (node->IsHole()) retval->back().reverse(); // CW hole -> CCW
///         traverse_pt_outside_in(std::move(node->Childs), retval);
///     }
///
/// FIDELITY-NOTE(F1): geo/Clipper2 backend. The crate's Clipper backend is Clipper2,
/// which does not expose the legacy `ClipperLib::PolyTree` traversal nor
/// `chain_clipper_polynodes`. We rebuild the PolyTree as `ExPolygons` via the
/// faithful Clipper2 FFI `union_ex_2`, which yields the same loop GEOMETRY (and we
/// reverse holes to CCW exactly as `traverse_pt_outside_in` does). What is NOT yet
/// reproduced byte-for-byte is the sibling ORDERING: `chain_clipper_polynodes`
/// performs a nearest-neighbour chaining of node contour-front points, whereas the
/// ExPolygon reconstruction emits outer/holes in PolyTree iteration order. Tracked
/// as a blocked dependency (no Clipper2 PolyTree64 traversal in the FFI surface).
fn union_pt_chained_outside_in(subject: &Polygons) -> Polygons {
    // ClipperUtils.cpp:1021  Polygons retval;
    // ClipperUtils.cpp:1022  traverse_pt_outside_in(union_pt(subject).Childs, &retval);
    let union: ExPolygons = union_ex_2(subject);
    let mut retval: Polygons = Vec::new();
    for expoly in union.iter() {
        // ClipperUtils.cpp:1010  retval->emplace_back(std::move(node->Contour));
        // The outer contour is not a hole, so it is pushed as-is (CCW).
        retval.push(expoly.contour.clone());
        for hole in expoly.holes.iter() {
            // ClipperUtils.cpp:1010-1013  push the hole contour, then reverse it
            // because `node->IsHole()` is true (CW hole -> CCW for the output loop).
            let mut hole = hole.clone();
            hole.reverse();
            retval.push(hole);
        }
    }
    // ClipperUtils.cpp:1023  return retval;
    retval
}

// FillConcentric.cpp:147
// } // namespace Slic3r

/// Compatibility wrapper used by the procedural `fill::mod` dispatch
/// (`InfillPattern::Concentric` / `InfillPattern::FloatingConcentric`).
///
/// Repeatedly insets each input ExPolygon by `spacing` (unscaled mm) and emits a
/// closed `Polyline` per resulting contour. This is NOT the faithful
/// `_fill_surface_single` algorithm (which needs `FillParams`, density, the
/// `union_pt_chained_outside_in` ordering, and loop clipping threaded through the
/// `Fill` pipeline); it preserves the previous call-site behaviour so the build
/// stays green until the full pipeline is wired in.
pub fn generate_concentric_infill(
    fill_area: &[ExPolygon],
    spacing: crate::CoordF,
) -> Vec<Polyline> {
    use crate::clipper_utils::{offset_expolygon, OffsetJoinType};

    let mut result = Vec::new();

    for expoly in fill_area {
        let mut current = vec![expoly.clone()];
        loop {
            let mut next = Vec::new();
            for ep in &current {
                let shrunk = offset_expolygon(ep, -spacing, OffsetJoinType::Miter);
                next.extend(shrunk);
            }
            if next.is_empty() {
                break;
            }
            for ep in &next {
                if ep.contour.points.len() >= 3 {
                    let mut pts = ep.contour.points.clone();
                    pts.push(pts[0]);
                    result.push(Polyline::from_points(pts));
                }
                for hole in &ep.holes {
                    if hole.points.len() >= 3 {
                        let mut pts = hole.points.clone();
                        pts.push(pts[0]);
                        result.push(Polyline::from_points(pts));
                    }
                }
            }
            current = next;
        }
    }

    result
}
