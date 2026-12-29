//! Fill/FillRectilinear.cpp 3641-3753 and 3875-4050: `FillMonotonicLineWGapFill::fill_surface_extrusion` and the methods of
//! `FillLockedZag`.

use super::super::fill_base::new_from_type::{actual_flow, set_reverse, Filler};
use super::{append_monotonic_route, plan_monotonic_route, FillLockedZag, FillMonotonicLineWGapFill, FillParams};
use crate::clipper_calls::*;
use crate::extrusion_entity::{
    extrusion_entities_append_paths, extrusion_entities_append_paths_with_wipe, is_bridge, ExtrusionEntityCollection, ExtrusionEntityType,
    ExtrusionRole,
};
use crate::flow::Flow;
use crate::geometry::{ExPolygon, ExPolygons, Point, Polygon, Polyline, ThickPolyline, ThickPolylines};
use crate::libslic3r::{scaling_factor, EPSILON};
use crate::print_config::InfillPattern;
use crate::shortest_path::chain_points;
use crate::surface::Surface;
use crate::Coord;

/// libslic3r.h `INSET_OVERLAP_TOLERANCE`
const INSET_OVERLAP_TOLERANCE: f64 = 0.4;
/// libslic3r.h `RESOLUTION`
const RESOLUTION: f64 = 0.0125;

/// `coll_nosort->polygons_covered_by_spacing(10)`
fn polygons_covered_by_spacing(entities: &[ExtrusionEntityType]) -> Vec<Polygon> {
    let mut out = Vec::new();
    for entity in entities {
        match entity {
            ExtrusionEntityType::Path(path) => path.polygons_covered_by_spacing(&mut out, 10.),
            ExtrusionEntityType::MultiPath(multi_path) => multi_path.polygons_covered_by_spacing(&mut out, 10.),
            ExtrusionEntityType::Loop(extrusion_loop) => extrusion_loop.polygons_covered_by_spacing(&mut out, 10.),
            ExtrusionEntityType::Collection(collection) => out.extend(polygons_covered_by_spacing(&collection.entities)),
        }
    }
    out
}

/// ExPolygon.cpp:263-371 `ExPolygon::medial_axis`, with the widths of the C++ `width` array: two per segment, scaled.
fn medial_axis(ex: &ExPolygon, min: f64, max: f64, polylines: &mut ThickPolylines) {
    let mut pp = Vec::new();
    ex.medial_axis_thick_polylines(min, max, &mut pp);
    for pl in pp {
        if pl.points.len() < 2 || pl.width.is_empty() {
            continue;
        }
        let mut thick_polyline = ThickPolyline::with_capacity(pl.points.len());
        thick_polyline.points = pl.points;
        thick_polyline.widths = pl.width;
        thick_polyline.endpoints = [pl.endpoints.0, pl.endpoints.1];
        polylines.push(thick_polyline);
    }
}

impl FillMonotonicLineWGapFill {
    /// FillRectilinear.cpp:3641-3753 `void FillMonotonicLineWGapFill::fill_surface_extrusion(const Surface* surface, const
    /// FillParams& params, ExtrusionEntitiesPtr& out)`. `no_overlap_expolygons` is the member of the base class.
    pub fn fill_surface_extrusion(
        &mut self,
        surface: &Surface,
        params: &FillParams,
        no_overlap_expolygons: &ExPolygons,
        out: &mut Vec<ExtrusionEntityType>,
    ) {
        let mut coll_nosort = ExtrusionEntityCollection::new();
        coll_nosort.no_sort = self.no_sort();

        let mut polylines_rectilinear: Vec<Polyline> = Vec::new();
        let mut rectilinear_surface = surface.clone();
        let mut params2 = params.clone();
        params2.monotonic = true;
        params2.anchor_length_max = 0.;
        //BBS: always don't adjust the spacing of top surface infill
        params2.dont_adjust = true;

        // 1. The monotonic lines island by island, with the end of each island in polylines_rectilinear (the planner tells the
        // gaps at the border of two islands by it).
        let mut island_end: Vec<usize> = Vec::with_capacity(no_overlap_expolygons.len());
        //BBS: always use no overlap expolygons to avoid overflow in top surface
        for rectilinear_area in no_overlap_expolygons {
            rectilinear_surface.expolygon = rectilinear_area.clone();
            let island_begin = polylines_rectilinear.len();
            self.fill_surface_by_lines(&rectilinear_surface, &params2, &mut polylines_rectilinear);
            // The degenerate lines go here: the planner's indices would not fit the islands otherwise.
            let island = polylines_rectilinear.split_off(island_begin);
            polylines_rectilinear.extend(island.into_iter().filter(|pl| pl.is_valid()));
            island_end.push(polylines_rectilinear.len());
        }
        let unextruded_areas;
        let mut new_flow = params.flow;
        // calculate actual flow from spacing (which might have been adjusted by the infill
        // pattern generator)
        let mm3_per_mm = |flow: &Flow| flow.mm3_per_mm().unwrap_or_else(|error| std::panic::panic_any(error));
        let mut flow_mm3_per_mm = mm3_per_mm(&params.flow);
        let mut flow_width = params.flow.width();
        let height = params.flow.height() as f32;
        if !polylines_rectilinear.is_empty() {
            if !params.using_internal_flow {
                new_flow = params.flow.with_spacing_thrown(self.base.spacing);
                flow_mm3_per_mm = mm3_per_mm(&new_flow);
                flow_width = new_flow.width();
            }

            // 2. First the lines without gaps, to measure what they cover; step 4 builds the collection again where there are gaps.
            extrusion_entities_append_paths_with_wipe(
                &mut coll_nosort.entities,
                polylines_rectilinear.clone(),
                params.extrusion_role,
                flow_mm3_per_mm,
                flow_width as f32,
                height,
                self.gap_compensation_ratio,
            );
            let covered = union_ex_polygons(&polygons_covered_by_spacing(&coll_nosort.entities));
            unextruded_areas = diff_ex(no_overlap_expolygons.as_slice(), covered.as_slice());
        } else {
            unextruded_areas = no_overlap_expolygons.clone();
        }

        // 3. The gaps along the medial axis.
        let mut gap_polylines = ThickPolylines::new();
        let mut gapfill_areas = union_ex(unextruded_areas.as_slice());
        if !no_overlap_expolygons.is_empty() {
            gapfill_areas = intersection_ex(gapfill_areas.as_slice(), no_overlap_expolygons.as_slice());
        }
        if !gapfill_areas.is_empty() && params.density >= 1. {
            let min = 0.2 * new_flow.scaled_spacing() as f64 * (1. - INSET_OVERLAP_TOLERANCE);
            let max = 2. * new_flow.scaled_spacing() as f64;
            let gaps_ex = diff_ex(
                opening_ex(gapfill_areas.as_slice(), (min / 2.) as f32).as_slice(),
                offset2_ex(gapfill_areas.as_slice(), -((max / 2.) as f32), (max / 2. + CLIPPER_SAFETY_OFFSET as f64) as f32).as_slice(),
            );
            //BBS: sort the gap_ex to avoid mess travel
            let ordering_points: Vec<Point> = gaps_ex.iter().map(|ex| ex.contour.points[0]).collect();
            for i in chain_points(&ordering_points, None) {
                let mut ex = gaps_ex[i].clone();
                //BBS: Use DP simplify to avoid duplicated points and accelerate medial-axis calculation as well.
                ex.douglas_peucker((RESOLUTION / scaling_factor()) * 0.1);
                medial_axis(&ex, min, max, &mut gap_polylines);
            }

            if !gap_polylines.is_empty() && !is_bridge(params.extrusion_role) {
                // OrcaSlicer: filter out tiny gap fills (params.filter_out_gap_fill is 0: nothing sets it)
                gap_polylines.retain(|p| !(p.length() <= EPSILON / scaling_factor() || p.length() < 0.));
            } else {
                // No gap fill on a bridge.
                gap_polylines.clear();
            }
        }
        // 4. Where there are gaps, the collection is laid again in the planned order.
        if !gap_polylines.is_empty() {
            coll_nosort.entities.clear();
            let link_max = 3. * ((flow_width as f32 / scaling_factor() as f32) as Coord) as f64;
            let scan_angle = self.base._infill_direction(surface).0;
            let route = plan_monotonic_route(&polylines_rectilinear, &mut gap_polylines, link_max, scan_angle, &island_end);
            append_monotonic_route(
                &mut coll_nosort.entities,
                &route,
                &mut polylines_rectilinear,
                &gap_polylines,
                params.extrusion_role,
                flow_mm3_per_mm,
                flow_width as f32,
                height,
                ExtrusionRole::GapFill,
                &params.flow,
                self.gap_compensation_ratio,
            );
        }

        if !coll_nosort.entities.is_empty() {
            out.push(ExtrusionEntityType::Collection(Box::new(coll_nosort)));
        }
    }
}

impl FillLockedZag {
    /// FillRectilinear.cpp:3875-3892 `void FillLockedZag::get_skin_and_skeleton_area(ExPolygons & skin, ExPolygons &skeleton,
    /// const Surface &surface)`
    fn get_skin_and_skeleton_area(&self, surface: &Surface) -> (ExPolygons, ExPolygons) {
        let mut skin = intersection_ex(&surface.expolygon, self.lock_param.outlook.as_slice());
        let left = diff_ex(&surface.expolygon, self.lock_param.outlook.as_slice());
        // skin and skeleton areas are separeted by skin_depths_params
        let mut skeleton = ExPolygons::new();
        for (skin_depth, regions) in &self.lock_param.skin_depths_params {
            let exps = offset_ex(left.as_slice(), -skin_depth);
            let depth_region = union_safety_offset_ex(regions.as_slice());
            skeleton.extend(intersection_ex(exps.as_slice(), depth_region.as_slice()));
        }
        skeleton = union_safety_offset_ex(skeleton.as_slice());
        // skin = union_ex(skin, diff_ex(surface.expolygon, skeleton));
        skin.extend(diff_ex(&surface.expolygon, skeleton.as_slice()));
        (union_ex(skin.as_slice()), skeleton)
    }

    /// FillRectilinear.cpp:3894-3940 `Polylines FillLockedZag::generate_skeleton_pattern(FillParams params, Surface surface, const
    /// ExPolygons &skeleton)`
    fn generate_skeleton_pattern(&mut self, base: &Filler, mut params: FillParams, mut surface: Surface, skeleton: &ExPolygons) -> Vec<Polyline> {
        let origin_surface = surface.expolygon.clone();

        let mut pattern = Filler::new_from_type(self.skeleton_pattern);
        pattern.copy_fill_data(base);

        if self.skeleton_pattern != InfillPattern::CrossZag {
            params.horiz_move = 0.;
        }
        params.conformal = false;
        //union exps
        for (_, regions) in &mut self.lock_param.locked_depths_params {
            // get diff depths areas
            *regions = union_safety_offset_ex(regions.as_slice());
        }

        let mut out = Vec::new();
        for (density, regions) in &self.lock_param.skeleton_density_params {
            let exps = intersection_ex(union_safety_offset_ex(regions.as_slice()).as_slice(), skeleton.as_slice()); //remove extra areas
            //add offset
            let mut exps_offset = ExPolygons::new();
            for (lock_depth, depth_regions) in &self.lock_param.locked_depths_params {
                // get diff depths areas
                let res = intersection_ex(exps.as_slice(), depth_regions.as_slice());
                let res_offset = offset_ex(res.as_slice(), *lock_depth);
                exps_offset.extend(intersection_ex(res_offset.as_slice(), &origin_surface)); // remove extra areas
            }
            let exps_offset = union_safety_offset_ex(exps_offset.as_slice());
            params.density = *density as f64;
            // merge top bottom areas
            for exp in exps_offset {
                surface.expolygon = exp;
                out.extend(pattern.fill_surface(&surface, &params));
            }
        }
        out
    }

    /// FillRectilinear.cpp:3942-3967 `Polylines FillLockedZag::generate_skin_pattern(FillParams params, Surface surface, const
    /// ExPolygons &skin)`
    fn generate_skin_pattern(&self, base: &Filler, mut params: FillParams, mut surface: Surface, skin: &ExPolygons) -> Vec<Polyline> {
        let mut out = Vec::new();
        let mut pattern = Filler::new_from_type(self.skin_pattern);
        params.locked_zag = false;
        pattern.copy_fill_data(base);
        if self.skin_pattern != InfillPattern::CrossZag {
            params.horiz_move = 0.;
        }

        for (density, regions) in &self.lock_param.skin_density_params {
            let region_exp = union_safety_offset_ex(regions.as_slice());
            let exps = intersection_ex(region_exp.as_slice(), skin.as_slice());
            let exps = union_safety_offset_ex(exps.as_slice());

            params.density = *density as f64;
            for exp in exps {
                surface.expolygon = exp;
                out.extend(pattern.fill_surface(&surface, &params));
            }
        }
        out
    }

    /// FillRectilinear.cpp:3969-4004 `void FillLockedZag::fill_surface_locked_zag(const Surface *surface, const FillParams
    /// &params, std::vector<std::pair<Polylines, Flow>> &multi_width_polyline)`
    fn fill_surface_locked_zag(&mut self, base: &Filler, surface: &Surface, params: &FillParams) -> Vec<(Vec<Polyline>, Flow)> {
        let mut multi_width_polyline = Vec::new();
        // merge different part exps
        let (skin_areas, skeleton_areas) = self.get_skin_and_skeleton_area(surface);

        // this region outlook areas
        // generate skeleton for diff density
        let mut generate_for_different_flow = |flow_params: &[(Flow, ExPolygons)], polylines: &[Polyline]| {
            for (flow, regions) in flow_params {
                let region_exp = union_safety_offset_ex(regions.as_slice());
                multi_width_polyline.push((intersection_pl(polylines, region_exp.as_slice()), *flow));
            }
        };

        let skeleton_lines = self.generate_skeleton_pattern(base, params.clone(), surface.clone(), &skeleton_areas);
        // set skeleton flow
        generate_for_different_flow(&self.lock_param.skeleton_flow_params, &skeleton_lines);
        // skin exps
        let skin_lines = self.generate_skin_pattern(base, params.clone(), surface.clone(), &skin_areas);
        generate_for_different_flow(&self.lock_param.skin_flow_params, &skin_lines);
        multi_width_polyline
    }

    /// FillRectilinear.cpp:4006-4050 `void FillLockedZag::fill_surface_extrusion(const Surface *surface, const FillParams &params,
    /// ExtrusionEntitiesPtr &out)`. `base` holds the members of the base class.
    pub fn fill_surface_extrusion(&mut self, base: &Filler, surface: &Surface, params: &FillParams, out: &mut Vec<ExtrusionEntityType>) {
        let multi_width_polyline = self.fill_surface_locked_zag(base, surface, params);
        if multi_width_polyline.is_empty() {
            return;
        }
        // Save into layer.
        let mut eec = ExtrusionEntityCollection::new();
        // Only concentric fills are not sorted.
        eec.no_sort = base.no_sort();
        for (polylines, flow) in multi_width_polyline {
            // calculate actual flow from spacing (which might have been adjusted by the infill
            // pattern generator)
            let (flow_mm3_per_mm, flow_width) = actual_flow(&flow, params, base.base.spacing);
            extrusion_entities_append_paths(
                &mut eec.entities,
                polylines,
                params.extrusion_role,
                flow_mm3_per_mm,
                flow_width as f32,
                flow.height() as f32,
            );
        }
        if !params.can_reverse {
            eec.entities.iter_mut().for_each(set_reverse);
        }
        out.push(ExtrusionEntityType::Collection(Box::new(eec)));
    }
}
