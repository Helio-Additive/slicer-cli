//! PrintObject.cpp 2794-2846, 4232-4423 and 1928-1943: the steps of `prepare_infill` between `process_external_surfaces` and
//! `bridge_over_infill`.

use super::{flow, printing_region_config, surfaces_to_expolygons, surfaces_to_polygons, throw_if_canceled, PrintObject};
use crate::clipper::JoinType;
use crate::clipper_calls::{
    diff, diff_ex, diff_ex_safety, expand, intersection, intersection_ex, offset_ex, to_polygons, union_ex_polygons, ApplySafetyOffset,
    CLIPPER_SAFETY_OFFSET,
};
use crate::clipper_utils::cpp::{Intersection, Opening};
use crate::flow::FlowRole;
use crate::layer::Layer;
use crate::libslic3r::EPSILON;
use crate::region_config::{EnsureVerticalThicknessLevel, PrintRegionConfig};
use crate::surface::SurfaceType;
use crate::surface_collection::SurfaceCollection;
use crate::Result;

/// PrintObject.cpp:4232-4423 `void PrintObject::discover_horizontal_shells()`
pub(super) fn discover_horizontal_shells(this: &mut PrintObject) -> Result<()> {
    for region_id in 0..this.num_printing_regions() {
        let region_config = printing_region_config(this, region_id).clone();
        // If ensure_vertical_shell_thickness, then the rest has already been performed by discover_vertical_shells().
        if region_config.ensure_vertical_shell_thickness != EnsureVerticalThicknessLevel::Disabled {
            continue;
        }
        for i in 0..this.layers.len() {
            for surface_type in [SurfaceType::Top, SurfaceType::Bottom, SurfaceType::BottomBridge] {
                throw_if_canceled(this)?;
                horizontal_shells_of_type(this, region_id, i, surface_type, &region_config)?;
            }
        }
    }
    Ok(())
}

/// The body of the loop over the surface types of `discover_horizontal_shells`, PrintObject.cpp:4254-4409.
fn horizontal_shells_of_type(
    this: &mut PrintObject,
    region_id: usize,
    i: usize,
    surface_type: SurfaceType,
    region_config: &PrintRegionConfig,
) -> Result<()> {
    let is_top = surface_type == SurfaceType::Top;
    let mode = &this.print_config.multi_nozzle_diameter_mode_config;
    let filament = region_config.solid_infill_filament as u32;
    let (num_solid_layers, shell_thickness) = if is_top {
        mode.effective_top_shell_parameters(region_config.top_solid_layers as i32, region_config.top_solid_min_thickness, filament)
    } else {
        mode.effective_bottom_shell_parameters(region_config.bottom_solid_layers as i32, region_config.bottom_solid_min_thickness, filament)
    };
    if num_solid_layers == 0 {
        return Ok(());
    }
    let hollow = region_config.fill_density == 0.; // sparse_infill_density.value == 0
    let print_z = this.layers[i].print_z;
    let bottom_z = this.layers[i].bottom_z();
    // Find slices of current type for current layer.
    // Use slices instead of fill_surfaces, because they also include the perimeter area,
    // which needs to be propagated in shells; we need to grow slices like we did for
    // fill_surfaces though. Using both ungrown slices and grown fill_surfaces will
    // not work in some situations, as there won't be any grown region in the perimeter
    // area (this was seen in a model where the top layer had one extra perimeter, thus
    // its fill_surfaces were thinner than the lower layer's infill), however it's the best
    // solution so far. Growing the external slices by EXTERNAL_INFILL_MARGIN will put
    // too much solid infill inside nearly-vertical slopes.

    // Surfaces including the area of perimeters. Everything, that is visible from the top / bottom
    // (not covered by a layer above / below).
    // This does not contain the areas covered by perimeters!
    let layerm = &this.layers[i].regions()[region_id];
    let mut solid = surfaces_to_polygons(layerm.slices.surfaces.iter().filter(|s| s.surface_type == surface_type));
    // Infill areas (slices without the perimeters).
    solid.extend(surfaces_to_polygons(layerm.fill_surfaces.surfaces.iter().filter(|s| s.surface_type == surface_type)));
    if solid.is_empty() {
        return Ok(());
    }
    let solid_infill_width = flow(&this.layers[i], region_id, FlowRole::SolidInfill)?.scaled_width();

    // Scatter top / bottom regions to other layers. Scattering process is inherently serial, it is difficult to parallelize without locking.
    let i = i as i64;
    let mut next = if is_top { i - 1 } else { i + 1 };
    loop {
        let n = next;
        let goes_on = if is_top {
            n >= 0 && (i - n < num_solid_layers as i64 || print_z - this.layers[n as usize].print_z < shell_thickness - EPSILON)
        } else {
            n < this.layers.len() as i64
                && (n - i < num_solid_layers as i64 || this.layers[n as usize].bottom_z() - bottom_z < shell_thickness - EPSILON)
        };
        if !goes_on {
            return Ok(());
        }
        next = if is_top { n - 1 } else { n + 1 };

        // Reference to the lower layer of a TOP surface, or an upper layer of a BOTTOM surface.
        let n = n as usize;
        let neighbor_layerm = &this.layers[n].regions()[region_id];

        // find intersection between neighbor and current layer's surfaces
        // intersections have contours and holes
        // we update $solid so that we limit the next neighbor layer to the areas that were
        // found on this one - in other words, solid shells on one layer (for a given external surface)
        // are always a subset of the shells found on the previous shell layer
        // this approach allows for DWIM in hollow sloping vases, where we want bottom
        // shells to be generated in the base but not in the walls (where there are many
        // narrow bottom surfaces): reassigning $solid will consider the 'shadow' of the
        // upper perimeter as an obstacle and shell will not be propagated to more upper layers
        //FIXME How does it work for stInternalBRIDGE? This is set for sparse infill. Likely this does not work.
        let mut new_internal_solid;
        {
            let internal = surfaces_to_polygons(
                neighbor_layerm
                    .fill_surfaces
                    .surfaces
                    .iter()
                    .filter(|s| matches!(s.surface_type, SurfaceType::Internal | SurfaceType::InternalSolid)),
            );
            new_internal_solid = solid.as_slice().intersection(internal.as_slice(), ApplySafetyOffset::Yes);
        }
        if new_internal_solid.is_empty() {
            // No internal solid needed on this layer. In order to decide whether to continue
            // searching on the next neighbor (thus enforcing the configured number of solid
            // layers, use different strategies according to configured infill density:
            // `sparse_infill_density.value == 0 || ensure_vertical_shell_thickness.value == evtDisabled`, and only a region with
            // evtDisabled gets here.

            // If user expects the object to be void (for example a hollow sloping vase),
            // don't continue the search. In this case, we only generate the external solid
            // shell if the object would otherwise show a hole (gap between perimeters of
            // the two layers), and internal solid shells are a subset of the shells found
            // on each previous layer.
            return Ok(());
        }

        if hollow {
            // if we're printing a hollow object we discard any solid shell thinner
            // than a perimeter width, since it's probably just crossing a sloping wall
            // and it's not wanted in a hollow print even if it would make sense when
            // obeying the solid shell count option strictly (DWIM!)
            let margin = flow(&this.layers[n], region_id, FlowRole::ExternalPerimeter)?.scaled_width() as f32;
            let too_narrow = diff(
                new_internal_solid.as_slice(),
                new_internal_solid.as_slice().opening((margin, margin + CLIPPER_SAFETY_OFFSET), JoinType::jtMiter, 5.).as_slice(),
            );
            // Trim the regularized region by the original region.
            if !too_narrow.is_empty() {
                solid = diff(new_internal_solid.as_slice(), too_narrow.as_slice());
                new_internal_solid = solid.clone();
            }
        }

        // make sure the new internal solid is wide enough, as it might get collapsed
        // when spacing is added in Fill.pm
        {
            //FIXME Vojtech: Disable this and you will be sorry.
            let margin = 3f32 * solid_infill_width as f32; // require at least this size
            // we use a higher miterLimit here to handle areas with acute angles
            // in those cases, the default miterLimit would cut the corner and we'd
            // get a triangle in $too_narrow; if we grow it below then the shell
            // would have a different shape from the external surface and we'd still
            // have the same angle, so the next shell would be grown even more and so on.
            let too_narrow = diff(
                new_internal_solid.as_slice(),
                new_internal_solid.as_slice().opening((margin, margin + CLIPPER_SAFETY_OFFSET), JoinType::jtMiter, 5.).as_slice(),
            );
            if !too_narrow.is_empty() {
                // grow the collapsing parts and add the extra area to  the neighbor layer
                // as well as to our original surfaces so that we support this
                // additional area in the next shell too
                // make sure our grown surfaces don't exceed the fill area
                let internal = surfaces_to_polygons(
                    this.layers[n].regions()[region_id].fill_surfaces.surfaces.iter().filter(|s| s.is_internal() && !s.is_bridge()),
                );
                // Discard bridges as they are grown for anchoring and we can't
                // remove such anchors. (This may happen when a bridge is being
                // anchored onto a wall where little space remains after the bridge
                // is grown, and that little space is an internal solid shell so
                // it triggers this too_narrow logic.)
                new_internal_solid.extend(intersection(expand(too_narrow.as_slice(), margin).as_slice(), internal.as_slice()));
            }
        }

        // internal-solid are the union of the existing internal-solid surfaces
        // and new ones
        let neighbor_layerm = &mut this.layers[n].regions_mut()[region_id];
        let mut backup = std::mem::take(&mut neighbor_layerm.fill_surfaces);
        new_internal_solid.extend(surfaces_to_polygons(backup.filter_by_type(SurfaceType::InternalSolid)));
        let internal_solid = union_ex_polygons(&new_internal_solid);
        // subtract intersections from layer surfaces to get resulting internal surfaces
        let mut polygons_internal = to_polygons(&internal_solid);
        // assign new internal-solid surfaces to layer
        neighbor_layerm.fill_surfaces.set(internal_solid, SurfaceType::InternalSolid);
        let internal = diff_ex_safety(backup.filter_by_type(SurfaceType::Internal).as_slice(), polygons_internal.as_slice());
        // assign resulting internal surfaces to layer
        polygons_internal.extend(to_polygons(&internal));
        neighbor_layerm.fill_surfaces.append(internal, SurfaceType::Internal);
        // assign top and bottom surfaces to layer
        backup.keep_types(&[SurfaceType::Top, SurfaceType::Bottom, SurfaceType::BottomBridge]);
        for group in backup.group() {
            neighbor_layerm.fill_surfaces.append_expolygons_templ(
                diff_ex(group.as_slice(), polygons_internal.as_slice()),
                // Use an existing surface as a template, it carries the bridge angle etc.
                group[0],
            );
        }
    }
}

/// PrintObject.cpp:2786-2792 `bool PrintObject::has_interlocking_beam() const`
pub(super) fn has_interlocking_beam(this: &PrintObject) -> bool {
    (0..this.num_printing_regions()).any(|region_id| printing_region_config(this, region_id).interlocking_beam)
}

/// PrintObject.cpp:2794-2846 `void PrintObject::discover_shell_for_perimeters()`. The C++ runs the layers in parallel; each one
/// reads its own `fill_expolygons` and writes the `fill_surfaces` of the layer below, so running them in order gives the same.
pub(super) fn discover_shell_for_perimeters(layers: &mut [Layer], num_regions: usize) -> Result<()> {
    for idx_layer in 1..layers.len() {
        let (lower_layers, layer) = layers.split_at_mut(idx_layer);
        let (lower_layer, layer) = (&mut lower_layers[idx_layer - 1], &layer[0]);

        let mut infill_areas = Vec::new();
        let mut max_line_width = 0f32;
        for region_id in 0..num_regions {
            let extflow = flow(layer, region_id, FlowRole::ExternalPerimeter)?;
            infill_areas.extend(layer.regions()[region_id].fill_expolygons.iter().cloned());
            max_line_width = max_line_width.max(0.5 * (extflow.scaled_width() + extflow.scaled_spacing()) as f32);
        }
        let infill_areas = union_ex_polygons(&to_polygons(&infill_areas));
        let perimeter_areas = offset_ex(diff_ex(layer.lslices.as_slice(), infill_areas.as_slice()).as_slice(), max_line_width);

        for region_id in 0..num_regions {
            let lower_layerm = &mut lower_layer.regions_mut()[region_id];

            let mut new_perimeter_solid = intersection_ex(perimeter_areas.as_slice(), lower_layerm.fill_expolygons.as_slice());
            new_perimeter_solid.retain(|expoly| !is_narrow_expolygon(expoly, 3. * max_line_width));
            if new_perimeter_solid.is_empty() {
                continue;
            }

            let of_type = |ty| surfaces_to_expolygons(lower_layerm.fill_surfaces.filter_by_type(ty));
            let old_internal = of_type(SurfaceType::Internal);
            let old_internal_void = of_type(SurfaceType::InternalVoid);
            let old_internal_solid = of_type(SurfaceType::InternalSolid);
            let bottom_area = of_type(SurfaceType::Bottom);

            lower_layerm.fill_surfaces.remove_types(&[SurfaceType::Internal, SurfaceType::InternalVoid, SurfaceType::InternalSolid]);

            // `union_ex(const ExPolygons &subject, const ExPolygons &subject2)`
            let mut solid = to_polygons(&old_internal_solid);
            solid.extend(to_polygons(&new_perimeter_solid));
            let new_internal_solid = diff_ex(union_ex_polygons(&solid).as_slice(), bottom_area.as_slice());
            let new_internal = diff_ex(old_internal.as_slice(), new_perimeter_solid.as_slice());
            let new_internal_void = diff_ex(old_internal_void.as_slice(), new_perimeter_solid.as_slice());
            lower_layerm.fill_surfaces.append(new_internal, SurfaceType::Internal);
            lower_layerm.fill_surfaces.append(new_internal_void, SurfaceType::InternalVoid);
            lower_layerm.fill_surfaces.append(new_internal_solid, SurfaceType::InternalSolid);
        }
    }
    Ok(())
}

/// ExPolygon.cpp `bool is_narrow_expolygon(const ExPolygon &expolygon, float max_width, float min_area, float remain_area_ratio_thres)`
/// with its default arguments
fn is_narrow_expolygon(expolygon: &crate::geometry::ExPolygon, max_width: f32) -> bool {
    let unit = 1.0 / crate::libslic3r::scaling_factor();
    crate::ex_polygon::is_narrow_expolygon(expolygon, max_width as f64, unit * unit, 0.1)
}

/// The slices `detect_surfaces_type` keeps for [`reset_slice_surfaces`] (PrintObject.cpp:2077-2082).
pub(super) fn slice_surfaces_copy(this: &PrintObject) -> Option<Vec<Vec<SurfaceCollection>>> {
    (0..this.num_printing_regions()).any(|region_id| infill_instead_top_bottom_surfaces(this, region_id)).then(|| {
        this.layers.iter().map(|layer| layer.regions().iter().map(|layerm| layerm.slices.clone()).collect()).collect()
    })
}

fn infill_instead_top_bottom_surfaces(this: &PrintObject, region_id: usize) -> bool {
    let config = printing_region_config(this, region_id);
    config.infill_instead_top_bottom_surfaces && config.fill_pattern == crate::print_config::InfillPattern::LockedZag
}

/// PrintObject.cpp:1928-1943 `void PrintObject::reset_slice_surfaces(const std::vector<std::vector<SurfaceCollection>> &)`
pub(super) fn reset_slice_surfaces(this: &mut PrintObject, slice_surfaces_cpy: Option<Vec<Vec<SurfaceCollection>>>) {
    // reset infill surface and slice data back
    let Some(mut slice_surfaces_cpy) = slice_surfaces_cpy else { return };
    for region_id in 0..this.num_printing_regions() {
        if !infill_instead_top_bottom_surfaces(this, region_id) {
            continue;
        }
        for (layer, copy) in this.layers.iter_mut().zip(&mut slice_surfaces_cpy) {
            let layerm = &mut layer.regions_mut()[region_id];
            layerm.slices = std::mem::take(&mut copy[region_id]);
            let mut exps = Vec::new();
            layerm.fill_surfaces.keep_type_collect_exps(SurfaceType::Internal, &mut exps);
            layerm.fill_surfaces.append(exps, SurfaceType::Top);
        }
    }
}
