//! PrintObject.cpp:627-811 `PrintObject::prepare_infill()`.

use super::bridge_over_infill::bridge_over_infill;
use super::detect_surfaces_type::detect_surfaces_type;
use super::discover_vertical_shells::vertical_shell_of_layer;
use crate::connected_bodies::connected_bodies;
use crate::infill_pattern::{is_octree_infill_pattern, CenterOfSurfacePattern, InfillPattern};
use crate::layer_region::{prepare_fill_surfaces, process_external_surfaces};
use crate::pellet_wall_ribs::generate_wall_ribs;
use crate::print_config::{is_bbl_printer, nozzle_diameter_for_filament};
use libslic3r::geometry::{BoundingBox, ExPolygon};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::{PrintObject, PrintObjectStep};
use libslic3r::stage_dump::pp_typed;
use libslic3r::triangle_mesh::{indexed_triangle_set, its_is_splittable, TriangleMesh, Vec3f, Vec3i};
use libslic3r::Result;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::print_object::{combine_infill, discover_horizontal_shells, discover_vertical_shells, printing_region_config, throw_if_canceled};

pub fn prepare_infill(this: &mut PrintObject) -> Result<()> {
    if this.is_step_done(PrintObjectStep::PrepareInfill) {
        return Ok(());
    }

    if this.typed_slices {
        // To improve robustness of detect_surfaces_type() when reslicing (working with typed slices), see GH issue #7442.
        for layer in &mut this.layers {
            layer.restore_untyped_slices_no_extra_perimeters();
        }
        throw_if_canceled(this)?;
    }

    // This will assign a type (top/bottom/internal) to $layerm->slices.
    // Then the classifcation of $layerm->slices is transfered onto
    // the $layerm->fill_surfaces by clipping $layerm->fill_surfaces
    // by the cummulative area of the previous $layerm->fill_surfaces.
    detect_surfaces_type(this)?;
    throw_if_canceled(this)?;
    pp_typed("a_detect", &this.layers);

    // Decide what surfaces are to be filled.
    // Here the stTop / stBottomBridge / stBottom infill is turned to just stInternal if zero top / bottom infill layers are configured.
    // Also tiny stInternal surfaces are turned to stInternalSolid.
    for layer in &mut this.layers {
        for region in layer.regions_mut() {
            prepare_fill_surfaces(region);
        }
    }
    throw_if_canceled(this)?;
    pp_typed("b_prepfill", &this.layers);

    // Add solid fills to ensure the shell vertical thickness.
    discover_vertical_shells(this, vertical_shell_of_layer)?;
    throw_if_canceled(this)?;
    pp_typed("c_vshell", &this.layers);

    // Detect, which fill surfaces are near external layers.
    // They will be split in internal and internal-solid surfaces.
    // Orca: Brought this function call before the process_external_surfaces, to allow bridges over holes to expand more than
    // one perimeter. Example of this is the bridge over the benchy lettering.
    discover_horizontal_shells(this)?;
    throw_if_canceled(this)?;
    pp_typed("e_hshell", &this.layers);

    // this will detect bridges and reverse bridges
    // and rearrange top/bottom/internal surfaces
    // It produces enlarged overlapping bridging areas.
    process_external_surfaces_of_object(this)?;
    throw_if_canceled(this)?;
    pp_typed("d_external", &this.layers);

    // `clip_fill_surfaces()` returns at once: `PrintObject::infill_only_where_needed` is false and nothing sets it.
    pp_typed("f_clip", &this.layers);

    separate_bodies(this)?;

    // the following step needs to be done before combination because it may need
    // to remove only half of the combined infill
    bridge_over_infill(this)?;
    throw_if_canceled(this)?;
    pp_typed("g_bridge", &this.layers);

    // combine fill surfaces to honor the "infill every N layers" option
    combine_infill(this, max_combined_height)?;
    throw_if_canceled(this)?;
    pp_typed("h_combine", &this.layers);

    // Pellet printers (GingerSlicer): plans the wall ribs and cuts their room out of the infill.
    generate_wall_ribs(this)?;
    throw_if_canceled(this)?;

    this.set_step_done(PrintObjectStep::PrepareInfill);
    Ok(())
}

/// PrintObject.cpp:2423-2504 `PrintObject::process_external_surfaces()`. The areas it collects under the layers with voids
/// (`surfaces_covered`) are not read by `LayerRegion::process_external_surfaces()`.
fn process_external_surfaces_of_object(this: &mut PrintObject) -> Result<()> {
    for region_id in 0..this.num_printing_regions() {
        this.parallel_for_layers(|_, layer| {
            let height = layer.height;
            let trafo_x_axis = layer.object_trafo_x_axis;
            process_external_surfaces(&mut layer.regions_mut()[region_id], height, trafo_x_axis)
        })?;
        throw_if_canceled(this)?;
    }
    Ok(())
}

/// PrintObject.cpp:740-785. Orca: precompute the object's 3D connected bodies for separated infills / per-model
/// centering. Two islands belong to the same body when their slices overlap on adjacent
/// layers; islands that only overlap in top-down projection but never touch (e.g. interleaved
/// chain links) stay separate, matching "split to objects". Each layer island then records
/// the full bounding box of its body, so its infill is centered on that body as if it were
/// sliced alone.
fn separate_bodies(this: &mut PrintObject) -> Result<()> {
    let mut needs_separated_components = (0..this.num_printing_regions()).any(|i| {
        let rc = printing_region_config(this, i);
        rc.boolean("separated_infills")
            || CenterOfSurfacePattern::from_int(rc.int("center_of_surface_pattern")) == CenterOfSurfacePattern::EachModel
            || (rc.float("sparse_infill_density") > 0. && is_octree_infill_pattern(InfillPattern::from_int(rc.int("sparse_infill_pattern"))))
    });
    // Orca: Fast path: the feature only changes anything when the object is made of more than one
    // connected body. Detect that cheaply the same way as "Split to objects" — more than one
    // model part, or a single part whose mesh is splittable.
    if needs_separated_components {
        let volumes = this.occlusion_volumes.as_ref().map_or(&[][..], |(volumes, _)| volumes.as_slice());
        let mut parts = volumes.iter().filter(|(_, _, is_negative)| !is_negative);
        needs_separated_components = match (parts.next(), parts.next()) {
            (None, _) => false,
            (Some((mesh, _, _)), None) => its_is_splittable(&mesh_of(mesh)),
            _ => true,
        };
    }
    this.separated_body_bboxes.clear();
    for layer in &mut this.layers {
        layer.lslices_separated_component_ids.clear();
    }
    if needs_separated_components {
        let (ids, bodies) = {
            let islands: Vec<&[ExPolygon]> = this.layers.iter().map(|layer| layer.lslices.as_slice()).collect();
            connected_bodies(&islands)
        };
        throw_if_canceled(this)?;
        // Orca: Merge the bounding boxes of the islands of each body.
        this.separated_body_bboxes = vec![BoundingBox::default(); bodies];
        for (layer, ids) in this.layers.iter_mut().zip(ids) {
            // PrintObjectSlice.cpp:957-960: the boxes the slicing keeps beside the islands.
            layer.lslices_bboxes = layer.lslices.iter().map(|expoly| BoundingBox::from_points(&expoly.contour.points)).collect();
            for (bbox, &id) in layer.lslices_bboxes.iter().zip(&ids) {
                this.separated_body_bboxes[id].merge(bbox);
            }
            layer.lslices_separated_component_ids = ids;
        }
    }
    Ok(())
}

fn mesh_of(mesh: &TriangleMesh) -> indexed_triangle_set {
    indexed_triangle_set {
        indices: (0..mesh.triangle_count()).map(|i| mesh.triangle_indices(i)).map(|t| Vec3i::new(t[0] as i32, t[1] as i32, t[2] as i32)).collect(),
        vertices: mesh.vertices().iter().map(|v| Vec3f::new(v.x as f32, v.y as f32, v.z as f32)).collect(),
        ..Default::default()
    }
}

/// PrintObject.cpp:4983-4985: the nozzle of the sparse infill or the solid infill, whichever is the smaller.
fn max_combined_height(this: &PrintObject, region: &DynamicPrintConfig) -> f64 {
    let print_config = this.print_config.engine_options.get();
    let nozzle_of = |key: &str| nozzle_diameter_for_filament(print_config, region.int(key), is_bbl_printer(print_config));
    nozzle_of("sparse_infill_filament_id").min(nozzle_of("internal_solid_filament_id"))
}
