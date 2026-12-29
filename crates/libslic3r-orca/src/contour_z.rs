//! OrcaSlicer's `ContourZ.cpp`: the top surfaces, the ironing and the walls of a layer follow the surface of the model (Z anti
//! aliasing), with `PrintObject::contour_z` (PrintObject.cpp) and the height the layers are cut at (PrintObjectSlice.cpp).

use libslic3r::extrusion_entity::{is_perimeter, ExtrusionEntityType, ExtrusionPath, ExtrusionRole};
use libslic3r::geometry::geometry::eigen;
use libslic3r::geometry::{Point, Polyline};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::print::Print;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::sla::indexed_mesh::IndexedMesh;
use libslic3r::{Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::f64::consts::PI;

type Vec3d = [f64; 3];

/// PrintObjectSlice.cpp:56-81 `compute_slice_z`: the smallest `zaa_min_z` of the regions whose layers follow the surface.
pub fn slice_z_offset(region_configs: &[DynamicPrintConfig]) -> Option<f64> {
    region_configs
        .iter()
        .filter(|config| config.boolean("zaa_enabled"))
        .map(|config| config.float("zaa_min_z"))
        .reduce(|z_offset, min_z| if min_z < z_offset { min_z } else { z_offset })
}

/// PrintObject.cpp:861-871 `PrintObject::need_z_contouring`
fn need_z_contouring(this: &PrintObject) -> bool {
    (0..this.num_printing_regions())
        .filter_map(|region_id| this.printing_region(region_id))
        .any(|region| region.config().engine_options.get().boolean("zaa_enabled"))
}

/// Print.cpp:3579-3590, the Z contouring of `Print::process()`
pub fn print_contour_z(print: &mut Print) -> Result<()> {
    for object_idx in 0..print.objects().len() {
        if !need_z_contouring(&print.objects()[object_idx]) {
            continue;
        }
        // PrintObject.cpp:873-917: the status lines of `PrintObject::contour_z`. The layers are done side by side, and each
        // tells how many are done.
        print.set_status(40, "Z contouring");
        print_object_contour_z(&mut print.objects_mut()[object_idx])?;
        let layers = print.objects()[object_idx].layers.len();
        for completed in 1..layers {
            let percent = (completed as f64 / layers as f64 * 100.0) as i32;
            print.set_status(40, &format!("Z contoured layer {completed}/{layers} ({percent}%)"));
        }
    }
    Ok(())
}

/// PrintObject.cpp:873-917 `PrintObject::contour_z`
fn print_object_contour_z(this: &mut PrintObject) -> Result<()> {
    let mesh = placed_mesh(this).ok_or_else(|| Error::Slicing("Z contouring: the object keeps no mesh".into()))?;

    // Contouring starting with layer second layer to avoid build plate collision
    let contoured = {
        let this = &*this;
        PrintObject::parallel_for(this.layers.len(), |layer_idx| {
            if layer_idx == 0 {
                return Ok(Vec::new());
            }
            make_contour_z(&this.layers[layer_idx], &mesh)
        })?
    };
    for (layer, regions) in this.layers.iter_mut().zip(contoured) {
        for (layerm, (perimeters, fills)) in layer.regions_mut().iter_mut().zip(regions) {
            if let Some(perimeters) = perimeters {
                layerm.perimeters.entities = perimeters;
            }
            if let Some(fills) = fills {
                layerm.fills.entities = fills;
            }
        }
    }
    Ok(())
}

/// PrintObject.cpp:882-895: the mesh of the object where its first instance stands, with the bottom of the object as the ground.
fn placed_mesh(this: &PrintObject) -> Option<IndexedMesh> {
    let (volumes, trafo_centered) = this.model_parts_and_trafo_centered()?;
    // `inst->get_transformation()`: without the scale that makes up for the filaments' shrinkage, which the layers have.
    let mut instance = trafo_centered;
    if let Some(rows) = &this.instance_trafo {
        for r in 0..3 {
            for c in 0..3 {
                instance[(r, c)] = rows[r * 3 + c];
            }
        }
        instance[(2, 3)] = rows[11];
    }
    let mut trans = instance;
    trans[(2, 3)] = 0.0;

    let mut its = indexed_triangle_set { vertices: Vec::new(), indices: Vec::new(), ..Default::default() };
    // Model.cpp:1632-1672 `ModelObject::min_z`
    let mut min_z = f64::MAX;
    for (mesh, matrix) in &volumes {
        let first_vertex = its.vertices.len() as i32;
        let m = eigen::transform_mul(&instance, matrix);
        let mut volume_min_z = f64::MAX;
        for vertex in mesh.vertices() {
            let v = eigen::Vec3d::new(vertex.x as f32 as f64, vertex.y as f32 as f64, vertex.z as f32 as f64);
            let z = crate::model::row_dot(&[m[(2, 0)], m[(2, 1)], m[(2, 2)]], &[v.x, v.y, v.z]);
            volume_min_z = if z < volume_min_z { z } else { volume_min_z };

            // Both `TriangleMesh::transform` store the vertices in single precision
            let in_object = eigen::transform_mul_vec(matrix, &v).map(|c| c as f32 as f64);
            its.vertices.push(eigen::transform_mul_vec(&trans, &in_object).map(|c| c as f32));
        }
        volume_min_z += m[(2, 3)];
        min_z = if volume_min_z < min_z { volume_min_z } else { min_z };

        for idx in 0..mesh.triangle_count() {
            let triangle = mesh.triangle_indices(idx);
            its.indices.push([0, 1, 2].map(|k| triangle[k] as i32 + first_vertex).into());
        }
    }

    let mut mesh = IndexedMesh::new(&its, false);
    mesh.set_ground_level_offset(-min_z);
    Some(mesh)
}

/// The contoured entities of the walls and of the fills of a region, nothing where they stay as they are.
type ContouredRegion = (Option<Vec<ExtrusionEntityType>>, Option<Vec<ExtrusionEntityType>>);

/// ContourZ.cpp:240-250 `Layer::make_contour_z`
fn make_contour_z(layer: &Layer, mesh: &IndexedMesh) -> Result<Vec<ContouredRegion>> {
    use ExtrusionRole::{ExternalPerimeter, Ironing, Mixed, Perimeter, TopSolidInfill};
    layer
        .regions()
        .iter()
        .map(|layerm| {
            let config = layerm.region().config().engine_options.get();
            if !config.boolean("zaa_enabled") {
                return Ok((None, None));
            }
            let contour = Contour {
                mesh,
                mesh_slice_z: layer.slice_z + mesh.ground_level(),
                height: layer.height,
                top_over_slice: layer.print_z - layer.slice_z,
                min_z: config.float("zaa_min_z"),
                minimize_perimeter_height_angle: config.float("zaa_minimize_perimeter_height"),
            };
            let mut fills = layerm.fills.entities.clone();
            contour.handle_extrusion_collection(&mut fills, &[TopSolidInfill, Ironing, Perimeter, ExternalPerimeter, Mixed])?;
            // The C++ keeps the walls of an island in a collection of their own, and asks for its role: `Mixed` when the first
            // paths of its loops differ, so a loop that starts with an overhang is contoured too when it is not alone.
            let mut perimeters = layerm.perimeter_island_collections();
            contour.handle_extrusion_collection(&mut perimeters.entities, &[Perimeter, ExternalPerimeter, Mixed])?;
            let perimeters = perimeters.entities.into_iter().flat_map(|entity| match entity {
                ExtrusionEntityType::Collection(island) => island.entities,
                wall => vec![wall],
            });
            Ok((Some(perimeters.collect()), Some(fills)))
        })
        .collect()
}

/// What `contour_extrusion_path` reads of the layer, the region and the mesh.
struct Contour<'m> {
    mesh: &'m IndexedMesh,
    mesh_slice_z: f64,
    height: f64,
    /// `layer->print_z - layer->slice_z`
    top_over_slice: f64,
    min_z: f64,
    minimize_perimeter_height_angle: f64,
}

impl Contour<'_> {
    /// ContourZ.cpp:230-238
    fn handle_extrusion_collection(&self, entities: &mut [ExtrusionEntityType], roles: &[ExtrusionRole]) -> Result<()> {
        for entity in entities {
            if roles.contains(&crate::g_code::entity_role(entity)) {
                self.contour_extrusion_entity(entity)?;
            }
        }
        Ok(())
    }

    /// ContourZ.cpp:183-228
    fn contour_extrusion_entity(&self, entity: &mut ExtrusionEntityType) -> Result<()> {
        match entity {
            ExtrusionEntityType::MultiPath(multipath) => multipath.paths.iter_mut().try_for_each(|path| self.contour_extrusion_path(path)),
            ExtrusionEntityType::Path(path) => self.contour_extrusion_path(path),
            ExtrusionEntityType::Loop(extrusion_loop) => extrusion_loop.paths.iter_mut().try_for_each(|path| self.contour_extrusion_path(path)),
            ExtrusionEntityType::Collection(collection) => {
                collection.entities.iter_mut().try_for_each(|entity| self.contour_extrusion_entity(entity))
            }
        }
    }

    /// ContourZ.cpp:40-158
    fn contour_extrusion_path(&self, path: &mut ExtrusionPath) -> Result<()> {
        use ExtrusionRole::{ExternalPerimeter, Ironing, Perimeter, TopSolidInfill};
        if ![TopSolidInfill, Ironing, ExternalPerimeter, Perimeter].contains(&path.role) {
            return Ok(());
        }
        let points = &path.polyline.points;
        let resolution_mm = 0.1;
        let mut contoured_points: Vec<Vec3d> = Vec::new();
        let mut was_contoured = false;

        for pair in points.windows(2) {
            let unscaled = |p: &Point| (p.x as f64 * scaling_factor(), p.y as f64 * scaling_factor());
            let (p1d, p2d) = (unscaled(&pair[0]), unscaled(&pair[1]));
            let delta = (p2d.0 - p1d.0, p2d.1 - p1d.1);
            let length_mm = (delta.0 * delta.0 + delta.1 * delta.1).sqrt();
            let num_segments = (length_mm / resolution_mm).ceil() as i32;
            if num_segments == 0 {
                continue;
            }

            for i in 0..num_segments + 1 {
                let x = p1d.0 + delta.0 * i as f64 / num_segments as f64;
                let y = p1d.1 + delta.1 * i as f64 / num_segments as f64;
                let d = self.height_at(path, x, y)?;
                if d.abs() > EPSILON {
                    was_contoured = true;
                }

                let new_point = [x, y, d];
                let count = contoured_points.len();
                if count >= 2 && i != 0 {
                    // Normally, if the new point is collinear with the last two points, we do not add
                    // it to the list of contoured points. Instead we update the last point to be the
                    // new point. This is to avoid creating a large number of very short segments.
                    //
                    // However, if the new point corresponds to a point in the original path (i == 0),
                    // even if it is collinear, we add it anyway. This is to avoid creating a degenerate
                    // polygon with only two points, which may cause issues in downstream code.
                    let dist = distance_to_infinite_squared(new_point, contoured_points[count - 2], contoured_points[count - 1]);
                    if dist < EPSILON * EPSILON {
                        contoured_points[count - 1] = new_point;
                        continue;
                    }
                }
                contoured_points.push(new_point);
            }
        }

        if !was_contoured {
            return Ok(());
        }

        let mut polyline = Polyline::new();
        for point in contoured_points {
            // `Point3(double, double, double)` rounds
            let [x, y, z] = point.map(|c| (c / scaling_factor()).round() as i64);
            polyline.append_point3(Point::new(x, y), z);
        }
        path.polyline = polyline;
        Ok(())
    }

    /// ContourZ.cpp:83-128: how far the path moves from the top of its layer at a point.
    fn height_at(&self, path: &ExtrusionPath, x: f64, y: f64) -> Result<f64> {
        let hit_up = self.mesh.query_ray_hit(&eigen::Vec3d::new(x, y, self.mesh_slice_z), &eigen::Vec3d::new(0.0, 0.0, 1.0));
        let mut d = hit_up.distance() - self.top_over_slice;

        let mut max_up = self.min_z;
        let mut min_down = -(self.height - self.min_z);
        let half_width = path.width as f32 as f64 / 2.0;
        if path.role == ExtrusionRole::Ironing {
            max_up = self.height;
            min_down = -(self.height + 0.1);
        }

        if is_perimeter(path.role) && hit_up.is_hit() {
            let normal = hit_up.normal();
            let slope_rad = slope_from_normal([normal.x, normal.y, normal.z]);
            let slope_degrees = slope_rad * 180.0 / PI;

            let angle = self.minimize_perimeter_height_angle;
            if d > min_down && angle > 0.0 && angle < slope_degrees {
                // `follow_slope_down`
                let adjustment = -half_width * slope_rad.sin();
                if adjustment > 0.0 {
                    return Err(Error::ProcessRuntime(libslic3r::exception::RuntimeError::new("ContourZ: got positive adjustment".to_owned())));
                }
                d += adjustment;
                if d < min_down {
                    d = min_down;
                }
            }
        }

        if d < -self.height || d > max_up + 0.03 {
            // this point is too far from the mesh edge, probably because this is not a top surface. Do not contour it.
            d = 0.0;
        }

        if d < min_down {
            d = min_down;
        } else if d > max_up {
            d = max_up;
        }

        if is_perimeter(path.role) && d > 0.0 {
            // do not increase height of perimeters as this may create an appearance of a seam
            d = 0.0;
        }
        Ok(d)
    }
}

/// ContourZ.cpp:30-38
fn slope_from_normal(normal: Vec3d) -> f64 {
    // Ensure the normal is normalized
    let [x, y, z] = normal;
    let squared = x * x + y * y + z * z;
    let z = if squared > 0.0 { z / squared.sqrt() } else { z };

    // Compute angle between normal and z-axis
    z.abs().acos()
}

/// Line.hpp:91-107 `line_alg::distance_to_infinite_squared` of a `Linef3`
fn distance_to_infinite_squared(point: Vec3d, a: Vec3d, b: Vec3d) -> f64 {
    let sub = |p: Vec3d, q: Vec3d| [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
    let dot = |p: Vec3d, q: Vec3d| p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
    let (v, va) = (sub(b, a), sub(point, a));
    let l2 = dot(v, v);
    if l2 == 0.0 {
        return dot(va, va);
    }
    let t = dot(va, v) / l2;
    let off = sub(v.map(|c| t * c), va);
    dot(off, off)
}
