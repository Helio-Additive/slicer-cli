//! PrintObject.cpp:1114-1260: the octrees of the adaptive cubic and support cubic infill, one for each line spacing the
//! regions of the object fill with and, when the object has several connected bodies, one for each body.

use crate::fill_adaptive::{adaptive_fill_line_spacing, make_cubes_properties};
use crate::fill_concentric::ex_polygon_contains;
use crate::infill_pattern::InfillPattern;
use libslic3r::fill::fill_adaptive::{build_octree_of_cubes, transform_to_world_eigen, Octrees, RegionOctrees};
use libslic3r::geometry::aabb_tree::{IndexedTriangleSet, Vec3};
use libslic3r::geometry::Point;
use libslic3r::layer::Layer;
use libslic3r::print_object::{overhangs_in_octree_frame, PrintObject};
use libslic3r::surface::Surface;
use libslic3r::triangle_mesh::{indexed_triangle_set, its_merge, its_split, Vec3f, Vec3i};
use libslic3r::{Coord, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::SCALING_FACTOR;
use libslic3r_snapmaker::print_object::{printing_region_config, throw_if_canceled};

/// PrintObject.cpp:1114-1131. Orca: Separated body of the island containing a point of a layer, else of the island outline
/// nearest within 1 mm.
fn separated_body_at(layer: &Layer, point: &Point) -> Option<usize> {
    let mut body = None;
    let mut best = 1. / SCALING_FACTOR;
    for (i, &component_id) in layer.lslices_separated_component_ids.iter().enumerate().take(layer.lslices.len()) {
        if !(best > 0.) {
            break;
        }
        let mut bbox = layer.lslices_bboxes[i].clone();
        bbox.offset((best as Coord) as f64);
        if !bbox.contains_point(point) {
            continue;
        }
        let dist = if ex_polygon_contains(&layer.lslices[i], point) {
            0.
        } else {
            let projection = layer.lslices[i].point_projection(point);
            let (dx, dy) = ((projection.x - point.x) as f64, (projection.y - point.y) as f64);
            (dx * dx + dy * dy).sqrt()
        };
        if dist < best {
            best = dist;
            body = Some(component_id);
        }
    }
    body
}

/// PrintObject.cpp:1133-1167. Orca: The object mesh in the octree frame split by separated body. Each connected component
/// goes to the body most of its sampled triangles lie on, sampled a layer height inside the solid at the layer nearest to
/// them.
fn split_mesh_by_body(object: &PrintObject, mesh: &IndexedTriangleSet, num_bodies: usize) -> Vec<indexed_triangle_set> {
    let to_object = transform_to_world_eigen().to_rotation_matrix();
    let inset = object.config.engine_options.get().float("layer_height");
    let mesh = indexed_triangle_set {
        indices: mesh.triangles.iter().map(|t| Vec3i::new(t[0] as i32, t[1] as i32, t[2] as i32)).collect(),
        vertices: mesh.vertices.iter().map(|v| Vec3f::new(v.x as f32, v.y as f32, v.z as f32)).collect(),
        ..Default::default()
    };
    let mut bodies: Vec<indexed_triangle_set> = vec![Default::default(); num_bodies];
    let layers = object.layers();
    for component in its_split(&mesh) {
        let mut votes = vec![0usize; num_bodies];
        let step = 1.max(component.indices.len() / 8);
        for tri in component.indices.iter().step_by(step) {
            let vertex = |i: usize| {
                let v = &component.vertices[tri[i] as usize];
                [v.x as f64, v.y as f64, v.z as f64]
            };
            let (a, b, d) = (vertex(0), vertex(1), vertex(2));
            let sub = |p: [f64; 3], q: [f64; 3]| [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
            let (u, v) = (sub(b, a), sub(d, a));
            let normal = [
                u[1].mul_add(v[2], -(u[2] * v[1])),
                u[2].mul_add(v[0], -(u[0] * v[2])),
                u[0].mul_add(v[1], -(u[1] * v[0])),
            ];
            let area2 = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
            let inward = |i: usize| if area2 > 0. { normal[i] * (inset / area2) } else { 0. };
            let inside = [0, 1, 2].map(|i| (a[i] + b[i] + d[i]) / 3. - inward(i));
            let c = [0, 1, 2].map(|r: usize| to_object[r][0] * inside[0] + to_object[r][1] * inside[1] + to_object[r][2] * inside[2]);
            let mut lo = layers.partition_point(|layer| layer.slice_z < c[2]);
            if lo == layers.len() || (lo > 0 && c[2] - layers[lo - 1].slice_z < layers[lo].slice_z - c[2]) {
                lo -= 1;
            }
            let point = Point::new((c[0] / SCALING_FACTOR) as Coord, (c[1] / SCALING_FACTOR) as Coord);
            if let Some(body) = separated_body_at(&layers[lo], &point) {
                votes[body] += 1;
            }
        }
        // `std::max_element`: the first of the largest.
        let best = (0..num_bodies).rev().max_by_key(|&body| votes[body]).expect("several bodies");
        if votes[best] > 0 {
            its_merge(&mut bodies[best], &component);
        }
    }
    bodies
}

/// PrintObject.cpp:1169-1260 `FillAdaptive::RegionOctrees PrintObject::prepare_adaptive_infill_data(const
/// std::vector<std::pair<const Surface *, const Layer *>> &surfaces_w_layer) const`
pub fn prepare_adaptive_infill_data(this: &PrintObject, surfaces_w_layer: &[(&Surface, &Layer)]) -> Result<RegionOctrees> {
    // Orca: Each region fills with the octrees of its own line spacing, shared by the regions of equal spacing.
    let line_spacing = adaptive_fill_line_spacing(this);
    let mut spacings: Vec<(f64, bool)> = Vec::new(); // Line spacing, support cubic.
    let mut octrees = RegionOctrees { sets: Vec::new(), region_set: vec![None; line_spacing.len()] };
    for (region_id, &line_spacing) in line_spacing.iter().enumerate() {
        if line_spacing > 0. {
            let is_support_cubic =
                InfillPattern::from_int(printing_region_config(this, region_id).int("sparse_infill_pattern")) == InfillPattern::SupportCubic;
            let spacing = (line_spacing, is_support_cubic);
            let set = spacings.iter().position(|s| *s == spacing).unwrap_or(spacings.len());
            octrees.region_set[region_id] = Some(set);
            if set == spacings.len() {
                spacings.push(spacing);
            }
        }
    }
    if spacings.is_empty() || this.layers().is_empty() {
        return Ok(RegionOctrees::default());
    }
    octrees.sets.resize_with(spacings.len(), Octrees::default);

    // Rotate mesh and build octree on it with axis-aligned (standart base) cubes.
    let Some((mesh, to_octree)) = this.mesh_in_octree_frame() else { return Ok(RegionOctrees::default()) };

    // Triangulate internal bridging surfaces.
    let overhangs =
        PrintObject::parallel_for(surfaces_w_layer.len(), |surface_idx| {
            throw_if_canceled(this)?;
            let (surface, layer) = surfaces_w_layer[surface_idx];
            Ok(overhangs_in_octree_frame(&to_octree, &surface.expolygon, layer.bottom_z() as f32))
        })?;

    // Orca: Each body gets the octree it has when sliced on its own, from its own triangles, for each line spacing
    // its regions fill with. Body num_bodies stands for the whole object, which serves an object of a single body
    // and the surfaces of bodies that have no octree of their own.
    let num_bodies = this.separated_body_bboxes.len();
    let mut to_build: Vec<(usize, usize)> = Vec::new(); // Set, body.
    let mut body_meshes: Vec<IndexedTriangleSet> = Vec::new();
    let mut body_overhangs: Vec<Vec<Vec3>> = vec![Vec::new(); num_bodies];
    if num_bodies > 1 {
        body_meshes = split_mesh_by_body(this, &mesh, num_bodies)
            .iter()
            .map(|body| {
                IndexedTriangleSet::new(
                    body.vertices.iter().map(|v| Vec3::new(v.x as f64, v.y as f64, v.z as f64)).collect(),
                    body.indices.iter().map(|t| [t[0] as usize, t[1] as usize, t[2] as usize]).collect(),
                )
            })
            .collect();
        for ((surface, layer), overhangs) in surfaces_w_layer.iter().zip(&overhangs) {
            if let Some(body) = separated_body_at(layer, &surface.expolygon.contour.points[0]) {
                body_overhangs[body].extend_from_slice(overhangs);
            }
        }
        let mut fills = vec![vec![false; num_bodies + 1]; spacings.len()];
        for layer in this.layers() {
            for (layerm, set) in layer.regions().iter().zip(&octrees.region_set) {
                let Some(set) = *set else { continue };
                for surface in &layerm.fill_surfaces.surfaces {
                    let body = separated_body_at(layer, &surface.expolygon.contour.points[0]).filter(|&body| !body_meshes[body].triangles.is_empty());
                    fills[set][body.unwrap_or(num_bodies)] = true;
                }
            }
        }
        for (set, fills) in fills.iter().enumerate() {
            octrees.sets[set].bodies.resize_with(num_bodies, || None);
            to_build.extend((0..=num_bodies).filter(|&body| fills[body]).map(|body| (set, body)));
        }
    } else {
        to_build.extend((0..spacings.len()).map(|set| (set, num_bodies)));
    }

    // and gather them.
    let overhangs: Vec<Vec3> = overhangs.into_iter().flatten().collect();

    let built = PrintObject::parallel_for(to_build.len(), |i| {
        throw_if_canceled(this)?;
        let (set, body) = to_build[i];
        let (mesh, overhangs) = if body == num_bodies { (&mesh, &overhangs) } else { (&body_meshes[body], &body_overhangs[body]) };
        let (line_spacing, support_overhangs_only) = spacings[set];
        Ok(build_octree_of_cubes(mesh, overhangs, line_spacing, support_overhangs_only, make_cubes_properties))
    })?;
    for ((set, body), octree) in to_build.into_iter().zip(built) {
        *(if body == num_bodies { &mut octrees.sets[set].object } else { &mut octrees.sets[set].bodies[body] }) = Some(octree);
    }
    Ok(octrees)
}
