//! `references/OrcaSlicer/src/libslic3r/LayOnFace.cpp` and `.hpp`: the faces an object can be laid on, and the turn that lays
//! it there. Only OrcaSlicer has the file; its command line's `--ground-*` and the app's "Lay on Face" tool use it.
use eigen_min::core::dot::{dot3, norm3, normalized3};
use libcxx_sort::libcxx_sort;
use libslic3r::geometry::Vec3d as PointVec3d;
use libslic3r::geometry::convex_hull_3d;
use libslic3r::geometry::geometry::eigen::{self, AngleAxisd, Matrix3d, Quaterniond};
use libslic3r::geometry::geometry::{scale_transform, Transform3d, Transformation, Vec3d};
use libslic3r::libslic3r::EPSILON;
use libslic3r::model::{ModelMesh, ModelObject, ModelVolumeType};
use libslic3r::triangle_mesh::{its_face_neighbors, its_face_normals};

/// LayOnFace.hpp:12-19
#[derive(Debug, Clone)]
pub struct LayOnFacePlane {
    /// Outward unit normal, object coordinates.
    pub normal: Vec3d,
    /// Centroid of the outline, object coordinates; on the face's mean plane.
    pub center: Vec3d,
    /// mm², instance coordinates.
    pub area: f32,
    /// Convex outline in the plane frame, where the face is horizontal.
    pub outline: Vec<Vec3d>,
    /// Rotation from instance coordinates to the plane frame.
    pub to_plane_frame: Transform3d,
}

fn v3(v: &Vec3d) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// Point.cpp:38-55 `transform(const Pointf3s &, const Transform3d &)`
fn transform(points: &[Vec3d], t: &Transform3d) -> Vec<Vec3d> {
    let affine: [[f64; 4]; 3] = std::array::from_fn(|r| std::array::from_fn(|c| t[(r, c)]));
    let src: Vec<[f64; 3]> = points.iter().map(v3).collect();
    eigen_min::geometry::homogeneous::transform_mul_colwise_homogeneous(&affine, &src).into_iter().map(|d| Vec3d::new(d[0], d[1], d[2])).collect()
}

/// `inst_matrix.matrix().block(0, 0, 3, 3).inverse().transpose()`: the block has a dynamic size, so Eigen inverts it with a
/// partially pivoted LU.
fn normal_matrix(inst_matrix: &Transform3d) -> Matrix3d {
    eigen::block3_inverse_partial_piv_lu(&eigen::linear(inst_matrix)).transpose()
}

/// LayOnFace.cpp:21-162
pub fn lay_on_face_planes(object: &ModelObject, inst_matrix: &Transform3d) -> Vec<LayOnFacePlane> {
    // An object can only rest on its convex hull, so candidate faces are taken from the hull of all model parts.
    let mut ch = ModelMesh::default();
    for vol in &object.volumes {
        if vol.type_() != ModelVolumeType::ModelPart {
            continue;
        }
        // The C++ makes a volume's hull with the volume; the loaders here may leave it out.
        let mut vol_ch = match vol.get_convex_hull_shared_ptr() {
            Some(hull) => (**hull).clone(),
            None => vol.mesh().convex_hull_3d(),
        };
        vol_ch.transform(&vol.matrix(), false);
        ch.merge(&vol_ch);
    }
    let ch = ch.convex_hull_3d();
    let mut planes: Vec<LayOnFacePlane> = Vec::new();

    // Constants used for discarding too small polygons.
    const MINIMAL_AREA: f32 = 5.; // in square mm (world coordinates)
    const MINIMAL_SIDE: f32 = 1.; // mm
    const MINIMAL_ANGLE: f32 = 1.; // degree

    // All the facets, with the points of facets sharing the same normal appended, in the mesh coordinate system.
    let num_of_facets = ch.facets_count();
    let face_normals = its_face_normals(&ch.its);
    let face_neighbors = its_face_neighbors(&ch.its);
    let mut facet_queue: Vec<usize> = Vec::with_capacity(num_of_facets);
    let mut facet_visited = vec![false; num_of_facets];
    let mut facet_idx = 0;
    loop {
        // Find next unvisited triangle:
        while facet_idx < num_of_facets && facet_visited[facet_idx] {
            facet_idx += 1;
        }
        if facet_idx == num_of_facets {
            break; // Everything was visited already
        }
        facet_queue.push(facet_idx);
        facet_visited[facet_idx] = true;
        let normal = face_normals[facet_idx];
        let mut verts: Vec<Vec3d> = Vec::new();
        while let Some(facet_idx) = facet_queue.pop() {
            let this_normal = &face_normals[facet_idx];
            if (0..3).all(|k| f64::from((this_normal[k] - normal[k]).abs()) < 0.001) {
                let face = ch.its.indices[facet_idx];
                verts.extend((0..3).map(|j| ch.its.vertices[face[j] as usize].cast::<f64>()));
                facet_visited[facet_idx] = true;
                for j in 0..3 {
                    let neighbor_idx = face_neighbors[facet_idx][j];
                    if neighbor_idx >= 0 && !facet_visited[neighbor_idx as usize] {
                        facet_queue.push(neighbor_idx as usize);
                    }
                }
            }
        }
        // All the points in world coordinates, so that the areas, angles and distances make real sense.
        let verts = transform(&verts, inst_matrix);

        // A just very small triangle is removed to speed up further calculations (it would be rejected later anyway):
        let short = |a: usize, b: usize| norm3(&v3(&(verts[a] - verts[b]))) < f64::from(MINIMAL_SIDE);
        if verts.len() == 3 && (short(0, 1) || short(0, 2) || short(1, 2)) {
            continue;
        }
        planes.push(LayOnFacePlane {
            normal: normal.cast::<f64>(),
            center: Vec3d::zeros(),
            area: 0.,
            outline: verts,
            to_plane_frame: Transform3d::identity(),
        });
    }

    // The transformation of the normal vector from mesh to instance coordinates.
    let normal_matrix = normal_matrix(inst_matrix);

    // All the polygons, with the points transformed into the xy plane to process them:
    let mut polygon_id = 0;
    while polygon_id < planes.len() {
        let plane = &mut planes[polygon_id];
        // transform the normal according to the instance matrix:
        let normal_transformed = eigen::mat3_mul_vec(&normal_matrix, &plane.normal);

        // We are going to rotate about z and y to flatten the plane
        let m = eigen::transform_from_linear(&Quaterniond::set_from_two_vectors(&normal_transformed, &Vec3d::new(0., 0., 1.)).to_rotation_matrix());
        plane.to_plane_frame = m;
        let mut polygon = transform(&plane.outline, &m);

        // The inner points are removed with Geometry::convex_hull, which works in fixed point representation: the polygon is
        // rescaled to avoid overflows.
        let extent = |k: usize| {
            let (lo, hi) = polygon.iter().fold((f64::MAX, -f64::MAX), |(lo, hi), p| (lo.min(p[k]), hi.max(p[k])));
            hi - lo
        };
        let (by_x, by_y) = (1. / extent(0), 1. / extent(1));
        let sf = (if by_y < by_x { by_y } else { by_x }) as f32; // std::min
        let tr = scale_transform(&Vec3d::new(f64::from(sf), f64::from(sf), 1.));
        polygon = transform(&polygon, &tr);
        polygon = convex_hull_3d(polygon.iter().map(|p| PointVec3d::new(p.x, p.y, p.z)).collect()).iter().map(|p| Vec3d::new(p.x(), p.y(), p.z())).collect();
        polygon = transform(&polygon, &eigen::transform_inverse(&tr));

        // Calculate area of the polygons and discard ones that are too small
        let next_of = |i: usize| if i + 1 < polygon.len() { i + 1 } else { 0 };
        let mut area = 0_f32;
        for i in 0..polygon.len() {
            // Shoelace formula
            let (a, b) = (&polygon[i], &polygon[next_of(i)]);
            area = (f64::from(area) + a.x.mul_add(b.y, -(b.x * a.y))) as f32;
        }
        area = 0.5_f32 * area.abs();
        plane.area = area;

        // We also check the inner angles and discard polygons with angles smaller than the following threshold
        let discard = area < MINIMAL_AREA || {
            let angle_threshold = (f64::from(MINIMAL_ANGLE) * std::f64::consts::PI / 180.0).cos();
            (0..polygon.len()).any(|i| {
                let prec = &polygon[if i == 0 { polygon.len() - 1 } else { i - 1 }];
                let curr = &polygon[i];
                let next = &polygon[next_of(i)];
                dot3(&normalized3(&v3(&(prec - curr))), &normalized3(&v3(&(next - curr)))) > angle_threshold
            })
        };
        if discard {
            planes.swap_remove(polygon_id);
            continue;
        }

        let sum = polygon.iter().fold(Vec3d::zeros(), |sum, p| sum + p);
        let centroid = sum / polygon.len() as f64;
        plane.center = eigen::transform_mul_vec(&eigen::transform_inverse(inst_matrix), &eigen::transform_mul_vec(&eigen::transform_inverse(&m), &centroid));
        plane.outline = polygon;
        polygon_id += 1;
    }

    // std::sort(planes.rbegin(), planes.rend(), a.area < b.area)
    let mut order: Vec<usize> = (0..planes.len()).rev().collect();
    libcxx_sort(&mut order, |&a, &b| planes[a].area < planes[b].area);
    order.into_iter().rev().map(|i| planes[i].clone()).collect()
}

/// LayOnFace.cpp:164-175 `find_largest_plane`
pub fn find_largest_plane(planes: &[LayOnFacePlane]) -> Option<usize> {
    // The plane frame maps the instance normal to +Z, so the normal's z in instance coordinates is element (2, 2).
    let downward = |plane: &LayOnFacePlane| -plane.to_plane_frame[(2, 2)];
    // Areas are floats from rounded geometry, so faces within 0.1% count as equal.
    let mut best: Option<usize> = None;
    for (i, plane) in planes.iter().enumerate() {
        if f64::from(plane.area) < f64::from(planes[0].area) * (1. - 1e-3) {
            break;
        }
        if best.is_none_or(|best| downward(plane) > downward(&planes[best])) {
            best = Some(i);
        }
    }
    best
}

/// LayOnFace.cpp:177-188 `find_plane_by_normal`
pub fn find_plane_by_normal(planes: &[LayOnFacePlane], direction: &Vec3d) -> Option<usize> {
    let dir = normalized3(&v3(direction));
    let mut best = None;
    let mut best_dot = -2.;
    for (i, plane) in planes.iter().enumerate() {
        let dot = dot3(&v3(&plane.normal), &dir);
        if dot > best_dot {
            best_dot = dot;
            best = Some(i);
        }
    }
    best
}

/// LayOnFace.cpp:190-223 `find_plane_at_point`
pub fn find_plane_at_point(planes: &[LayOnFacePlane], instance_matrix_no_offset: &Transform3d, point: &Vec3d, tolerance: f64) -> Option<usize> {
    let instance_point = eigen::transform_mul_vec(instance_matrix_no_offset, point);
    planes.iter().position(|plane| {
        let outline = &plane.outline;
        if outline.is_empty() {
            return false;
        }
        let p = eigen::transform_mul_vec(&plane.to_plane_frame, &instance_point);
        // Facets with slightly different normals are merged into one face, so the outline is not exactly flat.
        let z = outline.iter().fold(0., |sum, v| sum + v.z) / outline.len() as f64;
        if (p.z - z).abs() > tolerance {
            return false;
        }
        // The outline is convex: the point is inside when it is not on both sides of its edges.
        let (mut left, mut right) = (false, false);
        for (j, a) in outline.iter().enumerate() {
            let b = &outline[(j + 1) % outline.len()];
            let edge = (b.x - a.x, b.y - a.y);
            let len = (edge.0 * edge.0 + edge.1 * edge.1).sqrt();
            if len < EPSILON {
                continue;
            }
            let to = (p.x - a.x, p.y - a.y);
            // cross2: v1.x() * v2.y() - v1.y() * v2.x()
            let side = edge.0.mul_add(to.1, -(edge.1 * to.0)) / len;
            left |= side > tolerance;
            right |= side < -tolerance;
        }
        !(left && right)
    })
}

/// LayOnFace.cpp:225-241 `lay_on_face_rotation`
pub fn lay_on_face_rotation(normal: &Vec3d, instance_matrix_no_offset: &Transform3d) -> Transform3d {
    // Normal in instance coordinates: a normal transforms by the inverse transpose. One coefficient at a time, as Eigen
    // evaluates a small product whose left side has a dynamic size.
    let m = normal_matrix(instance_matrix_no_offset);
    let tnormal = normalized3(&std::array::from_fn(|row| (m[(row, 0)] * normal.x + m[(row, 1)] * normal.y) + m[(row, 2)] * normal.z));
    let down = [-0., -0., -1.];

    // A face already pointing straight up needs a half turn, and every horizontal axis does that equally well. It is turned
    // over about X, which keeps the footprint the object already had.
    if dot3(&tnormal, &down) < -1. + 1e-9 {
        return eigen::transform_from_linear(&AngleAxisd::new(std::f64::consts::PI, Vec3d::new(1., 0., 0.)).to_rotation_matrix());
    }
    let turn = Quaterniond::set_from_two_vectors(&Vec3d::new(tnormal[0], tnormal[1], tnormal[2]), &Vec3d::new(down[0], down[1], down[2]));
    eigen::transform_from_linear(&turn.to_rotation_matrix())
}

/// LayOnFace.cpp:243-253 `lay_on_face`
pub fn lay_on_face(object: &mut ModelObject, instance_idx: usize, normal: &Vec3d) {
    let instance = &mut object.instances[instance_idx];
    let trafo = *instance.get_transformation();
    // Same rotation as Selection::flattening_rotate(), which the gizmo uses.
    let rotation = lay_on_face_rotation(normal, &trafo.get_matrix_no_offset());
    let mut turned = Transformation::new();
    turned.set_matrix(eigen::transform_mul(&eigen::transform_mul(&trafo.get_offset_matrix(), &rotation), &trafo.get_matrix_no_offset()));
    instance.set_transformation(&turned);
    // This instance only: ensure_on_bed() skips instances without auto_drop and measures the first instance.
    let z = object.instance_bounding_box(instance_idx, false).min.z;
    object.translate_instance(instance_idx, &Vec3d::new(0., 0., -z));
}
