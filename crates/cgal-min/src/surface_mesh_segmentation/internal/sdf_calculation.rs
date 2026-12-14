//! CGAL 5.4 Surface_mesh_segmentation/internal/SDF_calculation.h, as far as ported: the robust
//! average of the ray distances of one face. Open: the class's ray casting through the AABB tree
//! (`calculate_sdf_values`, `calculate_sdf_value_of_facet`, `calculate_sdf_value_of_point`) and its
//! Vogel disk samples (`sin` and `cos` of one argument, which clang folds into `__sincos_stret`).

/// SDF_calculation.h 31, `CGAL_NUMBER_OF_MAD`
pub const CGAL_NUMBER_OF_MAD: f64 = 1.5;

/// `std::pair<double, double>::operator<`
fn pair_less(a: &(f64, f64), b: &(f64, f64)) -> bool {
    a.0 < b.0 || (!(b.0 < a.0) && a.1 < b.1)
}

/// SDF_calculation.h 523-578, `SDF_calculation::remove_outliers_and_calculate_sdf_value(
/// ray_distances)`: the (distance, weight) pairs' median distance (libc++'s `nth_element` on the
/// pairs; for an even count the mean with the largest pair below it), the median absolute
/// deviation likewise, then the weighted mean of the distances within 1.5 deviations, or the
/// median when none is
pub fn remove_outliers_and_calculate_sdf_value(ray_distances: &mut Vec<(f64, f64)>) -> f64 {
    let accepted_ray_count = ray_distances.len();
    if accepted_ray_count == 0 {
        return 0.0;
    } else if accepted_ray_count == 1 {
        return ray_distances[0].0;
    }

    // Calculate median sdf
    let half_ray_count = accepted_ray_count / 2;
    crate::libcxx_nth_element::libcxx_nth_element(ray_distances, 0, half_ray_count, accepted_ray_count, &mut pair_less);
    let mut median_sdf = ray_distances[half_ray_count].0;
    if accepted_ray_count % 2 == 0 {
        // std::max_element(begin, begin + half): the first of the largest pairs
        let mut largest = 0usize;
        for k in 1..half_ray_count {
            if pair_less(&ray_distances[largest], &ray_distances[k]) {
                largest = k;
            }
        }
        median_sdf += ray_distances[largest].0;
        median_sdf /= 2.0;
    }

    // Calculate median absolute deviation
    let mut absolute_deviation: Vec<f64> = ray_distances.iter().map(|it| (it.0 - median_sdf).abs()).collect();
    crate::libcxx_nth_element::libcxx_nth_element(&mut absolute_deviation, 0, half_ray_count, accepted_ray_count, &mut |a: &f64, b: &f64| a < b);
    let mut median_deviation = absolute_deviation[half_ray_count];
    if accepted_ray_count % 2 == 0 {
        let mut largest = 0usize;
        for k in 1..half_ray_count {
            if absolute_deviation[largest] < absolute_deviation[k] {
                largest = k;
            }
        }
        median_deviation += absolute_deviation[largest];
        median_deviation /= 2.0;
    }

    // Calculate sdf, accept rays if ray_dist - median < (median_deviation * Factor)
    let mut total_weights = 0.0f64;
    let mut total_distance = 0.0f64;
    for it in ray_distances.iter() {
        if (it.0 - median_sdf).abs() > median_deviation * CGAL_NUMBER_OF_MAD {
            continue;
        }
        total_distance = it.0.mul_add(it.1, total_distance); // total_distance += first * second: fused
        total_weights += it.1;
    }
    if total_distance == 0.0 {
        median_sdf // no ray is accepted, return median.
    } else {
        total_distance / total_weights
    }
}

use crate::exact_predicates_inexact_constructions_kernel::collinear_3;
use crate::kernel::function_objects::{cross_product, vector};
use crate::surface_mesh::{Point_3, SM_Face_index, Surface_mesh, Vector_3};

/// CGAL/Cartesian/function_objects.h, `Construct_scaled_vector_3(v, c)`
#[inline]
fn scale_functor(v: &Vector_3, c: f64) -> Vector_3 {
    [c * v[0], c * v[1], c * v[2]]
}

/// CGAL/Cartesian/function_objects.h, `Construct_sum_of_vectors_3(v, w)`
#[inline]
fn sum_functor(v: &Vector_3, w: &Vector_3) -> Vector_3 {
    [v[0] + w[0], v[1] + w[1], v[2] + w[2]]
}

/// CGAL/Cartesian/Vector_3.h 246, `VectorC3::squared_length()`:
/// `square(x()) + square(y()) + square(z())`, three products and two sums (the squares are calls,
/// nothing is fused)
#[inline]
fn squared_length(v: &Vector_3) -> f64 {
    v[0] * v[0] + v[1] * v[1] + v[2] * v[2]
}

/// CGAL/Cartesian/function_objects.h 1879-1908, `Construct_base_vector_3(h, 1)` of the plane with
/// the normal `(a, b, c)`: a vector of the plane, the smallest coordinate of the normal ignored
fn construct_base_vector_3_1(h: &Vector_3) -> Vector_3 {
    if h[0] == 0.0 {
        return [1.0, 0.0, 0.0]; // parallel to x-axis
    }
    if h[1] == 0.0 {
        return [0.0, 1.0, 0.0]; // parallel to y-axis
    }
    if h[2] == 0.0 {
        return [0.0, 0.0, 1.0]; // parallel to z-axis
    }
    let (a, b, c) = (h[0].abs(), h[1].abs(), h[2].abs());
    if a <= b && a <= c {
        return [0.0, -h[2], h[1]];
    }
    if b <= a && b <= c {
        return [-h[2], 0.0, h[0]];
    }
    [-h[1], h[0], 0.0]
}

/// SDF_calculation.h 273-354, `SDF_calculation::calculate_sdf_value_of_point(center, normal, skip,
/// visitor, cone_angle, accept_if_acute, disk_samples)` with `use_diagonal` (what `sdf_values`
/// constructs the class with, Surface_mesh_segmentation.h 253-255): the cone of segments around
/// `normal` with its apex at `center`, one per disk sample, each as long as the tree's diagonal;
/// the distances of the accepted ones go through `remove_outliers_and_calculate_sdf_value`.
/// `cast` is `cast_and_return_minimum(segment, skip, accept_if_acute)` on the class's tree, given
/// the segment's source and target: (is_intersected, intersection_is_acute, min_distance,
/// closest_id). The arm without `use_diagonal` (`ray_casting`, 327-337) is not ported.
pub fn calculate_sdf_value_of_point<Id>(
    center: &Point_3,
    normal: &Vector_3,
    cast: &mut dyn FnMut(&Point_3, &Point_3, bool) -> (bool, bool, f64, Id),
    visitor: &mut dyn FnMut(Id, f64),
    mut cone_angle: f64,
    accept_if_acute: bool,
    disk_samples: &[(f64, f64, f64)],
    max_diagonal: f64,
) -> Option<f64> {
    use super::disk_samplers::CGAL_PI;
    if cone_angle < 0.0 || cone_angle > CGAL_PI {
        // CGAL_warning_msg(false, "Cone angle is clamped between [0, CGAL_PI].")
        cone_angle = CGAL_PI.min(0.0f64.max(cone_angle));
    }

    // Plane plane(center, normal): a, b, c are the normal's coordinates
    let v1 = construct_base_vector_3_1(normal); // plane.base1()
    let v2 = cross_product(normal, &v1); // plane.base2(): cp(co(h), base1)
    let v1 = scale_functor(&v1, 1.0 / squared_length(&v1).sqrt());
    let v2 = scale_functor(&v2, 1.0 / squared_length(&v2).sqrt());

    let mut ray_distances: Vec<(f64, f64)> = Vec::with_capacity(disk_samples.len());

    let normal_multiplier = (cone_angle / 2.0).cos();
    let disk_multiplier = (cone_angle / 2.0).sin();

    let scaled_normal = scale_functor(normal, normal_multiplier);

    for sample_it in disk_samples.iter() {
        let disk_vector = sum_functor(&scale_functor(&v1, disk_multiplier * sample_it.0), &scale_functor(&v2, disk_multiplier * sample_it.1));
        let ray_direction = sum_functor(&scaled_normal, &disk_vector);

        // use_diagonal
        let max_distance = max_diagonal / squared_length(&ray_direction).sqrt();
        let scaled_direction = scale_functor(&ray_direction, max_distance);
        let target_vector = sum_functor(&vector(&[0.0, 0.0, 0.0], center), &scaled_direction);
        let target_point: Point_3 = target_vector; // translated_point_functor(Point(ORIGIN), target_vector)
        // Segment segment(center, target_point); a degenerate one is only warned about

        let (_is_intersected, intersection_is_acute, min_distance, closest_id) = cast(center, &target_point, accept_if_acute);

        if !intersection_is_acute {
            continue;
        }

        visitor(closest_id, min_distance);

        ray_distances.push((min_distance, sample_it.2));
    }

    if ray_distances.is_empty() {
        return None;
    }

    Some(remove_outliers_and_calculate_sdf_value(&mut ray_distances))
}

/// SDF_calculation.h 372-394, `SDF_calculation::calculate_sdf_value_of_facet(facet, cone_angle,
/// accept_if_acute, disk_samples)`: the cone at the facet's centroid around its inward unit
/// normal; no value for a collinear facet or a normal that is not a number. `cast` is given the
/// segment and `accept_if_acute` and skips `facet` itself (`SkipPrimitiveFunctor(facet)`); the
/// visitor is `FirstIntersectionVisitor`, which does nothing.
pub fn calculate_sdf_value_of_facet(
    mesh: &Surface_mesh,
    facet: SM_Face_index,
    cast: &mut dyn FnMut(&Point_3, &Point_3, bool) -> (bool, bool, f64, SM_Face_index),
    cone_angle: f64,
    accept_if_acute: bool,
    disk_samples: &[(f64, f64, f64)],
    max_diagonal: f64,
) -> Option<f64> {
    let p1 = mesh.point(mesh.target(mesh.halfedge(facet)));
    let p2 = mesh.point(mesh.target(mesh.next(mesh.halfedge(facet))));
    let p3 = mesh.point(mesh.target(mesh.prev(mesh.halfedge(facet))));
    // centroid_functor(p1, p2, p3): kernel_ftC3.h 133-141, centroidC3
    let center: Point_3 = [(p1[0] + p2[0] + p3[0]) / 3.0, (p1[1] + p2[1] + p3[1]) / 3.0, (p1[2] + p2[2] + p3[2]) / 3.0];
    if collinear_3(&p1, &p2, &p3) {
        return None;
    }
    // normal_functor(p2, p1, p3): cross_product(p1 - p2, p3 - p2)
    let normal = cross_product(&vector(&p2, &p1), &vector(&p2, &p3));
    let normal = scale_functor(&normal, 1.0 / squared_length(&normal).sqrt());
    if normal[0] != normal[0] || normal[1] != normal[1] || normal[2] != normal[2] {
        return None;
    }
    let mut visitor = |_closest: SM_Face_index, _distance: f64| {};
    calculate_sdf_value_of_point(&center, &normal, cast, &mut visitor, cone_angle, accept_if_acute, disk_samples, max_diagonal)
}

/// SDF_calculation.h 63-125, `class SDF_calculation`: the tree over the mesh's faces and the
/// length of its box's diagonal. (The mesh and its point map are arguments of the members that
/// read them, as with `aabb_tree::Tree`.)
#[derive(Debug, Clone)]
pub struct SDF_calculation {
    pub tree: crate::aabb_tree::Tree,
    pub max_diagonal: f64,
    pub use_diagonal: bool,
}

impl SDF_calculation {
    /// SDF_calculation.h 134-179, `SDF_calculation(mesh, vertex_point_map, build_kd_tree = false,
    /// use_diagonal = true, traits)`: the tree of the faces that are not collinear, built; with
    /// `build_kd_tree` the search tree of the distance queries too; with `use_diagonal` the
    /// distance between the two corners of the tree's box (kernel_ftC3.h 299-303,
    /// `squared_distanceC3`, then `std::sqrt`). Without `use_diagonal` the pin leaves
    /// `max_diagonal` uninitialised and never reads it: 0 here.
    pub fn new(mesh: &Surface_mesh, build_kd_tree: bool, use_diagonal: bool) -> Self {
        let mut tree = crate::aabb_tree::Tree::default();
        for it in mesh.faces() {
            let mut h = mesh.halfedge(it);
            let a = mesh.point(mesh.target(h));
            h = mesh.next(h);
            let b = mesh.point(mesh.target(h));
            h = mesh.next(h);
            let c = mesh.point(mesh.target(h));
            let test = collinear_3(&a, &b, &c);
            if !test {
                tree.insert(std::iter::once(it));
            }
        }
        // if (!build_kd_tree) tree.do_not_accelerate_distance_queries();
        tree.build(mesh);
        if build_kd_tree {
            tree.accelerate_distance_queries(mesh);
        }

        let mut max_diagonal = 0.0;
        if use_diagonal {
            let bbox = tree.bbox(mesh);
            let (dx, dy, dz) = (bbox[0] - bbox[3], bbox[1] - bbox[4], bbox[2] - bbox[5]);
            max_diagonal = (dx * dx + dy * dy + dz * dz).sqrt();
        }
        SDF_calculation { tree, max_diagonal, use_diagonal }
    }
}
