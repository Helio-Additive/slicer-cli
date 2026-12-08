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
