//! CGAL 5.4 Surface_mesh_segmentation/internal/Disk_samplers.h: points in the unit disk with
//! weights, from which SDF_calculation builds its ray directions (`Vogel_disk_sampling` without
//! uniform weights is its default). Each sample is `(R * cos(Q), R * sin(Q), weight)`.
//!
//! FIDELITY-NOTE: clang folds the `cos(Q)` and `sin(Q)` of one argument into `__sincos_stret` on
//! macOS; Rust calls `cos` and `sin` separately. tests/disk_samplers_native_parity.rs compares them
//! over every sample of 1 to 150 points: equal for both Vogel samplings (the SDF default) and the
//! polar one; the concentric mapping has a few samples one ulp off (the folded sincos differs from
//! separate calls on some angles), so `concentric_disk_sampling` is not exact.

/// Disk_samplers.h 30, `CGAL_ANGLE_ST_DEV_DIVIDER`
pub const CGAL_ANGLE_ST_DEV_DIVIDER: f64 = 3.0;
/// CGAL/number_type_basic.h `CGAL_PI`
pub const CGAL_PI: f64 = 3.14159265358979323846;

/// Disk_samplers.h 64-106, `Vogel_disk_sampling<Tuple, uniform>::operator()(number_of_points, out)`:
/// the golden-angle spiral; with `uniform` the radius is the square root of the fraction and the
/// weight Gaussian, otherwise the radius is the fraction (`custom_power` 1) and the weight 1
pub fn vogel_disk_sampling(uniform: bool, number_of_points: usize, out: &mut Vec<(f64, f64, f64)>) {
    let golden_ratio = 3.0 - 5.0f64.sqrt();
    if uniform {
        for i in 0..number_of_points {
            let q = i as f64 * golden_ratio * CGAL_PI;
            let r = (i as f64 / number_of_points as f64).sqrt();
            let s = r / CGAL_ANGLE_ST_DEV_DIVIDER;
            let weight = (-0.5 * (s * s)).exp();
            out.push((r * q.cos(), r * q.sin(), weight));
        }
    } else {
        let custom_power = 1.0f64; // it determines how much sampling is biased to center
        for i in 0..number_of_points {
            let q = i as f64 * golden_ratio * CGAL_PI;
            let r = (i as f64 / number_of_points as f64).powf(custom_power);
            out.push((r * q.cos(), r * q.sin(), 1.0));
        }
    }
}

/// Disk_samplers.h 128-170, `Polar_disk_sampling<Tuple>::operator()(number_of_points, out)`: a
/// polar grid of floor(sqrt(n))^2 points (`pow(x, 2)` is `x * x`: LLVM rewrites it so)
pub fn polar_disk_sampling(number_of_points: usize, out: &mut Vec<(f64, f64, f64)>) {
    let number_of_points_sqrt = (number_of_points as f64).sqrt() as usize;
    for i in 1..=number_of_points_sqrt {
        for j in 1..=number_of_points_sqrt {
            let w1 = i as f64 / number_of_points_sqrt as f64;
            let w2 = j as f64 / number_of_points_sqrt as f64;
            let r = w1;
            let q = 2.0 * w2 * CGAL_PI;
            let s = r / CGAL_ANGLE_ST_DEV_DIVIDER;
            let weight = (-0.5 * (s * s)).exp();
            out.push((r * q.cos(), r * q.sin(), weight));
        }
    }
}

/// Disk_samplers.h 195-255, `Concentric_disk_sampling<Tuple>::operator()(number_of_points, out)`:
/// Shirley's concentric mapping of a floor(sqrt(n))^2 square grid
pub fn concentric_disk_sampling(number_of_points: usize, out: &mut Vec<(f64, f64, f64)>) {
    let number_of_points_sqrt = (number_of_points as f64).sqrt() as usize;
    let fraction = if number_of_points_sqrt == 1 { 0.0 } else { 2.0 / (number_of_points_sqrt as f64 - 1.0) };
    for i in 0..number_of_points_sqrt {
        for j in 0..number_of_points_sqrt {
            // -1 + i * fraction: fused
            let w1 = (i as f64).mul_add(fraction, -1.0);
            let w2 = (j as f64).mul_add(fraction, -1.0);
            let (r, mut q);
            if w1 == 0.0 && w2 == 0.0 {
                r = 0.0;
                q = 0.0;
            } else if w1 > -w2 {
                if w1 > w2 {
                    r = w1;
                    q = w2 / w1;
                } else {
                    r = w2;
                    q = 2.0 - w1 / w2;
                }
            } else if w1 < w2 {
                r = -w1;
                q = 4.0 + w2 / w1;
            } else {
                r = -w2;
                q = 6.0 - w1 / w2;
            }
            q *= CGAL_PI / 4.0;
            let s = r / CGAL_ANGLE_ST_DEV_DIVIDER;
            let weight = (-0.5 * (s * s)).exp();
            out.push((r * q.cos(), r * q.sin(), weight));
        }
    }
}
