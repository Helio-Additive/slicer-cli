//! The part of libnoise (Copyright (C) 2003, 2004 Jason Bevins, LGPL 2.1 or later) that fuzzy skin reaches, from the fork
//! that OrcaSlicer and Snapmaker Orca are built with (`SoftFever/Orca-deps-libnoise` `f25d533`): the modules `Perlin`,
//! `Billow`, `RidgedMulti` and `Voronoi` and the noise functions of noisegen.cpp they read.
//!
//! The C++ is compiled with multiply-add contraction on arm64, so a product that is added within one expression is a
//! `mul_add` here, in the operand clang fuses.

pub mod module;
mod vectortable;

use vectortable::G_RANDOM_VECTORS;

// noisegen.cpp:48-53, `NOISE_VERSION` 2
const X_NOISE_GEN: i32 = 1619;
const Y_NOISE_GEN: i32 = 31337;
const Z_NOISE_GEN: i32 = 6971;
const SEED_NOISE_GEN: i32 = 1013;
const SHIFT_NOISE_GEN: i32 = 8;

/// interp.h `double LinearInterp (double n0, double n1, double a)`
fn linear_interp(n0: f64, n1: f64, a: f64) -> f64 {
    (1.0 - a).mul_add(n0, a * n1)
}

/// interp.h `double SCurve3 (double a)`
fn s_curve3(a: f64) -> f64 {
    a * a * (-2.0f64).mul_add(a, 3.0)
}

/// `(n > 0.0? (int)n: (int)n - 1)`: the lower edge of the unit cube around a coordinate.
pub(crate) fn unit_cube(n: f64) -> i32 {
    if n > 0.0 {
        n as i32
    } else {
        n as i32 - 1
    }
}

/// noisegen.h `double MakeInt32Range (double n)`
pub(crate) fn make_int32_range(n: f64) -> f64 {
    if n >= 1073741824.0 {
        (2.0 * (n % 1073741824.0)) - 1073741824.0
    } else if n <= -1073741824.0 {
        (2.0 * (n % 1073741824.0)) + 1073741824.0
    } else {
        n
    }
}

/// noisegen.cpp `double noise::GradientCoherentNoise3D (double x, double y, double z, int seed, NoiseQuality
/// noiseQuality)` with `QUALITY_STD`, the quality that every module starts with and that fuzzy skin leaves as it is.
pub fn gradient_coherent_noise_3d(x: f64, y: f64, z: f64, seed: i32) -> f64 {
    // Create a unit-length cube aligned along an integer boundary.  This cube surrounds the input point.
    let x0 = unit_cube(x);
    let x1 = x0 + 1;
    let y0 = unit_cube(y);
    let y1 = y0 + 1;
    let z0 = unit_cube(z);
    let z1 = z0 + 1;

    // Map the difference between the coordinates of the input value and the coordinates of the cube's outer-lower-left
    // vertex onto an S-curve.
    let xs = s_curve3(x - x0 as f64);
    let ys = s_curve3(y - y0 as f64);
    let zs = s_curve3(z - z0 as f64);

    // Now calculate the noise values at each vertex of the cube.  To generate the coherent-noise value at the input point,
    // interpolate these eight noise values using the S-curve value as the interpolant (trilinear interpolation.)
    let mut n0 = gradient_noise_3d(x, y, z, x0, y0, z0, seed);
    let mut n1 = gradient_noise_3d(x, y, z, x1, y0, z0, seed);
    let mut ix0 = linear_interp(n0, n1, xs);
    n0 = gradient_noise_3d(x, y, z, x0, y1, z0, seed);
    n1 = gradient_noise_3d(x, y, z, x1, y1, z0, seed);
    let mut ix1 = linear_interp(n0, n1, xs);
    let iy0 = linear_interp(ix0, ix1, ys);
    n0 = gradient_noise_3d(x, y, z, x0, y0, z1, seed);
    n1 = gradient_noise_3d(x, y, z, x1, y0, z1, seed);
    ix0 = linear_interp(n0, n1, xs);
    n0 = gradient_noise_3d(x, y, z, x0, y1, z1, seed);
    n1 = gradient_noise_3d(x, y, z, x1, y1, z1, seed);
    ix1 = linear_interp(n0, n1, xs);
    let iy1 = linear_interp(ix0, ix1, ys);

    linear_interp(iy0, iy1, zs)
}

/// `X_NOISE_GEN * x + Y_NOISE_GEN * y + Z_NOISE_GEN * z + SEED_NOISE_GEN * seed` in the wrapping arithmetic of an `int`
fn noise_gen(x: i32, y: i32, z: i32, seed: i32) -> i32 {
    X_NOISE_GEN
        .wrapping_mul(x)
        .wrapping_add(Y_NOISE_GEN.wrapping_mul(y))
        .wrapping_add(Z_NOISE_GEN.wrapping_mul(z))
        .wrapping_add(SEED_NOISE_GEN.wrapping_mul(seed))
}

/// noisegen.cpp `double noise::GradientNoise3D (double fx, double fy, double fz, int ix, int iy, int iz, int seed)`
#[allow(clippy::too_many_arguments)]
fn gradient_noise_3d(fx: f64, fy: f64, fz: f64, ix: i32, iy: i32, iz: i32, seed: i32) -> f64 {
    // Randomly generate a gradient vector given the integer coordinates of the input value.  This implementation generates
    // a random number and uses it as an index into a normalized-vector lookup table.
    let mut vector_index = noise_gen(ix, iy, iz, seed);
    vector_index ^= vector_index >> SHIFT_NOISE_GEN;
    vector_index &= 0xff;

    let [xv_gradient, yv_gradient, zv_gradient] = G_RANDOM_VECTORS[vector_index as usize];

    // Set up us another vector equal to the distance between the two vectors passed to this function.
    let xv_point = fx - ix as f64;
    let yv_point = fy - iy as f64;
    let zv_point = fz - iz as f64;

    // Now compute the dot product of the gradient vector with the distance vector.  The resulting value is gradient noise.
    // Apply a scaling value so that this noise value ranges from -1.0 to 1.0.
    zv_gradient.mul_add(zv_point, xv_gradient.mul_add(xv_point, yv_gradient * yv_point)) * 2.12
}

/// noisegen.cpp `int noise::IntValueNoise3D (int x, int y, int z, int seed)`
///
/// FIDELITY-NOTE: the product overflows an `int`, which C++ leaves undefined. Clang concludes from it that the sum cannot be
/// negative, drops the last `& 0x7fffffff` and reads the sum as a number without a sign. The optimized library therefore
/// returns values up to 2^32 and `ValueNoise3D` goes down to -3; without optimization the mask is there. This follows the
/// optimized library, which the slicing programs are built with. Only the Voronoi noise reads it.
fn int_value_noise_3d(x: i32, y: i32, z: i32, seed: i32) -> u32 {
    // All constants are primes and must remain prime in order for this noise function to work correctly.
    let mut n = noise_gen(x, y, z, seed) & 0x7fffffff;
    n = (n >> 13) ^ n;
    n.wrapping_mul(n.wrapping_mul(n).wrapping_mul(60493).wrapping_add(19990303)).wrapping_add(1376312589) as u32
}

/// noisegen.cpp `double noise::ValueNoise3D (int x, int y, int z, int seed)`
pub(crate) fn value_noise_3d(x: i32, y: i32, z: i32, seed: i32) -> f64 {
    1.0 - (int_value_noise_3d(x, y, z, seed) as f64 / 1073741824.0)
}
