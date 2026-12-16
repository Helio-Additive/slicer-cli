//! The noise modules. Each is made with its defaults, as its C++ constructor does, and changed through its fields, which
//! stand for the setters: the lacunarity and the seed, and Voronoi's `EnableDistance`, keep their defaults in the slicing
//! engines and have no field.

use crate::{gradient_coherent_noise_3d, make_int32_range, unit_cube, value_noise_3d};

/// modulebase.h `class Module`
pub trait Module {
    fn get_value(&self, x: f64, y: f64, z: f64) -> f64;
}

/// `DEFAULT_PERLIN_LACUNARITY`, `DEFAULT_BILLOW_LACUNARITY` and `DEFAULT_RIDGED_LACUNARITY`
const LACUNARITY: f64 = 2.0;

/// perlin.cpp
#[derive(Debug, Clone, PartialEq)]
pub struct Perlin {
    pub frequency: f64,
    pub octave_count: i32,
    pub persistence: f64,
}

impl Default for Perlin {
    fn default() -> Self {
        Self { frequency: 1.0, octave_count: 6, persistence: 0.5 }
    }
}

impl Module for Perlin {
    fn get_value(&self, mut x: f64, mut y: f64, mut z: f64) -> f64 {
        let mut value = 0.0;
        let mut cur_persistence = 1.0;

        x *= self.frequency;
        y *= self.frequency;
        z *= self.frequency;

        for cur_octave in 0..self.octave_count {
            // Make sure that these floating-point values have the same range as a 32-bit integer so that we can pass them to
            // the coherent-noise functions.
            let nx = make_int32_range(x);
            let ny = make_int32_range(y);
            let nz = make_int32_range(z);

            // Get the coherent-noise value from the input value and add it to the final result.
            let signal = gradient_coherent_noise_3d(nx, ny, nz, cur_octave);
            value = signal.mul_add(cur_persistence, value);

            // Prepare the next octave.
            x *= LACUNARITY;
            y *= LACUNARITY;
            z *= LACUNARITY;
            cur_persistence *= self.persistence;
        }

        value
    }
}

/// billow.cpp
#[derive(Debug, Clone, PartialEq)]
pub struct Billow {
    pub frequency: f64,
    pub octave_count: i32,
    pub persistence: f64,
}

impl Default for Billow {
    fn default() -> Self {
        Self { frequency: 1.0, octave_count: 6, persistence: 0.5 }
    }
}

impl Module for Billow {
    fn get_value(&self, mut x: f64, mut y: f64, mut z: f64) -> f64 {
        let mut value = 0.0;
        let mut cur_persistence = 1.0;

        x *= self.frequency;
        y *= self.frequency;
        z *= self.frequency;

        for cur_octave in 0..self.octave_count {
            let nx = make_int32_range(x);
            let ny = make_int32_range(y);
            let nz = make_int32_range(z);

            // Get the coherent-noise value from the input value and add it to the final result.
            let mut signal = gradient_coherent_noise_3d(nx, ny, nz, cur_octave);
            signal = 2.0f64.mul_add(signal.abs(), -1.0);
            value = signal.mul_add(cur_persistence, value);

            // Prepare the next octave.
            x *= LACUNARITY;
            y *= LACUNARITY;
            z *= LACUNARITY;
            cur_persistence *= self.persistence;
        }
        value += 0.5;

        value
    }
}

/// ridgedmulti.cpp
#[derive(Debug, Clone, PartialEq)]
pub struct RidgedMulti {
    pub frequency: f64,
    pub octave_count: i32,
}

impl Default for RidgedMulti {
    fn default() -> Self {
        Self { frequency: 1.0, octave_count: 6 }
    }
}

impl Module for RidgedMulti {
    fn get_value(&self, mut x: f64, mut y: f64, mut z: f64) -> f64 {
        x *= self.frequency;
        y *= self.frequency;
        z *= self.frequency;

        let mut value = 0.0;
        let mut weight = 1.0;
        // `CalcSpectralWeights`: `pow (frequency, -h)` with `h` 1, which is exact for the powers of two
        let mut spectral_weight = 1.0;

        let offset = 1.0;
        let gain = 2.0;

        for cur_octave in 0..self.octave_count {
            let nx = make_int32_range(x);
            let ny = make_int32_range(y);
            let nz = make_int32_range(z);

            // Get the coherent-noise value.
            let mut signal = gradient_coherent_noise_3d(nx, ny, nz, cur_octave);

            // Make the ridges.
            signal = signal.abs();
            signal = offset - signal;

            // Square the signal to increase the sharpness of the ridges.
            signal *= signal;

            // The weighting from the previous octave is applied to the signal. Larger values have higher weights, producing
            // sharp points along the ridges.
            signal *= weight;

            // Weight successive contributions by the previous signal.
            weight = signal * gain;
            if weight > 1.0 {
                weight = 1.0;
            }
            if weight < 0.0 {
                weight = 0.0;
            }

            // Add the signal to the output value.
            value = signal.mul_add(spectral_weight, value);

            // Go to the next octave.
            x *= LACUNARITY;
            y *= LACUNARITY;
            z *= LACUNARITY;
            spectral_weight /= LACUNARITY;
        }

        value.mul_add(1.25, -1.0)
    }
}

/// voronoi.cpp, without the distance to the nearest seed point (`m_enableDistance` is false)
#[derive(Debug, Clone, PartialEq)]
pub struct Voronoi {
    pub displacement: f64,
    pub frequency: f64,
}

impl Default for Voronoi {
    fn default() -> Self {
        Self { displacement: 1.0, frequency: 1.0 }
    }
}

impl Module for Voronoi {
    fn get_value(&self, mut x: f64, mut y: f64, mut z: f64) -> f64 {
        x *= self.frequency;
        y *= self.frequency;
        z *= self.frequency;

        let x_int = unit_cube(x);
        let y_int = unit_cube(y);
        let z_int = unit_cube(z);

        let mut min_dist = 2147483647.0;
        let mut x_candidate = 0.0;
        let mut y_candidate = 0.0;
        let mut z_candidate = 0.0;

        // Inside each unit cube, there is a seed point at a random position.  Go through each of the nearby cubes until we
        // find a cube with a seed point that is closest to the specified position.
        for z_cur in z_int - 2..=z_int + 2 {
            for y_cur in y_int - 2..=y_int + 2 {
                for x_cur in x_int - 2..=x_int + 2 {
                    // Calculate the position and distance to the seed point inside of this unit cube.
                    let x_pos = x_cur as f64 + value_noise_3d(x_cur, y_cur, z_cur, 0);
                    let y_pos = y_cur as f64 + value_noise_3d(x_cur, y_cur, z_cur, 1);
                    let z_pos = z_cur as f64 + value_noise_3d(x_cur, y_cur, z_cur, 2);
                    let x_dist = x_pos - x;
                    let y_dist = y_pos - y;
                    let z_dist = z_pos - z;
                    let dist = z_dist.mul_add(z_dist, x_dist.mul_add(x_dist, y_dist * y_dist));

                    if dist < min_dist {
                        // This seed point is closer to any others found so far, so record this seed point.
                        min_dist = dist;
                        x_candidate = x_pos;
                        y_candidate = y_pos;
                        z_candidate = z_pos;
                    }
                }
            }
        }

        // Return the displacement value.
        self.displacement * value_noise_3d(f64::floor(x_candidate) as i32, f64::floor(y_candidate) as i32, f64::floor(z_candidate) as i32, 0)
    }
}
