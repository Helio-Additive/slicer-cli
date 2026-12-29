//! CGAL/Random.h and Random_impl.h (CGAL 5.4): `CGAL::Random` over boost's `rand48`, the members
//! the corefinement and the orientation code reach (`Random(seed)`, `get_double`, `get_int`), with
//! boost 1.90's `uniform_real` (uniform_real_distribution.hpp 48-73 `generate_uniform_real`, the
//! integral-engine arm) and `uniform_int` (the arm `Rand48::random_number` ports).

use crate::spatial_sort::Rand48;

/// Random.h:45-200 `class Random`
#[derive(Debug, Clone)]
pub struct Random {
    rng: Rand48,
    random_value: u32,
    val: u32,
    seed: u32,
}

impl Random {
    /// Random_impl.h:62-70 `Random(unsigned int seed)`: `rng.seed(int32_t(seed))`, then
    /// `random_value = get_int(0, 1 << 15)`
    pub fn new(seed: u32) -> Self {
        let mut rng = Rand48::new();
        rng.seed(seed as i32 as u32);
        let mut r = Random { rng, random_value: 0, val: 0, seed };
        r.random_value = r.get_int(0, 1 << 15) as u32;
        r
    }

    /// Random.h `get_seed()`
    pub fn get_seed(&self) -> u32 {
        self.seed
    }

    /// Random.h:108-116 `uniform_int<IntType>(lower, upper)`: boost's `uniform_int` over the closed
    /// interval
    pub fn uniform_int(&mut self, lower: i32, upper: i32) -> i32 {
        lower + self.rng.random_number((upper - lower) as usize + 1) as i32
    }

    /// Random.h:142-146 `get_int(lower, upper)`: the half-open interval
    pub fn get_int(&mut self, lower: i32, upper: i32) -> i32 {
        self.uniform_int(lower, upper - 1)
    }

    /// Random.h:148-158 `uniform_real<double>(lower, upper)`: uniform_real_distribution.hpp 48-73
    /// `generate_uniform_real(eng, lower, upper)` with an integral engine: `numerator / divisor *
    /// (max - min) + min` (one expression: clang contracts it into a fused multiply-add), retried
    /// until below `upper`
    pub fn uniform_real(&mut self, lower: f64, upper: f64) -> f64 {
        debug_assert!(!(upper / 2.0 - lower / 2.0 > f64::MAX / 2.0));
        loop {
            let numerator = self.rng.next_u32() as f64; // eng() - eng.min(), min() is 0
            let divisor = Rand48::MAX as f64 + 1.0;
            let result = (numerator / divisor).mul_add(upper - lower, lower);
            if result < upper {
                return result;
            }
        }
    }

    /// Random.h:189-193 `get_double(lower, upper)`
    pub fn get_double(&mut self, lower: f64, upper: f64) -> f64 {
        self.uniform_real(lower, upper)
    }

    /// `val` (`get_bits` state; not read by the ported members)
    pub fn val(&self) -> u32 {
        self.val
    }

    /// `random_value`
    pub fn random_value(&self) -> u32 {
        self.random_value
    }
}
