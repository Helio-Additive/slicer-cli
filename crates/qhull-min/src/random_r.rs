//! random_r.c (qhull 2020.2): qhull's own random numbers (`qh_RANDOMtype` 5: `qh_RANDOMint` is `qh_rand(qh)`), the
//! Park & Miller minimal standard generator.
use crate::libqhull_r::QhT;

const QH_RAND_A: i32 = 16807;
const QH_RAND_M: i32 = 2147483647;
const QH_RAND_Q: i32 = 127773; // m div a
const QH_RAND_R: i32 = 2836; // m mod a

/// `qh_RANDOMmax` for `qh_RANDOMtype` 5 (user_r.h 313).
pub const QH_RANDOMMAX: f64 = 2147483646.0;

/// `qh_rand(qh)` (random_r.c 150-165): the next random number from qh.last_random.
pub fn qh_rand(qh: &mut QhT) -> i32 {
    let mut seed = qh.last_random;
    let hi = seed / QH_RAND_Q; // seed div q
    let lo = seed % QH_RAND_Q; // seed mod q
    let test = QH_RAND_A.wrapping_mul(lo).wrapping_sub(QH_RAND_R.wrapping_mul(hi));
    if test > 0 {
        seed = test;
    } else {
        seed = test.wrapping_add(QH_RAND_M);
    }
    qh.last_random = seed;
    seed
}

/// `qh_srand(qh, seed)` (random_r.c 167-174).
pub fn qh_srand(qh: &mut QhT, seed: i32) {
    if seed < 1 {
        qh.last_random = 1;
    } else if seed >= QH_RAND_M {
        qh.last_random = QH_RAND_M - 1;
    } else {
        qh.last_random = seed;
    }
}

/// `qh_randomfactor(qh, scale, offset)` (random_r.c 186-191): `qh_RANDOMint * scale + offset`, fused.
pub fn qh_randomfactor(qh: &mut QhT, scale: f64, offset: f64) -> f64 {
    let randr = qh_rand(qh) as f64;
    randr.mul_add(scale, offset)
}
