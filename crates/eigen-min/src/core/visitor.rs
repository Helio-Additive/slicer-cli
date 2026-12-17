//! Eigen/src/Core/Visitor.h: `maxCoeff(&index)` / `minCoeff(&index)` (max_coeff_visitor / min_coeff_visitor with
//! PropagateFast) on the libslic3r fixed-size vectors, visited coefficient by coefficient: the first coefficient, then
//! each later one that compares strictly greater (smaller), so ties keep the first index and a NaN is passed over unless
//! it is the first.

/// `maxCoeff(&index)`: the value and its index.
#[inline]
pub fn max_coeff_index<T: Copy + PartialOrd, const N: usize>(a: &[T; N]) -> (T, usize) {
    let (mut res, mut idx) = (a[0], 0);
    for (k, &v) in a.iter().enumerate().skip(1) {
        if v > res {
            res = v;
            idx = k;
        }
    }
    (res, idx)
}

/// `minCoeff(&index)`: the value and its index.
#[inline]
pub fn min_coeff_index<T: Copy + PartialOrd, const N: usize>(a: &[T; N]) -> (T, usize) {
    let (mut res, mut idx) = (a[0], 0);
    for (k, &v) in a.iter().enumerate().skip(1) {
        if v < res {
            res = v;
            idx = k;
        }
    }
    (res, idx)
}
