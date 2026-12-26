//! CGAL/spatial_sort.h (CGAL 5.4) for 2D points, with what it stands on: Multiscale_sort.h,
//! Hilbert_sort_2.h, Hilbert_sort_median_2.h, Hilbert_sort_base.h, algorithm.h's
//! `cpp98::random_shuffle`, and boost's `rand48` and `random_number_generator` (boost/random/
//! linear_congruential.hpp, random_number_generator.hpp, uniform_int_distribution.hpp; the pin
//! builds against boost 1.90's headers). The order the points come out in drives the insertion
//! order of the triangulation and with it the triangles.
//!
//! `Spatial_sort_traits_adapter_2<K, First_of_pair_property_map<pair<Point_2, size_t>>>`
//! (Spatial_sort_traits_adapter_2.h:26-62, property_map.h:269) compares the elements through the
//! point they hold: here the `point` closure.

use crate::exact_predicates_inexact_constructions_kernel::{less_x_2, less_y_2, Point_2};
use crate::libcxx_nth_element::libcxx_nth_element;

/// boost/random/linear_congruential.hpp:330-455, `class rand48`: the 48-bit linear congruential
/// engine `x = (0x5DEECE66D * x + 0xB) mod 2^48`, output `x >> 17`.
#[derive(Debug, Clone)]
pub struct Rand48 {
    x: u64,
}

impl Default for Rand48 {
    fn default() -> Self {
        Self::new()
    }
}

impl Rand48 {
    /// linear_congruential.hpp:366, `rand48() : lcf(cnv(1))`; cnv (452-453) is
    /// `(uint64_t(x) << 16) | 0x330e`.
    pub fn new() -> Self {
        Rand48 { x: (1u64 << 16) | 0x330e }
    }

    /// linear_congruential.hpp:390-391, `seed(x0)`: `lcf.seed(cnv(x0))`
    pub fn seed(&mut self, x0: u32) {
        self.x = ((x0 as u64) << 16) | 0x330e;
    }
    /// linear_congruential.hpp:362-363, `max()`
    pub const MAX: u32 = 0x7FFF_FFFF;

    /// linear_congruential.hpp:404, `operator()()`: `uint32_t(lcf() >> 17)`; the engine step is
    /// linear_congruential.hpp:181-185 with a = 0x5DEECE66D, c = 0xB, m = 2^48 (446-449).
    pub fn next_u32(&mut self) -> u32 {
        const A: u64 = 0xDEEC_E66D | (0x5u64 << 32);
        const C: u64 = 0xB;
        const M: u64 = 1u64 << 48;
        self.x = (A.wrapping_mul(self.x).wrapping_add(C)) % M;
        (self.x >> 17) as u32
    }

    /// random_number_generator.hpp:55-59, `random_number_generator<rand48, ptrdiff_t>::operator()(n)`:
    /// `uniform_int_distribution<ptrdiff_t>(0, n-1)(rng)`, which is uniform_int_distribution.hpp:50-
    /// 229 `generate_uniform_int` in the arm `brange > range` (the engine's range is 2^31 - 1 and
    /// not the largest `uint32_t`, so the bucket size is `(brange + 1) / (range + 1)`).
    pub fn random_number(&mut self, n: usize) -> usize {
        assert!(n > 0);
        let range = (n - 1) as u64;
        let brange = Self::MAX as u64;
        if range == 0 {
            return 0;
        }
        if brange == range {
            return self.next_u32() as usize;
        }
        assert!(brange > range, "generate_uniform_int's brange < range arm is not ported");
        // mixed_range_type is base_unsigned (uint32_t)
        let bucket_size = ((brange + 1) as u32) / ((range as u32) + 1);
        loop {
            let result = self.next_u32() / bucket_size;
            if result as u64 <= range {
                return result as usize;
            }
        }
    }
}

/// algorithm.h:296-309, `cpp98::random_shuffle(begin, end, random)`
pub fn random_shuffle<T>(v: &mut [T], random: &mut Rand48) {
    if v.is_empty() {
        return;
    }
    for it in 1..v.len() {
        let j = random.random_number(it + 1);
        v.swap(it, j);
    }
}

/// Hilbert_sort_median_2.h:24-62, `internal::Hilbert_cmp_2<K, x, up>`: `less_x_2` (x = 0) or
/// `less_y_2` (x = 1) of the points, with the arguments swapped when `up`.
fn hilbert_cmp_2<T, P: Fn(&T) -> Point_2>(point: &P, x: usize, up: bool, p: &T, q: &T) -> bool {
    let (a, b) = if up { (point(q), point(p)) } else { (point(p), point(q)) };
    if x == 0 {
        less_x_2(&a, &b)
    } else {
        less_y_2(&a, &b)
    }
}

/// Hilbert_sort_base.h:24-42, `internal::hilbert_split(begin, end, cmp)` (the arm without
/// `CGAL_HILBERT_SORT_WITH_MEDIAN_POLICY_CROSS_PLATFORM_BEHAVIOR`): `std::nth_element` at the
/// middle, which is returned.
fn hilbert_split<T: Copy, P: Fn(&T) -> Point_2>(v: &mut [T], begin: usize, end: usize, point: &P, x: usize, up: bool) -> usize {
    if begin >= end {
        return begin;
    }
    let middle = begin + (end - begin) / 2;
    let mut cmp = |p: &T, q: &T| hilbert_cmp_2(point, x, up, p, q);
    libcxx_nth_element(v, begin, middle, end, &mut cmp);
    middle
}

/// Hilbert_sort_median_2.h:64-235, `class Hilbert_sort_median_2<K, Sequential_tag>`
pub struct Hilbert_sort_median_2 {
    /// `_limit`
    limit: usize,
}

impl Hilbert_sort_median_2 {
    /// Hilbert_sort_median_2.h:84-86, `Hilbert_sort_median_2(k, limit)`
    pub fn new(limit: usize) -> Self {
        Hilbert_sort_median_2 { limit }
    }

    /// Hilbert_sort_median_2.h:88-104, `recursive_sort<x, upx, upy>(begin, end)`
    fn recursive_sort<T: Copy, P: Fn(&T) -> Point_2>(&self, v: &mut [T], x: usize, upx: bool, upy: bool, begin: usize, end: usize, point: &P) {
        let y = (x + 1) % 2;
        if end - begin <= self.limit {
            return;
        }
        let m0 = begin;
        let m4 = end;
        let m2 = hilbert_split(v, m0, m4, point, x, upx);
        let m1 = hilbert_split(v, m0, m2, point, y, upy);
        let m3 = hilbert_split(v, m2, m4, point, y, !upy);
        self.recursive_sort(v, y, upy, upx, m0, m1, point);
        self.recursive_sort(v, x, upx, upy, m1, m2, point);
        self.recursive_sort(v, x, upx, upy, m2, m3, point);
        self.recursive_sort(v, y, !upy, !upx, m3, m4, point);
    }

    /// Hilbert_sort_median_2.h:221-232, `sort<0, false, false>(begin, end, Sequential_tag)` and
    /// `operator()(begin, end)`
    pub fn sort<T: Copy, P: Fn(&T) -> Point_2>(&self, v: &mut [T], begin: usize, end: usize, point: &P) {
        self.recursive_sort(v, 0, false, false, begin, end, point);
    }
}

/// Multiscale_sort.h:20-45, `class Multiscale_sort<Sort>`
pub struct Multiscale_sort {
    sort: Hilbert_sort_median_2,
    threshold: usize,
    ratio: f64,
}

impl Multiscale_sort {
    /// Multiscale_sort.h:27-31
    pub fn new(sort: Hilbert_sort_median_2, threshold: usize, ratio: f64) -> Self {
        assert!((0.0..=1.0).contains(&ratio));
        Multiscale_sort { sort, threshold, ratio }
    }

    /// Multiscale_sort.h:33-43, `operator()(begin, end)`
    pub fn run<T: Copy, P: Fn(&T) -> Point_2>(&self, v: &mut [T], begin: usize, end: usize, point: &P) {
        let mut middle = begin;
        if end - begin >= self.threshold {
            // difference_type(double(end - begin) * _ratio): truncation towards zero
            middle = begin + (((end - begin) as f64) * self.ratio) as usize;
            self.run(v, begin, middle, point);
        }
        self.sort.sort(v, middle, end, point);
    }
}

/// spatial_sort.h:28-51 (`internal::spatial_sort` for `Point_2`), reached from spatial_sort.h:152-
/// 160 `spatial_sort(begin, end, k)` with `threshold_hilbert = 0`, `threshold_multiscale = 0`,
/// `ratio = 0.0`, the policy `Hilbert_sort_median_policy` and `Sequential_tag`: a `rand48` shuffle,
/// then `Multiscale_sort<Hilbert_sort_2>` with thresholds 4 and 16 and ratio 0.25.
pub fn spatial_sort<T: Copy, P: Fn(&T) -> Point_2>(v: &mut [T], point: P) {
    spatial_sort_with(v, point, 0, 0, 0.0)
}

/// spatial_sort.h:28-51 with explicit thresholds and ratio.
pub fn spatial_sort_with<T: Copy, P: Fn(&T) -> Point_2>(v: &mut [T], point: P, mut threshold_hilbert: usize, mut threshold_multiscale: usize, mut ratio: f64) {
    let mut random = Rand48::new();
    random_shuffle(v, &mut random);
    if threshold_hilbert == 0 {
        threshold_hilbert = 4;
    }
    if threshold_multiscale == 0 {
        threshold_multiscale = 16;
    }
    if ratio == 0.0 {
        ratio = 0.25;
    }
    let end = v.len();
    Multiscale_sort::new(Hilbert_sort_median_2::new(threshold_hilbert), threshold_multiscale, ratio).run(v, 0, end, &point);
}

/// Hilbert_sort_median_3.h:30-75, `internal::Hilbert_cmp_3<K, x, up>`: `less_x_3` (x = 0),
/// `less_y_3` (x = 1) or `less_z_3` (x = 2) of the points, with the arguments swapped when `up`
/// (Cartesian `Less_x_3`: `p.x() < q.x()`).
fn hilbert_cmp_3<T, P: Fn(&T) -> crate::exact_predicates_inexact_constructions_kernel::Point_3>(point: &P, x: usize, up: bool, p: &T, q: &T) -> bool {
    let (a, b) = if up { (point(q), point(p)) } else { (point(p), point(q)) };
    a[x] < b[x]
}

/// Hilbert_sort_base.h:24-42, `internal::hilbert_split(begin, end, cmp)` with a `Hilbert_cmp_3`
fn hilbert_split_3<T: Copy, P: Fn(&T) -> crate::exact_predicates_inexact_constructions_kernel::Point_3>(v: &mut [T], begin: usize, end: usize, point: &P, x: usize, up: bool) -> usize {
    if begin >= end {
        return begin;
    }
    let middle = begin + (end - begin) / 2;
    let mut cmp = |p: &T, q: &T| hilbert_cmp_3(point, x, up, p, q);
    libcxx_nth_element(v, begin, middle, end, &mut cmp);
    middle
}

/// Hilbert_sort_median_3.h:83-140, `class Hilbert_sort_median_3<K, Sequential_tag>`
pub struct Hilbert_sort_median_3 {
    /// `_limit`
    limit: usize,
}

impl Hilbert_sort_median_3 {
    /// Hilbert_sort_median_3.h:101-103, `Hilbert_sort_median_3(k, limit)`
    pub fn new(limit: usize) -> Self {
        Hilbert_sort_median_3 { limit }
    }

    /// Hilbert_sort_median_3.h:105-129, `recursive_sort<x, upx, upy, upz>(begin, end)`
    #[allow(clippy::too_many_arguments)]
    fn recursive_sort<T: Copy, P: Fn(&T) -> crate::exact_predicates_inexact_constructions_kernel::Point_3>(&self, v: &mut [T], x: usize, upx: bool, upy: bool, upz: bool, begin: usize, end: usize, point: &P) {
        let y = (x + 1) % 3;
        let z = (x + 2) % 3;
        if end - begin <= self.limit {
            return;
        }
        let m0 = begin;
        let m8 = end;
        let m4 = hilbert_split_3(v, m0, m8, point, x, upx);
        let m2 = hilbert_split_3(v, m0, m4, point, y, upy);
        let m1 = hilbert_split_3(v, m0, m2, point, z, upz);
        let m3 = hilbert_split_3(v, m2, m4, point, z, !upz);
        let m6 = hilbert_split_3(v, m4, m8, point, y, !upy);
        let m5 = hilbert_split_3(v, m4, m6, point, z, upz);
        let m7 = hilbert_split_3(v, m6, m8, point, z, !upz);

        self.recursive_sort(v, z, upz, upx, upy, m0, m1, point);
        self.recursive_sort(v, y, upy, upz, upx, m1, m2, point);
        self.recursive_sort(v, y, upy, upz, upx, m2, m3, point);
        self.recursive_sort(v, x, upx, !upy, !upz, m3, m4, point);
        self.recursive_sort(v, x, upx, !upy, !upz, m4, m5, point);
        self.recursive_sort(v, y, !upy, upz, !upx, m5, m6, point);
        self.recursive_sort(v, y, !upy, upz, !upx, m6, m7, point);
        self.recursive_sort(v, z, !upz, !upx, upy, m7, m8, point);
    }

    /// Hilbert_sort_median_3.h:211-226, `sort<0, false, false, false>(begin, end, Sequential_tag)`
    /// and `operator()(begin, end)`
    pub fn sort<T: Copy, P: Fn(&T) -> crate::exact_predicates_inexact_constructions_kernel::Point_3>(&self, v: &mut [T], begin: usize, end: usize, point: &P) {
        self.recursive_sort(v, 0, false, false, false, begin, end, point);
    }
}

/// Multiscale_sort.h:33-43, `Multiscale_sort<Hilbert_sort_median_3>::operator()(begin, end)`
fn multiscale_sort_3<T: Copy, P: Fn(&T) -> crate::exact_predicates_inexact_constructions_kernel::Point_3>(sort: &Hilbert_sort_median_3, threshold: usize, ratio: f64, v: &mut [T], begin: usize, end: usize, point: &P) {
    let mut middle = begin;
    if end - begin >= threshold {
        // difference_type(double(end - begin) * _ratio): truncation towards zero
        middle = begin + (((end - begin) as f64) * ratio) as usize;
        multiscale_sort_3(sort, threshold, ratio, v, begin, middle, point);
    }
    sort.sort(v, middle, end, point);
}

/// spatial_sort.h:53-75 (`internal::spatial_sort` for `Point_3`), reached from spatial_sort.h:152-
/// 160 `spatial_sort(begin, end, k)` with the default thresholds, the policy
/// `Hilbert_sort_median_policy` and `Sequential_tag` (Delaunay_triangulation_3.h:429-430 sorts the
/// indices of the points through `Spatial_sort_traits_adapter_3`, here the `point` closure): a
/// `rand48` shuffle, then `Multiscale_sort<Hilbert_sort_3>` with thresholds 8 and 64 and ratio
/// 0.125.
pub fn spatial_sort_3<T: Copy, P: Fn(&T) -> crate::exact_predicates_inexact_constructions_kernel::Point_3>(v: &mut [T], point: P) {
    let mut random = Rand48::new();
    random_shuffle(v, &mut random);
    let threshold_hilbert = 8;
    let threshold_multiscale = 64;
    let ratio = 0.125;
    let end = v.len();
    multiscale_sort_3(&Hilbert_sort_median_3::new(threshold_hilbert), threshold_multiscale, ratio, v, 0, end, &point);
}
