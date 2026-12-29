//! Main library header - common definitions and exports
//!
//! This module serves as the Rust equivalent of libslic3r.h, providing
//! core type definitions, constants, and re-exports used throughout the library.

/// C++ Reference: libslic3r.h
/// Main header file for the libslic3r library
use crate::Result;

// ---------------------------------------------------------------------------
// Core Constants
// ---------------------------------------------------------------------------

/// `SCALING_FACTOR` (libslic3r.h): millimetres per coordinate unit. The engines differ: 0.00001 in
/// Bambu Studio, 0.000001 in OrcaSlicer and Snapmaker Orca ([`crate::engine::Engine::scaling_factor`]).
#[inline(always)]
pub fn scaling_factor() -> f64 {
    crate::engine::scaling_factor()
}

/// Epsilon for floating point comparisons
/// libslic3r.h:45
/// C++: constexpr double EPSILON = 1e-4;
pub const EPSILON: f64 = 1e-4;

/// `SCALED_EPSILON` (libslic3r.h:84 `scale_(EPSILON)`): 10.0 units in Bambu Studio,
/// 100.00000000000001 in OrcaSlicer and Snapmaker Orca, where a unit is ten times finer.
#[inline(always)]
pub fn scaled_epsilon() -> f64 {
    EPSILON / scaling_factor()
}

/// `scaled(v)` of one coordinate of a float vector (Point.hpp:550-553): divided by
/// the factor as a float, then cut off to a `coord_t`.
#[inline]
pub fn scaled_coord_of_float(v: f32) -> crate::Coord {
    (v / scaling_factor() as f32) as crate::Coord
}

/// The macro `scale_(mm)` (libslic3r.h:81) where its double is what the C++ goes on with: `mm / SCALING_FACTOR`, not
/// rounded. In Bambu Studio `scale_(0.5)` is 49999.99999999999, so a line of exactly 0.5 mm is longer than it. Gate
/// `SCALE_MACRO_DOUBLE`; off, the number is a whole one.
pub fn scale_macro(mm: f64) -> f64 {
    static GATE: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *GATE.get_or_init(|| crate::faithful_gate("SCALE_MACRO_DOUBLE")) {
        mm / scaling_factor()
    } else {
        scale(mm) as f64
    }
}

/// `std::sort(v.begin(), v.end(), less)` of libc++ over elements that are no plain values: the positions are sorted, then
/// the elements are put in that order.
pub fn std_sort<T>(v: &mut Vec<T>, mut less: impl FnMut(&T, &T) -> bool) {
    let mut order: Vec<usize> = (0..v.len()).collect();
    crate::clipper::libcxx_sort(&mut order, &mut |a: &usize, b: &usize| less(&v[*a], &v[*b]));
    let mut elements: Vec<Option<T>> = std::mem::take(v).into_iter().map(Some).collect();
    v.extend(order.into_iter().filter_map(|i| elements[i].take()));
}

/// [`std_sort`] where the port kept equal elements in the order they came in. The C++ does not: from 25 elements on libc++
/// leaves equal ones in an order of its own. STD_SORT_TIES (on unless =0): =0 is the earlier, stable order.
pub fn std_sort_ties<T>(v: &mut Vec<T>, less: impl Fn(&T, &T) -> bool) {
    use std::cmp::Ordering::{Equal, Greater, Less};
    if crate::faithful_gate("STD_SORT_TIES") {
        std_sort(v, less);
    } else {
        v.sort_by(|a, b| if less(a, b) { Less } else if less(b, a) { Greater } else { Equal });
    }
}

/// libslic3r.h:63 `static constexpr double RESOLUTION = 0.0125;` (mm)
pub const RESOLUTION: f64 = 0.0125;

/// libslic3r.h:65 `static constexpr double SPARSE_INFILL_RESOLUTION = 0.04;` (mm)
pub const SPARSE_INFILL_RESOLUTION: f64 = 0.04;

/// libslic3r.h:68 `static constexpr double SUPPORT_RESOLUTION = 0.0375;` (mm)
pub const SUPPORT_RESOLUTION: f64 = 0.0375;

/// Overlap tolerance for perimeter/infill operations
/// libslic3r.h:72
/// C++: constexpr double INSET_OVERLAP_TOLERANCE = 0.4;
pub const INSET_OVERLAP_TOLERANCE: f64 = 0.4;

// ---------------------------------------------------------------------------
// Coordinate Scaling
// ---------------------------------------------------------------------------

/// Convert millimeters to scaled internal coordinates
/// libslic3r.h:55
/// C++: inline coord_t scale_(coordf_t v) { return coord_t(floor(v / SCALING_FACTOR + 0.5)); }
#[inline]
pub fn scale(mm: f64) -> i64 {
    (mm / crate::libslic3r::scaling_factor() + 0.5).floor() as i64
}

/// Convert scaled internal coordinates to millimeters
/// libslic3r.h:58
/// C++: inline coordf_t unscale(coord_t v) { return coordf_t(v) * SCALING_FACTOR; }
#[inline]
pub fn unscale(coord: i64) -> f64 {
    coord as f64 * crate::libslic3r::scaling_factor()
}

/// A coordinate of `Point(double x, double y)` (Point.hpp): the double rounded as the engine's constructor rounds it,
/// `coord_t(lrint(x))` in Bambu Studio and `coord_t(std::round(x))` in OrcaSlicer and Snapmaker Orca
/// ([`crate::engine::Engine::point_rounds_half_away`]).
pub trait PointRound {
    fn point_round(self) -> f64;
}

impl PointRound for f64 {
    #[inline(always)]
    fn point_round(self) -> f64 {
        if crate::engine::point_rounds_half_away() {
            self.round()
        } else {
            self.round_ties_even()
        }
    }
}

// ---------------------------------------------------------------------------
// The free templates of libslic3r.h:130-400
// ---------------------------------------------------------------------------

/// The source of libslic3r.h's `append` / `append_reversed` overloads: a borrowed vector or slice
/// (`const std::vector<T> &`, copied) or a mutable vector (`std::vector<T> &&`, moved out and left empty
/// with no capacity, as `src.clear(); src.shrink_to_fit();`).
pub trait AppendSource<T> {
    /// libslic3r.h:131-137 / 140-149
    fn append_to(self, dest: &mut Vec<T>);
    /// libslic3r.h:163-169 / 173-184
    fn append_reversed(self, dest: &mut Vec<T>);
}

impl<T: Clone> AppendSource<T> for &Vec<T> {
    fn append_to(self, dest: &mut Vec<T>) {
        self.as_slice().append_to(dest)
    }
    fn append_reversed(self, dest: &mut Vec<T>) {
        AppendSource::append_reversed(self.as_slice(), dest)
    }
}

impl<T: Clone> AppendSource<T> for &[T] {
    /// libslic3r.h:131-137: `if (dest.empty()) dest = src; else dest.insert(dest.end(), src.begin(), src.end());`
    fn append_to(self, dest: &mut Vec<T>) {
        if dest.is_empty() {
            *dest = self.to_vec();
        } else {
            dest.extend_from_slice(self);
        }
    }
    /// libslic3r.h:163-169: an empty `dest` takes `src` as it is (not reversed), else `src` is appended in
    /// reverse.
    fn append_reversed(self, dest: &mut Vec<T>) {
        if dest.is_empty() {
            *dest = self.to_vec();
        } else {
            dest.extend(self.iter().rev().cloned());
        }
    }
}

impl<T> AppendSource<T> for &mut Vec<T> {
    /// libslic3r.h:140-149
    fn append_to(self, dest: &mut Vec<T>) {
        if dest.is_empty() {
            *dest = std::mem::take(self);
        } else {
            dest.reserve(self.len());
            dest.extend(self.drain(..));
        }
        clear_and_shrink(self);
    }
    /// libslic3r.h:173-184: an empty `dest` takes `src` as it is (not reversed).
    fn append_reversed(self, dest: &mut Vec<T>) {
        if dest.is_empty() {
            *dest = std::mem::take(self);
        } else {
            dest.reserve(self.len());
            dest.extend(self.drain(..).rev());
        }
        clear_and_shrink(self);
    }
}

/// libslic3r.h:130-149 `append(dest, src)`, both overloads (see [`AppendSource`]).
#[inline]
pub fn append<T, S: AppendSource<T>>(dest: &mut Vec<T>, src: S) {
    src.append_to(dest)
}

/// libslic3r.h:152-159 `clear_and_shrink(vec)`: swaps with an empty vector, so no capacity is left.
#[inline]
pub fn clear_and_shrink<T>(vec: &mut Vec<T>) {
    let mut tmp = Vec::new();
    std::mem::swap(vec, &mut tmp);
    debug_assert!(vec.capacity() == 0);
}

/// libslic3r.h:161-184 `append_reversed(dest, src)`, both overloads (see [`AppendSource`]).
#[inline]
pub fn append_reversed<T, S: AppendSource<T>>(dest: &mut Vec<T>, src: S) {
    AppendSource::append_reversed(src, dest)
}

/// The C-style conversion `(T_TO)a` of libslic3r.h:186-194's `cast`, for the arithmetic types (`as`: a
/// float to an integer truncates toward zero, as C++ does for a value in range).
pub trait CastFrom<F> {
    fn cast_from(a: F) -> Self;
}

macro_rules! cast_from_impls {
    ($($to:ty),*) => {
        $(
            impl CastFrom<f64> for $to { #[inline] fn cast_from(a: f64) -> Self { a as $to } }
            impl CastFrom<f32> for $to { #[inline] fn cast_from(a: f32) -> Self { a as $to } }
            impl CastFrom<i32> for $to { #[inline] fn cast_from(a: i32) -> Self { a as $to } }
            impl CastFrom<i64> for $to { #[inline] fn cast_from(a: i64) -> Self { a as $to } }
            impl CastFrom<u32> for $to { #[inline] fn cast_from(a: u32) -> Self { a as $to } }
            impl CastFrom<usize> for $to { #[inline] fn cast_from(a: usize) -> Self { a as $to } }
        )*
    };
}
cast_from_impls!(f64, f32, i32, i64, u32, usize);

/// libslic3r.h:186-194 `cast<T_TO>(src)`: each element converted with `(T_TO)a`.
pub fn cast<TTo: CastFrom<TFrom>, TFrom: Copy>(src: &[TFrom]) -> Vec<TTo> {
    let mut dst = Vec::with_capacity(src.len());
    for a in src {
        dst.push(TTo::cast_from(*a));
    }
    dst
}

/// libslic3r.h:196-202 `remove_nulls(vec)`: `std::remove_if` of the null pointers (`None` here), order kept.
#[inline]
pub fn remove_nulls<T>(vec: &mut Vec<Option<T>>) {
    vec.retain(|ptr| ptr.is_some());
}

/// libslic3r.h:204-209 `sort_remove_duplicates(vec)`: libc++'s `std::sort` (so of equal elements, such as
/// `-0.0` and `0.0`, the one `std::unique` keeps is the pin's), then `std::unique` with `==`.
pub fn sort_remove_duplicates<T: Copy + PartialOrd>(vec: &mut Vec<T>) {
    crate::clipper::libcxx_sort(vec.as_mut_slice(), |a, b| a < b);
    // std::unique: keeps the first of each run of equal neighbours
    if vec.is_empty() {
        return;
    }
    let mut result = 0usize;
    for first in 1..vec.len() {
        if !(vec[result] == vec[first]) {
            result += 1;
            vec[result] = vec[first];
        }
    }
    vec.truncate(result + 1);
}

/// libslic3r.h:211-215 `make_unique<T>(args...)`: a new owned `T`.
#[inline]
pub fn make_unique<T>(value: T) -> Box<T> {
    Box::new(value)
}

/// libslic3r.h:219-238 `lower_bound_by_predicate(first, last, lower_than_key)`: the index of the first
/// element for which `lower_than_key` is false, by the same halving loop.
pub fn lower_bound_by_predicate<T, P: FnMut(&T) -> bool>(v: &[T], mut lower_than_key: P) -> usize {
    let mut first = 0usize;
    let mut count = v.len();
    while count > 0 {
        let mut it = first;
        let step = count / 2;
        it += step;
        if lower_than_key(&v[it]) {
            it += 1;
            first = it;
            count -= step + 1;
        } else {
            count = step;
        }
    }
    first
}

/// libslic3r.h:241-250 `binary_find(first, last, value, comp)`: `std::lower_bound` (libc++'s halving loop,
/// `comp(*it, value)`), then the index if `!comp(value, *first)`, else `v.len()` (`last`). The default
/// `std::less<>` is `|a, b| a < b`.
pub fn binary_find<T, C: FnMut(&T, &T) -> bool>(v: &[T], value: &T, mut comp: C) -> usize {
    let first = lower_bound_by_predicate(v, |e| comp(e, value));
    if first != v.len() && !comp(value, &v[first]) {
        first
    } else {
        v.len()
    }
}

/// libslic3r.h:253-262 `binary_find_by_predicate(first, last, lower_than_key, equal_to_key)`: the index, or
/// `v.len()` (`last`).
pub fn binary_find_by_predicate<T, L: FnMut(&T) -> bool, E: FnMut(&T) -> bool>(v: &[T], lower_thank_key: L, mut equal_to_key: E) -> usize {
    let first = lower_bound_by_predicate(v, lower_thank_key);
    if first != v.len() && equal_to_key(&v[first]) {
        first
    } else {
        v.len()
    }
}

/// libslic3r.h:264-267 `contains(c, v)`, both overloads (a container or an initializer list): `std::find`.
#[inline]
pub fn contains<T: PartialEq>(c: &[T], v: &T) -> bool {
    c.iter().any(|e| e == v)
}

/// libslic3r.h:269-272 `one_of(v, c)`, both overloads: `contains(c, v)`.
#[inline]
pub fn one_of<T: PartialEq>(v: &T, c: &[T]) -> bool {
    contains(c, v)
}

/// libslic3r.h:274-278 `sqr(x)`: `x * x`.
#[inline]
pub fn sqr<T: std::ops::Mul<Output = T> + Copy>(x: T) -> T {
    x * x
}

/// The arithmetic of libslic3r.h:280-285's `lerp` for one value type.
pub trait LerpValue: Copy {
    fn lerp_value(a: Self, b: Self, t: f64) -> Self;
}

impl LerpValue for f64 {
    /// `(Number(1) - t) * a + t * b` with clang's contraction of the first product into the addition
    /// (`-ffp-contract=on`): `fma(1 - t, a, t * b)`.
    #[inline]
    fn lerp_value(a: f64, b: f64, t: f64) -> f64 {
        (1.0 - t).mul_add(a, t * b)
    }
}

/// libslic3r.h:280-285 `lerp(a, b, t)` with `Number = double`.
#[inline]
pub fn lerp<T: LerpValue>(a: &T, b: &T, t: f64) -> T {
    debug_assert!(t >= -EPSILON && t <= 1.0 + EPSILON);
    T::lerp_value(*a, *b, t)
}

/// `std::max(a, b)`: `a` unless `a < b`, so `a` when the two are equal or not comparable.
pub fn cpp_max<T: PartialOrd>(a: T, b: T) -> T {
    if a < b {
        b
    } else {
        a
    }
}

/// `std::min(a, b)`: `a` unless `b < a`.
pub fn cpp_min<T: PartialOrd>(a: T, b: T) -> T {
    if b < a {
        b
    } else {
        a
    }
}

/// A `Number` of libslic3r.h:287-299's `is_approx`: its conversion to double and the default precision
/// `Number precision = EPSILON` (converted to `Number`, so 0 for an integer type).
pub trait IsApproxNumber: Copy {
    fn to_double(self) -> f64;
    fn default_precision() -> Self;
}

impl IsApproxNumber for f64 {
    fn to_double(self) -> f64 {
        self
    }
    fn default_precision() -> Self {
        EPSILON
    }
}

impl IsApproxNumber for f32 {
    fn to_double(self) -> f64 {
        self as f64
    }
    fn default_precision() -> Self {
        EPSILON as f32
    }
}

impl IsApproxNumber for i32 {
    fn to_double(self) -> f64 {
        self as f64
    }
    fn default_precision() -> Self {
        EPSILON as i32
    }
}

impl IsApproxNumber for i64 {
    fn to_double(self) -> f64 {
        self as f64
    }
    fn default_precision() -> Self {
        EPSILON as i64
    }
}

/// The arguments of libslic3r.h's two `is_approx` overloads: a number with an optional precision (`None` is
/// the default argument, `EPSILON` as the number type), or two `std::optional` numbers (no precision: `()`).
pub trait IsApproxValue: Sized {
    type Precision;
    fn is_approx_with(self, test_value: Self, precision: Self::Precision) -> bool;
}

impl<N: IsApproxNumber> IsApproxValue for N {
    type Precision = Option<N>;
    /// libslic3r.h:287-291: `std::fabs(double(value) - double(test_value)) < double(precision)`.
    fn is_approx_with(self, test_value: N, precision: Option<N>) -> bool {
        let precision = precision.unwrap_or_else(N::default_precision);
        (self.to_double() - test_value.to_double()).abs() < precision.to_double()
    }
}

impl<N: IsApproxNumber> IsApproxValue for Option<N> {
    type Precision = ();
    /// libslic3r.h:293-299: both empty, or both set and approximately equal with the default precision.
    fn is_approx_with(self, test_value: Option<N>, _precision: ()) -> bool {
        match (self, test_value) {
            (None, None) => true,
            (Some(v), Some(t)) => v.is_approx_with(t, None),
            _ => false,
        }
    }
}

/// libslic3r.h:287-299 `is_approx`, both overloads (see [`IsApproxValue`]).
#[inline]
pub fn is_approx<V: IsApproxValue>(value: V, test_value: V, precision: V::Precision) -> bool {
    value.is_approx_with(test_value, precision)
}

/// libslic3r.h:337-344 `reserve_vector<T>(capacity)`: an empty vector, with that capacity reserved when it
/// is positive.
pub fn reserve_vector<T, I: Into<i128>>(capacity: I) -> Vec<T> {
    let capacity: i128 = capacity.into();
    let mut ret = Vec::new();
    if capacity > 0 {
        ret.reserve(capacity as usize);
    }
    ret
}

/// libslic3r.h:352-371 `template<class It> class Range`, over a slice: the positions `from` and `to`.
#[derive(Debug, Clone, Copy)]
pub struct Range<'a, T> {
    cont: &'a [T],
    from: usize,
    to: usize,
}

impl<'a, T> Range<'a, T> {
    /// libslic3r.h:366 `Range(It b, It e)`
    pub fn new(cont: &'a [T], b: usize, e: usize) -> Self {
        Range { cont, from: b, to: e }
    }
    /// libslic3r.h:358 `begin()`: the elements from `from` to `to`.
    pub fn begin(&self) -> std::slice::Iter<'a, T> {
        self.cont[self.from..self.to].iter()
    }
    /// libslic3r.h:359 `end()`: the position past the last element.
    pub fn end(&self) -> usize {
        self.to
    }
    /// libslic3r.h:369 `size()`: `std::distance(from, to)`.
    pub fn size(&self) -> usize {
        self.to - self.from
    }
    /// libslic3r.h:370 `empty()`: `from == to`.
    pub fn empty(&self) -> bool {
        self.from == self.to
    }
}

impl<'a, T> IntoIterator for Range<'a, T> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;
    fn into_iter(self) -> Self::IntoIter {
        self.begin()
    }
}

/// libslic3r.h:373-376 `range(cont)`: the whole container.
#[inline]
pub fn range<T>(cont: &[T]) -> Range<'_, T> {
    Range::new(cont, 0, cont.len())
}

/// The integer conversion `I(floor(a + 0.5))` of libslic3r.h:395-400's `fast_round_up` (`as`: truncation
/// of the floored value; out of range it saturates as arm64's `fcvtzs` does).
pub trait FastRoundUpInt: Copy {
    fn from_floored(a: f64) -> Self;
    fn zero() -> Self;
}

macro_rules! fast_round_up_impls {
    ($($t:ty),*) => {
        $( impl FastRoundUpInt for $t { #[inline] fn from_floored(a: f64) -> Self { a as $t } #[inline] fn zero() -> Self { 0 } } )*
    };
}
fast_round_up_impls!(i32, i64, u32, usize);

/// libslic3r.h:395-400 `fast_round_up<I>(a)`: `a == 0.49999999999999994 ? I(0) : I(floor(a + 0.5))`.
#[inline]
pub fn fast_round_up<I: FastRoundUpInt>(a: f64) -> I {
    if a == 0.49999999999999994 {
        I::zero()
    } else {
        I::from_floored((a + 0.5).floor())
    }
}

// ---------------------------------------------------------------------------
// Library Initialization
// ---------------------------------------------------------------------------

/// Initialize the library (version checks, etc.)
/// libslic3r.h:89
/// C++: void libslic3r_init();
pub fn init() -> Result<()> {
    /// Perform any necessary initialization
    /// libslic3r.h:90-95
    /// C++: void libslic3r_init() {
    /// C++:     // Initialize logging, check versions, etc.
    /// C++: }
    Ok(())
}

/// Get library version string
/// libslic3r.h:98
/// C++: const char* libslic3r_version();
pub fn version() -> &'static str {
    /// Return version information
    /// libslic3r.h:99
    /// C++: return SLIC3R_VERSION;
    env!("CARGO_PKG_VERSION")
}

// ---------------------------------------------------------------------------
// Re-exports
// ---------------------------------------------------------------------------

pub use crate::geometry::{BoundingBox, BoundingBox3};
pub use crate::geometry::{ExPolygon, Line, Polygon, Polyline};
/// Re-export core types for convenience
/// These are the fundamental types used throughout libslic3r
pub use crate::geometry::{Point, Point3};

// Type aliases for C++ compatibility
// Point.hpp: Vec2d is the floating-point 2D point type
// C++: using Pointfs = std::vector<Vec2d>;
pub use crate::geometry::PointF as Pointf;

// Point.hpp: Vec3d is the floating-point 3D point type
// C++: using Pointf3s = std::vector<Vec3d>;
pub use crate::geometry::Point3F as Pointf3;

// BoundingBox.hpp: Floating-point bounding box type aliases
pub use crate::geometry::BoundingBox3F as BoundingBoxf3;
pub use crate::geometry::BoundingBoxF as BoundingBoxf;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_scaling() {
        /// Test coordinate scaling round-trip
        /// Verify scale/unscale preserve values within epsilon
        let mm = 123.456;
        let scaled = scale(mm);
        let unscaled = unscale(scaled);
        assert!((mm - unscaled).abs() < EPSILON);
    }

    #[test]
    fn test_version() {
        /// Verify version string is available
        let v = version();
        assert!(!v.is_empty());
    }
}

/// `a * b + c` inside one C++ expression of plain numbers, which clang fuses on arm64 (`-ffp-contract=on`).
/// Gate: `SCALAR_FMA`.
#[inline]
pub fn fused(a: f64, b: f64, c: f64) -> f64 {
    if scalar_fma() {
        a.mul_add(b, c)
    } else {
        a * b + c
    }
}

/// [`fused`] for `float`.
#[inline]
pub fn fused_f32(a: f32, b: f32, c: f32) -> f32 {
    if scalar_fma() {
        a.mul_add(b, c)
    } else {
        a * b + c
    }
}

fn scalar_fma() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::faithful_gate("SCALAR_FMA"))
}
