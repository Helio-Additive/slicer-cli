//! What Snapmaker Orca's `src/libslic3r/libslic3r.h` and `libslic3r.cpp` set differently from Bambu Studio's.

/// Millimetres per unit of a scaled coordinate, libslic3r.cpp:3. A coordinate is 1 nm, ten times finer
/// than Bambu Studio's. The C++ holds it in a variable that only the desktop app changes, to 0.00001 for
/// a large printer; the command-line program never does.
pub const SCALING_FACTOR: f64 = 0.000001;

/// libslic3r.h:71: maximum line width is 5 times the nozzle diameter.
pub const MAX_LINE_WIDTH_MULTIPLIER: f32 = 5.0;

/// libslic3r.h:96 `#define scale_(val) ((val) / SCALING_FACTOR)`
#[inline]
pub fn scale_(val: f64) -> f64 {
    val / SCALING_FACTOR
}

/// libslic3r.h:97 `#define unscale_(val) ((val) * SCALING_FACTOR)`, and `unscale<double>()`, `unscaled()` of a
/// coordinate.
#[inline]
pub fn unscale_(val: f64) -> f64 {
    val * SCALING_FACTOR
}

/// Point.hpp `scaled<coord_t>(float v)`: `coord_t(v / float(SCALING_FACTOR))`, a division of floats.
#[inline]
pub fn scaled_coord_of_float(v: f32) -> i64 {
    (v / SCALING_FACTOR as f32) as i64
}

/// libslic3r.h:99 `#define SCALED_EPSILON scale_(EPSILON)`
#[inline]
pub fn scaled_epsilon() -> f64 {
    scale_(libslic3r::libslic3r::EPSILON)
}

/// libslic3r.h:88 `INSET_OVERLAP_TOLERANCE`
pub const INSET_OVERLAP_TOLERANCE: f64 = 0.4;
/// libslic3r.h:91 `EXTERNAL_INFILL_MARGIN`
pub const EXTERNAL_INFILL_MARGIN: f64 = 3.;
/// libslic3r.h:92 `BRIDGE_INFILL_MARGIN`
pub const BRIDGE_INFILL_MARGIN: f64 = 1.;

/// `std::sort(v.begin(), v.end(), less)` of libc++ over elements that are no plain values: the positions are sorted, then
/// the elements are put in that order.
pub fn std_sort<T>(v: &mut Vec<T>, mut less: impl FnMut(&T, &T) -> bool) {
    let mut order: Vec<usize> = (0..v.len()).collect();
    libslic3r::clipper::libcxx_sort(&mut order, &mut |a: &usize, b: &usize| less(&v[*a], &v[*b]));
    let mut elements: Vec<Option<T>> = std::mem::take(v).into_iter().map(Some).collect();
    v.extend(order.into_iter().filter_map(|i| elements[i].take()));
}
