/// `std::sin(x)` and `std::cos(x)` of one argument, as `DoOffset` of ClipperLib
/// (clipper.cpp:3529-3530) and `ClipperOffset` of Clipper2 (clipper.offset.cpp) take them, in the order (sin, cos).
///
/// clang for macOS turns the two calls into one call of `__sincos_stret`, whose sine is not
/// always the one `sin` returns: one unit in the last place apart for about one argument in
/// 500 (the cosines are equal), which is enough to move a point of a round join
/// (`tests/clipper_offset_native_parity.rs` of the crate `libslic3r`, `sin_and_cos_of_one_call`). So on Apple targets
/// this calls `__sincos_stret` itself rather than leave it to the optimizer to merge
/// `x.sin()` and `x.cos()` the same way.
///
/// FIDELITY-NOTE: on the other targets this is `x.sin()` and `x.cos()`. Whether the Linux and
/// Windows builds of the C++ get the same bits from their C library there (`sincos` of
/// glibc, the two calls of the MSVC runtime) has not been tested.
#[inline]
pub fn sin_cos(x: f64) -> (f64, f64) {
    #[cfg(target_vendor = "apple")]
    {
        #[repr(C)]
        struct Double2 {
            sinval: f64,
            cosval: f64,
        }
        extern "C" {
            fn __sincos_stret(x: f64) -> Double2;
        }
        // SAFETY: `__sincos_stret` of libSystem takes a double and returns the two doubles by value.
        let r = unsafe { __sincos_stret(x) };
        (r.sinval, r.cosval)
    }
    #[cfg(not(target_vendor = "apple"))]
    {
        (x.sin(), x.cos())
    }
}
