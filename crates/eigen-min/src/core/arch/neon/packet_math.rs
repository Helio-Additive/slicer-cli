//! Eigen/src/Core/arch/NEON/PacketMath.h: the lane semantics of `pmin` / `pmax` (PropagateFast) on `Packet2d`
//! (`vminq_f64` / `vmaxq_f64`), `Packet4f` and `Packet2f` (`vminq_f32` / `vmin_f32`, `vmaxq_f32` / `vmax_f32`), the
//! AArch64 FMIN / FMAX instructions: a NaN operand is returned quieted (a signalling NaN first, then the first
//! operand), the two zeros order -0 < +0, otherwise the smaller / larger. The scalar `numext::mini` / `maxi`
//! (`std::min` / `std::max`) differ on both counts, so a coefficient's result depends on whether Eigen evaluates it in
//! a packet.

/// One lane of FMIN / FMAX for a float type, by its bits.
pub trait PacketLane: Copy + PartialOrd {
    /// The bit pattern.
    fn bits(self) -> u64;
    /// From a bit pattern.
    fn from_bits_u64(b: u64) -> Self;
    /// The quiet bit of a NaN.
    const QUIET: u64;
    /// The sign bit.
    const SIGN: u64;
    /// True for a NaN.
    fn is_nan_(self) -> bool;
}

impl PacketLane for f64 {
    fn bits(self) -> u64 {
        self.to_bits()
    }
    fn from_bits_u64(b: u64) -> Self {
        f64::from_bits(b)
    }
    const QUIET: u64 = 1 << 51;
    const SIGN: u64 = 1 << 63;
    fn is_nan_(self) -> bool {
        self.is_nan()
    }
}

impl PacketLane for f32 {
    fn bits(self) -> u64 {
        self.to_bits() as u64
    }
    fn from_bits_u64(b: u64) -> Self {
        f32::from_bits(b as u32)
    }
    const QUIET: u64 = 1 << 22;
    const SIGN: u64 = 1 << 31;
    fn is_nan_(self) -> bool {
        self.is_nan()
    }
}

/// FPProcessNaNs: the NaN result of a two-operand instruction, if an operand is a NaN.
#[inline]
fn process_nans<T: PacketLane>(a: T, b: T) -> Option<T> {
    let snan = |x: T| x.is_nan_() && x.bits() & T::QUIET == 0;
    let quiet = |x: T| T::from_bits_u64(x.bits() | T::QUIET);
    if snan(a) {
        Some(quiet(a))
    } else if snan(b) {
        Some(quiet(b))
    } else if a.is_nan_() {
        Some(a)
    } else if b.is_nan_() {
        Some(b)
    } else {
        None
    }
}

/// `pmin` lane (FMIN).
#[inline]
pub fn pmin_lane<T: PacketLane>(a: T, b: T) -> T {
    if let Some(n) = process_nans(a, b) {
        return n;
    }
    if a == b {
        // equal, or the two zeros: -0 if either is -0
        return T::from_bits_u64(a.bits() | (b.bits() & T::SIGN));
    }
    if a < b {
        a
    } else {
        b
    }
}

/// `pmax` lane (FMAX).
#[inline]
pub fn pmax_lane<T: PacketLane>(a: T, b: T) -> T {
    if let Some(n) = process_nans(a, b) {
        return n;
    }
    if a == b {
        // equal, or the two zeros: +0 unless both are -0
        return T::from_bits_u64(a.bits() & (b.bits() | !T::SIGN));
    }
    if a > b {
        a
    } else {
        b
    }
}

/// `numext::mini(a, b)` = `std::min(a, b)`: `(b < a) ? b : a`.
#[inline]
pub fn mini<T: PartialOrd>(a: T, b: T) -> T {
    if b < a {
        b
    } else {
        a
    }
}

/// `numext::maxi(a, b)` = `std::max(a, b)`: `(a < b) ? b : a`.
#[inline]
pub fn maxi<T: PartialOrd>(a: T, b: T) -> T {
    if a < b {
        b
    } else {
        a
    }
}
