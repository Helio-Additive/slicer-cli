//! What Bambu Studio's `src/libslic3r/libslic3r.h` sets and the other two engines set differently.

/// Millimetres per unit of a scaled coordinate, libslic3r.h:58. A coordinate is 10 nm.
pub const SCALING_FACTOR: f64 = 0.00001;
