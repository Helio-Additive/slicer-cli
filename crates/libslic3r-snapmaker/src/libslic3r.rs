//! What Snapmaker Orca's `src/libslic3r/libslic3r.h` and `libslic3r.cpp` set differently from Bambu Studio's.

/// Millimetres per unit of a scaled coordinate, libslic3r.cpp:3. A coordinate is 1 nm, ten times finer
/// than Bambu Studio's. The C++ holds it in a variable that only the desktop app changes, to 0.00001 for
/// a large printer; the command-line program never does.
pub const SCALING_FACTOR: f64 = 0.000001;

/// libslic3r.h:71: maximum line width is 5 times the nozzle diameter.
pub const MAX_LINE_WIDTH_MULTIPLIER: f32 = 5.0;
