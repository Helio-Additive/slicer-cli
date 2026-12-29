//! Clipper2 (`src/clipper2/Clipper2Lib` of Bambu Studio, version 1.5.2 as it pins it; `deps_src/clipper2`
//! of OrcaSlicer, version 2.0.1 with its own changes, is the same files where
//! `clipper_core::v2_0_1()` asks; [`set_v2_0_1`] picks one for the process),
//! ported file by file: `clipper_core.rs` is `include/clipper2/clipper.core.h`,
//! `clipper_engine.rs` is `include/clipper2/clipper.engine.h` and `src/clipper.engine.cpp`,
//! `clipper_offset.rs` is `include/clipper2/clipper.offset.h` and `src/clipper.offset.cpp`,
//! `clipper_h.rs` is `include/clipper2/clipper.h`.
//!
//! The engine compiles the library twice: as `namespace Clipper2Lib`, and through
//! `clipper2_z.cpp` with `USINGZ` as `namespace Clipper2Lib_Z`, where a point has a third
//! member `z` that the clipper carries from the input to the output and a callback sets at
//! intersections. There is one body of code here too: this module is `Clipper2Lib`, built
//! with `build_xy.rs`; `clipper2_z` compiles the same files a second time with
//! `build_xyz.rs`. As in the C++, the types of one build are not the types of the other.
//!
//! The tests `clipper2_engine_native_parity`, `clipper2_engine_z_native_parity`,
//! `clipper2_offset_native_parity` and `clipper2_offset_z_native_parity` hold
//! `Clipper64::execute`, `ClipperOffset::execute` and the helpers of clipper.core.h and
//! clipper.h equal, bit for bit, to the C++ built from the same sources: the test-only
//! exports `cz2_ref_xy_*` and `cz2_ref_z_*` of `clipper2-z-sys`, compiled from the engine's
//! pin.
//!
//! `clipper_rectclip.rs` is `include/clipper2/clipper.rectclip.h` and
//! `src/clipper.rectclip.cpp`, `clipper_minkowski.rs` is `include/clipper2/clipper.minkowski.h`.
//! `clipper2_rectclip_native_parity`, `clipper2_d_native_parity` and their `_z` twins hold
//! those, `ClipperD`, `ReuseableDataContainer64` and the `PathsD` interface equal to the same
//! reference.
//!
//! Not ported: `include/clipper2/clipper.export.h` (a C interface for other languages; no
//! file of the engine includes it and the engine's build does not compile it) and the
//! stream operators. The callers in the crate `libslic3r` are `clipper2_utils.rs` and
//! `clipper2_z.rs`; they reach `Clipper64`, `ClipperOffset` and clipper.h on `Path64`.

use std::sync::atomic::{AtomicBool, Ordering};

#[path = "build_xy.rs"]
mod clipper2_build;

pub mod clipper_core;
pub mod clipper_engine;
pub mod clipper_h;
pub mod clipper_minkowski;
pub mod clipper_offset;
pub mod clipper_rectclip;

pub mod clipper2_z;
mod sin_cos;

pub use sin_cos::sin_cos;

static V2_0_1: AtomicBool = AtomicBool::new(false);

/// Runs Clipper2 as OrcaSlicer builds it, version 2.0.1 with its changes, or as Bambu Studio pins it, 1.5.2, which is
/// what runs when nobody asks. A program links one of the two in the C++, so this is one choice for the whole process:
/// it is made once, before the first call.
pub fn set_v2_0_1(on: bool) {
    V2_0_1.store(on, Ordering::Relaxed);
}

pub use clipper_core::*;
pub use clipper_engine::*;
pub use clipper_h::*;
pub use clipper_minkowski::*;
pub use clipper_offset::*;
pub use clipper_rectclip::*;
