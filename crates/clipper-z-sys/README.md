# clipper-z-sys

The C++ original, kept as a test oracle. It is not part of `slicer_cli-rust`.

**What it wraps.** Bambu Studio's ClipperLib and ClipperLib_Z (the polygon
clipper with a Z tag on every point), plus the medial-axis entry point, behind
a C shim (`shim/`). The C++ sources are the copies in `vendor/`, built with
`CLIPPERLIB_INT32` as the engine builds them.

**What it is for.** Tests feed the same input to this crate and to the Rust
port in `crates/libslic3r` (`clipper.rs`, `clipper_z.rs`, `clipper_utils.rs`)
and require the same output. Ten test files of the engine use it
(`tests/clipper_*_native_parity.rs`, `medial_axis_native_parity.rs` and
others).

**Why it is test-only.** It is a `[dev-dependencies]` entry of the engine and
of nothing else, so cargo links it into test binaries only. Its `unsafe` FFI
calls and its need for a C++ compiler do not reach the shipped program.

**To build it** you need a C++17 compiler and the Eigen and Boost headers.
The build finds them through `EIGEN3_INCLUDE_DIR` and `BOOST_INCLUDE_DIR`, or
in `references/BambuStudio` (`git submodule update --init references/BambuStudio`).

Do not add it to `[dependencies]` of any crate.
