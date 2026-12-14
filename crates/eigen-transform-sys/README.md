# eigen-transform-sys

The C++ original, kept as a test oracle. It is not part of `slicer_cli-rust`.

**What it wraps.** The real, header-only Eigen behind a C shim (`shim/`):
the float transform `libslic3r` applies to mesh vertices before slicing
(`make_trafo_for_slicing`), and a few native helpers the engine's tests
compare with (the AABB tree's ray casts, edge collapse).

**What it is for.** Tests feed the same input to this crate and to the Rust
ports (`crates/eigen-transform`, and the engine's `aabb_tree_indirect.rs`
and friends) and require the same bits. Six test files of the engine use it,
`tests/vertex_transform_native_parity.rs` among them.

**Why it is test-only.** It is a `[dev-dependencies]` entry of the engine and
of nothing else, so cargo links it into test binaries only. Its `unsafe` FFI
calls and its need for a C++ compiler do not reach the shipped program.

**To build it** you need a C++17 compiler and Eigen 3. The build finds Eigen
through `EIGEN3_INCLUDE_DIR`, `pkg-config eigen3`, or in
`references/BambuStudio/src/eigen`
(`git submodule update --init references/BambuStudio`). Results depend on the
Eigen version: `docs/rust-engine/README.md` names the one the recorded
numbers were taken with.

Do not add it to `[dependencies]` of any crate.
