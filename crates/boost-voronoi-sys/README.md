# boost-voronoi-sys

The C++ original, kept as a test oracle. It is not part of `slicer_cli-rust`.

**What it wraps.** The real `boost::polygon` Voronoi builder behind a C shim
(`shim/`), compiled with `-O3` from the same Boost headers the C++ engine
uses, so its diagrams have the engine's exact floating-point results.

**What it is for.** Tests feed the same points and segments to this crate
and to the Rust port in `crates/boost-polygon-voronoi` and require the same
diagram: `tests/boost_polygon_voronoi_native_parity.rs` and
`tests/skeletal_trapezoidation_voronoi_parity.rs` of the engine, and its
example `voronoi_ab`.

**Why it is test-only.** It is a `[dev-dependencies]` entry of the engine and
of nothing else, so cargo links it into test binaries only. Its `unsafe` FFI
calls and its need for a C++ compiler do not reach the shipped program.

**To build it** you need a C++17 compiler and the Boost headers. The build
finds them through `BOOST_INCLUDE_DIR`, the CMake cache of a built engine
tree, or the system prefixes. Results depend on the Boost version:
`docs/rust-engine/README.md` names the one the recorded numbers were taken
with.

Do not add it to `[dependencies]` of any crate.
