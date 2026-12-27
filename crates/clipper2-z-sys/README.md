# clipper2-z-sys

The C++ original, kept as a test oracle. It is not part of `slicer_cli-rust`.

**What it wraps.** Clipper2 v1.5.2 (the version Bambu Studio pins), built
twice behind C shims (`shim/`): once with `USINGZ`, so every point carries a
Z value and the Z callback runs, and once without, as the engine does. The
build takes the sources from `references/BambuStudio/src/clipper2` when that
submodule is checked out, and from the copy in `vendor/` otherwise.

**What it is for.** Tests feed the same input to this crate and to the Rust
port in `crates/clipper2/` and require the same output:
the `*_native_parity` tests of that crate, and
`tests/clipper2_utils_native_parity.rs` of `libslic3r`.

**Why it is test-only.** It is a `[dev-dependencies]` entry of the engine
and of `clipper2` and of nothing else, so cargo links it into test binaries only. Its `unsafe` FFI
calls and its need for a C++ compiler do not reach the shipped program.

**To build it** you need a C++17 compiler. It reads no environment variable.

Do not add it to `[dependencies]` of any crate.
