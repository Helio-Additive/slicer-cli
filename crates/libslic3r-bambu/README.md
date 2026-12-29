# libslic3r-bambu

Only what Bambu Studio's `libslic3r` does differently from OrcaSlicer's and Snapmaker Orca's.
What the three engines share is in [`crates/libslic3r`](../libslic3r); nothing shared belongs here.

## How it plugs in

`libslic3r` defines the trait `libslic3r::engine::Engine`: one method for each place where the
engines' sources differ. This crate implements it as `BambuStudio`, from Bambu Studio's source at
the pin (`references/BambuStudio`). A program calls `libslic3r_bambu::install()` once, before it
slices. `slicer_cli-rust` carries all three engines and installs the one `--engine` names, this one
when it is not given (`src/engine_choice.rs`). With no engine installed `libslic3r` refuses to answer.

## What is here today

The engine's identity, in `src/libslic3r_version.rs`: `SLIC3R_APP_NAME`, `SLIC3R_APP_KEY`,
`SLIC3R_VERSION`, `SLIC3R_APP_FULL_NAME`, `GCODEVIEWER_APP_NAME` and `GCODEVIEWER_APP_KEY`; and the
unit of a coordinate, in `src/libslic3r.rs`. For the option table and the static configuration classes it
hands out the ones in `crates/libslic3r`.

Everything else that is specific to Bambu Studio is still in `crates/libslic3r`, which began as a
port of Bambu Studio's `libslic3r` alone. It moves here one difference at a time, when another
engine's side of it is ported:

1. Take the difference from `docs/parity/ENGINE_DIFFERENCES.md`, and read it in
   `crates/libslic3r-orca/libslic3r.diff` or
   `crates/libslic3r-snapmaker/libslic3r.diff` (`bun run diff` in those crates writes them).
2. Add a method to `Engine`, named after the C++ it stands for.
3. Move the body `libslic3r` has, which follows Bambu Studio, into this crate, with its upstream
   file and lines. This step must not change a byte of `slicer_cli-rust`'s G-code. The port records
   (`scripts/parity/file_map.py`, `port_checklist.py`) read `crates/libslic3r/src` alone: teach them
   this crate when the first function they count moves.
4. Port the other engines' bodies from their pins into their crates.

## Tests

`cargo test -p libslic3r-bambu` checks the identity against the pin's `version.inc` and
`libslic3r.h`, and the rules of installing an engine.

A test recorded against Bambu Studio's output belongs to this crate. The ones written before the
split are still in `crates/libslic3r`, which runs them with this crate's identity: its feature
`bambu-pin-engine`, which only its own tests and developer programs turn on.
