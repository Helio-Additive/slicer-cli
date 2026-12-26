# libslic3r

Pretty simple, this is pure 1-to-1 rewrite of libslic3r in Rust, with no system dependencies we could run this in browser as WASM, lambda, etc...

## One core, three engines

This crate is the core: the code Bambu Studio, OrcaSlicer and Snapmaker Orca share. Where their
`libslic3r` differ it asks the trait `Engine` (`src/engine.rs`), which three small crates answer:

| Crate | Engine |
|-|-|
| [`libslic3r-bambu`](../libslic3r-bambu) | Bambu Studio |
| [`libslic3r-orca`](../libslic3r-orca) | OrcaSlicer. Its settings so far, does not slice yet |
| [`libslic3r-snapmaker`](../libslic3r-snapmaker) | Snapmaker Orca. Its settings so far, does not slice yet |

All three are in `slicer_cli-rust`, and `--engine bambu|orca|snapmaker` says which one a run slices as.
The three crates are built on this one, so it cannot name them: the program hands it the one chosen,
`libslic3r::engine::install`, before it slices. With none installed this crate refuses to answer. It began as a port of Bambu Studio alone, so most of what is specific
to Bambu Studio is still here. [`libslic3r-bambu`'s README](../libslic3r-bambu/README.md) has the
steps for moving a difference behind the trait.

This crate's own tests compare with Bambu Studio's output. They turn on its feature
`bambu-pin-engine`, which answers as that pin when no engine is installed. The developer programs in
`src/bin/` need it too: `cargo run -p libslic3r --features bambu-pin-engine --bin slicer-cli`.
