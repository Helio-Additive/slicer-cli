# libslic3r-snapmaker

Only what Snapmaker Orca's `libslic3r` does differently from Bambu Studio's and OrcaSlicer's.
What the three engines share is in [`crates/libslic3r`](../libslic3r); nothing shared belongs here.

## Status

Not a slicer yet. `slicer_cli-rust` carries this crate and picks it with `--engine snapmaker`, and refuses to
slice with it until the port follows Snapmaker Orca; use `slicer_cli-snapmaker` until then. `UNFINISHED_ENGINE=1` lets the
run through, for work on the port.

Here today, from the pin (`references/SnapmakerOrca`, `bac6fd5`, Snapmaker Orca 2.4.1), each checked against the C++:

| File | What it is |
|-|-|
| `src/libslic3r_version.rs` | The names and the version |
| `src/libslic3r.rs` | The unit of a coordinate, `SCALING_FACTOR` |
| `src/print_config.rs`, `src/print_config/` | The option table, all 699 settings, and the static configuration classes. The files in the folder are written by `scripts/parity/engine_options.py snapmaker` |

What is left is the list in [`docs/parity/ENGINE_DIFFERENCES.md`](../../docs/parity/ENGINE_DIFFERENCES.md):
1,470 changed and 1,047 added functions. Where this crate does not answer yet, `libslic3r` does what Bambu Studio does.

## How it plugs in

`libslic3r` defines the trait `libslic3r::engine::Engine`: one method for each place where the
engines' sources differ. This crate implements it as `SnapmakerOrca`, and `libslic3r_snapmaker::install()`
makes a process slice as Snapmaker Orca, the way `libslic3r_bambu::install()` makes it slice as
Bambu Studio. A difference is ported in four steps, listed in
[`crates/libslic3r-bambu/README.md`](../libslic3r-bambu/README.md); the last is this crate's:
the body goes here, following Snapmaker Orca's source at the pin, with its file and lines.

## libslic3r.diff

What there is to port: Bambu Studio's C++ `libslic3r` against Snapmaker Orca's, each at the commit
this repository pins under `references/`.

```sh
bun run diff            # in this directory; writes libslic3r.diff
bun run diff:compiled   # the same, with each side's override-layer files (`libslic3r/<engine>/`) in place of the references' own
```

It needs Bun and git, and no `bun install`. A reference that is not checked out as a submodule is
fetched into `target/engine-sources/`: the pinned commit, and of its files only `src/libslic3r`.
Nothing under `references/` is written to. The script is `scripts/parity/libslic3r_diff.ts`.

`libslic3r.diff` is a `git diff` and is not committed. It applies to Bambu Studio's pin with
`git apply`; on a disk that ignores letter case add `--cached`, because `Calib.cpp` becomes
`calib.cpp`. At pins `56a57d0` and `bac6fd5` it is about 12 MB (470 files, 69,925 lines added and 118,609 removed).
Write it again after either pin moves.

## Tests

`cargo test -p libslic3r-snapmaker` checks the identity and the unit against the pin's `version.inc`,
`libslic3r.h` and `libslic3r.cpp`, when the submodule is checked out or `bun run diff` has fetched them, the
rules of installing an engine, and every line of the option table and of the static classes against
`tests/data/print_config_def.txt.gz`, which Snapmaker Orca's own C++ wrote
(`crates/libslic3r/tests/data/engine_print_config/gen.cpp`).
