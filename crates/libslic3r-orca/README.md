# libslic3r-orca

Only what OrcaSlicer's `libslic3r` does differently from Bambu Studio's and Snapmaker Orca's.
What the three engines share is in [`crates/libslic3r`](../libslic3r); nothing shared belongs here.

## Status

Of 974 jobs, compared with OrcaSlicer's own C++ at `74449c7`, 929 are byte-identical and 43 are refused by both programs; the
two others have random fuzzy skin. The choice of a nozzle per layer (`--enable-filament-dynamic-map=1`) adds 81 jobs on printers
with several nozzles: 78 are byte-identical and three are refused by both programs, and `tests/rust-engine/nozzles_of_each_layer.py`
checks a selection. Of 118 jobs on belt printers 107 are byte-identical and 11 are refused by both programs. The calibration prints
are not compared yet. `slicer_cli-rust` carries this crate and picks it with `--engine orca`, and still
refuses to slice with it; use `slicer_cli-orcaslicer`. `UNFINISHED_ENGINE=1` lets the
run through, for work on the port.

Pellet printers are the exception to the pin: `slicer_cli-orcaslicer` is built with the changes of
`libslic3r/orcaslicer-pellet`, and so is this port. The gate `PELLET_PRINTERS=0` slices such a printer like any other. Of 77
jobs with the flow ramps, the heating zones, the cooling and the adaptive layers, 73 are byte-identical and two are refused by
both programs. The last two have the engine's own extrusion rate smoothing on (`max_volumetric_extrusion_rate_slope` without the
flow ramps): there the C++ program with these changes writes lines that only set a speed, which the C++ program without them does
not, and neither does this one. Two functions of the same name (`is_just_line_with_extrude_set_speed_tag`, in
PressureEqualizer.cpp and PelletPressureEqualizer.cpp) end up as one in that build; with both of them `static` the C++ gives what
this port gives. The infill of a layer in one path with its wall ribs (`single_path_mode`, `single_path_wall_ribs`) adds 280 jobs:
277 are byte-identical and three are refused by both programs. The supports of thick layers add 144: 124 are byte-identical and 20
are refused by both. `tests/rust-engine/pellet_printers.py` checks a selection.

Here today, from the pin (`references/OrcaSlicer`, `74449c7`, OrcaSlicer 2.5.4), each checked against the C++:

| File | What it is |
|-|-|
| `src/libslic3r_version.rs` | The names and the version |
| `src/libslic3r.rs` | The unit of a coordinate, `SCALING_FACTOR` |
| `src/print_config.rs`, `src/print_config/` | The option table, all 925 settings (43 of them from `libslic3r/orcaslicer-pellet`), and the static configuration classes. The files in the folder are written by `scripts/parity/engine_options.py orca` |

What is left is the list in [`docs/parity/ENGINE_DIFFERENCES.md`](../../docs/parity/ENGINE_DIFFERENCES.md):
2,111 changed and 2,535 added functions. Where this crate does not answer yet, `libslic3r` does what Bambu Studio does.

## How it plugs in

`libslic3r` defines the trait `libslic3r::engine::Engine`: one method for each place where the
engines' sources differ. This crate implements it as `OrcaSlicer`, and `libslic3r_orca::install()`
makes a process slice as OrcaSlicer, the way `libslic3r_bambu::install()` makes it slice as
Bambu Studio. A difference is ported in four steps, listed in
[`crates/libslic3r-bambu/README.md`](../libslic3r-bambu/README.md); the last is this crate's:
the body goes here, following OrcaSlicer's source at the pin, with its file and lines.

## libslic3r.diff

What there is to port: Bambu Studio's C++ `libslic3r` against OrcaSlicer's, each at the commit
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
`calib.cpp`. At pins `56a57d0` and `f92a7c0` it is about 16 MB (664 files, 135,972 lines added and 98,491 removed).
Write it again after either pin moves.

## Tests

`cargo test -p libslic3r-orca` checks the identity and the unit against the pin's `version.inc`,
`libslic3r.h` and `libslic3r.cpp`, when the submodule is checked out or `bun run diff` has fetched them, the
rules of installing an engine, and every line of the option table and of the static classes against
`tests/data/print_config_def.txt.gz`, which OrcaSlicer's own C++ wrote
(`crates/libslic3r/tests/data/engine_print_config/gen.cpp`).
