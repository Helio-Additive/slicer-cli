# libslic3r-snapmaker

Only what Snapmaker Orca's `libslic3r` does differently from Bambu Studio's and OrcaSlicer's.
What the three engines share is in [`crates/libslic3r`](../libslic3r); nothing shared belongs here.

## Status

Slices, and is still switched off in the program: `slicer_cli-rust --engine snapmaker` refuses to slice until what is
listed below is done; use `slicer_cli-snapmaker` until then. `UNFINISHED_ENGINE=1` lets the run through, for work on the port.

Compared with Snapmaker Orca's own C++ at the pin (`references/SnapmakerOrca`, `4e2cec3`, Snapmaker Orca 2.4.3), 480 of
488 jobs are byte-identical, and so are 1,077 more jobs that each take one shipped Snapmaker machine, process or filament
preset. The jobs cover walls (classic and Arachne), every fill, ironing, supports (normal, tree, organic, Lightning),
brims, skirts, seams, one to four filaments with both prime towers, painted filaments, supports, seams and fuzzy skin,
mixed filaments (also in the Local-Z mode), and printing by object. Nearly all use the U1 with one process and change its
settings; a few use a printer of Bambu Lab.

The other eight jobs have no G-code to compare with:

- two are refused by both programs with the same sentence;
- six make the C++ program crash. This program refuses two of them and says which setting to change (a support printed
  with a mixed filament; a support left without a filament beside walls with a pattern of their own). It writes a file for
  four, all with a raft below mixed filaments, where the C++ takes the number of the mixed filament and reads past the
  end of its purge volumes (`get_extruders_order`, ToolOrdering.cpp); two of them crash in some runs only.

Projects are sliced from their model, part by part, as `Print::apply` and PrintObjectSlice.cpp do it: 78 more jobs with
several parts, modifiers, negative parts, height ranges, instances, painted parts and brims, whose settings come from
`--config`, are byte-identical too.

A Snapmaker Orca project (3MF) with its own settings is loaded over the engine's presets as `slicer_cli-snapmaker` loads
it, or as saved with `--project-settings-as-saved`. In 406 calls on projects made for the comparison (plain, `--slice` on
one and on every plate, `--config`, printers and settings the engine does not have, files of other programs, warnings and
refusals), 403 give the same G-code, exit status, error lines, events and `result.json`; the other three use flags
`slicer_cli-rust` does not take. `tests/rust-engine/snapmaker_projects.py` checks a selection.

Twelve further preset jobs (four processes made for another printer, on three models) are refused by both programs with
the same sentence.

The port follows 2.4.3 and still writes what 2.4.2 (`e8f1aa0`) and 2.4.1 (`bac6fd5`) wrote. Every change of 2.4.3 sits behind a
gate `PIN_4E2CEC3_<AREA>` and every change of 2.4.2 behind a gate `PIN_E8F1AA0_<AREA>` (the lists `PIN_4E2CEC3_GATES` and
`PIN_E8F1AA0_GATES` in `src/lib.rs`). With the first list at `0` the port is byte-identical with the C++ of `e8f1aa0`, with both
at `0` with that of `bac6fd5`: each time for 480 of the same 488 jobs and for the 1,077 preset jobs.

Some of the C++ output is not the same from one run to the next. Those jobs are compared with a build of the C++ in
which only the cause is fixed: ties between equal branches of tree supports (broken by address), painted top and bottom
layers (merged in the order of the threads), three members that are never set (printers of Bambu Lab only), and the
random numbers of fuzzy skin.

What is left: the flags `slicer_cli-snapmaker` takes and `slicer_cli-rust` does not, and the picture in the G-code.

The presets and tables of 2.4.3 are in a submodule of its source, so the program reads them from `resources/snapmaker` beside
it, as `slicer_cli-snapmaker` does. For a program built by cargo, make that folder once:

```sh
git submodule update --init --recursive references/SnapmakerOrca
cmake -DSOURCE=references/SnapmakerOrca -DDEST=target/resources/snapmaker -P cmake/snapmaker_resources.cmake
```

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
`calib.cpp`. At pins `7aff212` and `4e2cec3` it is about 13 MB (480 files, 74,393 lines added and 125,553 removed).
Write it again after either pin moves.

## Tests

`cargo test -p libslic3r-snapmaker` needs no C++. It checks the identity and the unit against the pin's `version.inc`,
`libslic3r.h` and `libslic3r.cpp`, when the submodule is checked out or `bun run diff` has fetched them, and the rules of
installing an engine. Everything else is compared with values that Snapmaker Orca's own C++ wrote into `tests/data/`: the option
table and the static classes line by line, the placeholder language, polygon clipping, `Print::apply`, `Print::validate`,
mixed filaments, the G-code processor. Beside each set of values is the program that wrote it (`gen.cpp`).

Where the C++ of `bac6fd5` writes something else, its file is kept as `<name>_pin_bac6fd5.<ext>`, or as
`<name>_pin_bac6fd5.lines.gz` with only the lines that differ, and `tests/pin_vectors/mod.rs` picks it by the gates: the tests
pass with all of them on and with all of them off.
