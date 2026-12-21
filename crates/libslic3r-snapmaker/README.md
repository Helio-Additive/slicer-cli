# libslic3r-snapmaker

Only what Snapmaker Orca's `libslic3r` does differently from Bambu Studio's and OrcaSlicer's.
What the three engines share is in [`crates/libslic3r`](../libslic3r); nothing shared belongs here.

## Status

Slices, and is still switched off in the program: `slicer_cli-rust --engine snapmaker` refuses to slice until what is
listed below is done; use `slicer_cli-snapmaker` until then. `UNFINISHED_ENGINE=1` lets the run through, for work on the port.

Compared with Snapmaker Orca's own C++ at the pin (`references/SnapmakerOrca`, `bac6fd5`, Snapmaker Orca 2.4.1), 478 of
488 jobs are byte-identical, and so are 1,077 more jobs that each take one shipped Snapmaker machine, process or filament
preset. The jobs cover walls (classic and Arachne), every fill, ironing, supports (normal, tree, organic, Lightning),
brims, skirts, seams, one to four filaments with both prime towers, painted filaments, supports, seams and fuzzy skin,
mixed filaments (also in the Local-Z mode), and printing by object. Nearly all use the U1 with one process and change its
settings; a few use a printer of Bambu Lab.

The ten jobs that are not identical:

- two are refused by both programs with the same sentence;
- four make the C++ program crash, so there is nothing to compare with. This program refuses one, writes a file for
  two, and stops with a fault of its own in one (a random mix of Local-Z options), which is a defect of the port;
- four cannot be followed: in one the C++ output differs from run to run, and three print a raft below an object whose
  own filament is a mixed one, where the C++ reads past the end of three of its tables.

Twelve further preset jobs (four processes made for another printer, on three models) are refused by both programs with
the same sentence.

Some of the C++ output is not the same from one run to the next. Those jobs are compared with a build of the C++ in
which only the cause is fixed: ties between equal branches of tree supports (broken by address), painted top and bottom
layers (merged in the order of the threads), three members that are never set (printers of Bambu Lab only), and the
random numbers of fuzzy skin.

What is left:

- the fault in the one Local-Z job above;
- an object with painted filaments or fuzzy skin that also has several parts, modifiers or height ranges, which is refused;
- Snapmaker Orca projects (3MF) with their own settings;
- the command line's reports, compared again with a `slicer_cli-snapmaker` built from today's source.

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

`cargo test -p libslic3r-snapmaker` needs no C++. It checks the identity and the unit against the pin's `version.inc`,
`libslic3r.h` and `libslic3r.cpp`, when the submodule is checked out or `bun run diff` has fetched them, and the rules of
installing an engine. Everything else is compared with values that Snapmaker Orca's own C++ wrote into `tests/data/`: the option
table and the static classes line by line, the placeholder language, polygon clipping, `Print::apply`, `Print::validate`,
mixed filaments, the G-code processor. Beside each set of values is the program that wrote it (`gen.cpp`).
