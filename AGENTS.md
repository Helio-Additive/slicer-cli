# AGENTS.md

For coding agents working in this repository. Short and exact; the linked files
are the authority.

## What this is

A command-line slicer: one front end, three slicing engines. It ships three
programs, `slicer_cli` (Bambu Studio engine, source pin `7aff212`),
`slicer_cli-orcaslicer` (OrcaSlicer engine, pin `74449c7`) and
`slicer_cli-snapmaker` (Snapmaker Orca engine, a Snapmaker fork of OrcaSlicer,
pin `4e2cec3`), for Linux x86_64,
Linux arm64, macOS arm64 and Windows x86_64. Flags that share a name with the desktop apps'
own command lines behave the same way.

A fourth program is in progress and is not packaged: `slicer_cli-rust`, a Rust
port of the Bambu Studio engine and front end (`crates/` and the `.rs` files of `src/`, built by cargo). Its G-code does not
match `slicer_cli`'s yet. Its own section is "The Rust engine" below;
[docs/rust-engine/README.md](docs/rust-engine/README.md) is the authority for it.

Read first, and change here rather than copy: [README.md](README.md),
[CONTRIBUTING.md](CONTRIBUTING.md), [docs/cli-reference.md](docs/cli-reference.md),
[docs/building.md](docs/building.md), `.github/workflows/slicer-cli-ci.yml`
(the full, tested recipe), `CMakeLists.txt`.

## Layout

| Path | What it is |
|-|-|
| `src/` | Command-line sources and headers, listed below |
| `libslic3r/bambustudio/`, `libslic3r/orcaslicer/`, `libslic3r/snapmaker/` | The override layer: files that replace engine source of the same relative path |
| `references/BambuStudio`, `references/OrcaSlicer`, `references/SnapmakerOrca` | The pinned engine submodules. Read-only, upstream as-is |
| `tests/` | The test scripts, run against built or packaged programs |
| `docs/` | `cli-reference.md` (every flag, outputs, `result.json`, event lines, return codes), `building.md` |
| `ci/` | vcpkg overlay port and patches the build applies |
| `Cargo.toml`, `src/*.rs`, `crates/` | The root Rust CLI package builds `slicer_cli-rust` and `slicer-parity`; its `.rs` files sit in `src/` beside the C++ command-line sources. The engine lives in `crates/libslic3r` (crate `libslic3r`); `crates/libslic3r-bambu`, `-orca` and `-snapmaker` hold only what each engine does differently. The four `*-sys` crates supply native test oracles. |
| `scripts/parity/`, `tests/rust-engine/`, `docs/rust-engine/` | The Rust engine's scoring scripts, tests and job configs, and records |
| `.github/workflows/slicer-cli-ci.yml` | Build, test, package, release |

The build picks its engine with the CMake cache variable `ENGINE`
(`-DENGINE=bambu` default, `-DENGINE=orca`, `-DENGINE=snapmaker`;
`CMakeLists.txt`), which defines `ENGINE_BAMBU`, `ENGINE_ORCA`, or
`ENGINE_ORCA` and `ENGINE_SNAPMAKER` together for the front-end blocks: the
Snapmaker build is an OrcaSlicer build, and `ENGINE_SNAPMAKER` marks what only
it does. The Bambu Studio and OrcaSlicer engines build a program called
`slicer_cli`, and packaging renames the OrcaSlicer one; the Snapmaker engine
builds `slicer_cli-snapmaker`.

## Where things live

The slice driver owns one `RunState`. Loading fills `LoadedProject` (model, project facts and plate data) and `RunSettings` (the merged base and flag overrides).
`RunPlatePlan` holds grid origins and instance membership. Preparation saves its configuration and carried outcome in `PlatePreparation`.
`PlateWarnings` holds diagnostics across the check pass. `RunPipeProgress` tracks the progress announcements already sent.
`RunActionOutputs` tracks actions run and output paths reserved. Each plate has its own working configuration and `PlateOutcome` for reporting.

| File in `src/` | Responsibility |
|---|---|
| `main.cpp` | Dispatch startup, parsing, validation and run modes |
| `cli_command_line.cpp` | Parse arguments, build the flag table and print help |
| `cli_command_line.hpp` | Parser entry points and mode arguments |
| `cli_options.hpp` | Parsed flags, input files, requested actions and compatibility switches |
| `cli_flag_support.cpp` | Select the refusal sentence for an unsupported flag |
| `cli_flag_support.hpp` | Engine-specific flag support lookup |
| `cli_list_flags.cpp` | Write the flag catalog to stdout |
| `cli_list_flags.hpp` | Flag catalog command |
| `cli_list_settings.cpp` | Write the engine's setting definitions to stdout |
| `cli_list_settings.hpp` | Settings catalog command |
| `cli_gcode_timing.cpp` | Read existing G-code and report the engine's time estimates |
| `cli_gcode_timing.hpp` | G-code timing command and result contract |
| `cli_file_info.cpp` | Read a model for the file information command |
| `cli_file_info.hpp` | File information entry point |
| `cli_engine_info.cpp` | Inspect project object IDs and report the engine information |
| `cli_engine_info.hpp` | Engine information and object ID lookups |
| `calib_args.cpp` | Parse calibration arguments and build pressure advance pattern geometry |
| `calib_args.hpp` | Calibration mode and pattern interface |
| `cli_layout_command.cpp` | Read a layout request and dispatch the layout command |
| `cli_layout_command.hpp` | Layout command entry points |
| `layout_plan.cpp` | Solve layout plans and serialize placement candidates |
| `layout_plan.hpp` | Versioned layout request, capabilities and candidate types |
| `layout_spike.cpp` | Run the standalone layout experiment |
| `arrange_harness.cpp` | Build the standalone arrange experiment from engine profiles |
| `startup_logging.cpp` | Silence engine startup logs before command dispatch |
| `standalone_stubs.cpp` | Supply headless implementations of engine GUI hooks |
| `cli_slice_run.cpp` | Drive the prepare, check and slice passes and collect their outcomes |
| `cli_startup.cpp` | Parse startup options, dispatch information and layout modes, validate slice inputs |
| `cli_startup.hpp` | Declare the startup steps that main calls |
| `cli_slice_run.hpp` | Slice run entry point |
| `cli_run_context.hpp` | Run-wide options, preset cache, assemble list, downward checks and staging paths |
| `cli_slice_state.hpp` | Ownership of the project, settings, plan, preparation, warnings, pipe and action outputs |
| `cli_load_project_archive.cpp` | Read the project archive, rebase desktop presets and recover its plate layout |
| `cli_load_project_archive.hpp` | Archive load inputs, project facts and plate layout outputs |
| `cli_load_slice_inputs.cpp` | Load models and projects, merge settings and validate inputs before preparation |
| `cli_load_slice_inputs.hpp` | Input classification and per-load settings and substitutions |
| `cli_project_archive.cpp` | Read ZIP members, count plates and check file versions |
| `cli_project_archive.hpp` | Archive member and version checks |
| `cli_project_settings.cpp` | Read raw project, object and part settings from the archive |
| `cli_project_settings.hpp` | Raw settings types and project readers |
| `cli_project_values.cpp` | Translate project values and record warnings or refusals |
| `cli_project_values.hpp` | Value conversion results for one settings scope |
| `cli_project_load.cpp` | Restore the project's prime tower placement and describe replaced settings |
| `cli_project_load.hpp` | Desktop project load helpers |
| `cli_model_load.cpp` | Read geometry files and place loaded objects on the bed |
| `cli_model_load.hpp` | File classification, load result and placement interface |
| `cli_assemble.cpp` | Read the assemble list and build its plates and models |
| `cli_assemble.hpp` | Assemble list, plate and object types |
| `cli_load_settings.cpp` | Merge machine, process and filament files and updated presets |
| `cli_load_settings.hpp` | Project facts and the settings merge result |
| `cli_named_presets.cpp` | Resolve named presets, apply file inheritance and cache preset settings |
| `cli_named_presets.hpp` | Named preset and file inheritance entry points |
| `cli_presets_catalog.cpp` | `--presets-catalog`: every printer, process and filament preset from one load, with each printer's `--list-presets --printer` report |
| `cli_presets_catalog.hpp` | Preset catalog command and format version |
| `cli_user_presets.cpp` | `--user-presets`: a person's preset files, export archives and folders, imported with the engine's own import over the system presets; missing parents refused, name clashes reported |
| `cli_user_presets.hpp` | User preset import, the startup check and the parent lookup for settings files |
| `desktop_presets.cpp` | Apply desktop printer and filament selection rules to the preset bundle |
| `desktop_presets.hpp` | Desktop preset selection interface |
| `cli_printer_catalog.cpp` | Look up printers across the three engines' packaged profiles |
| `cli_printer_catalog.hpp` | Engine fit and printer model lookup types |
| `cli_preset_staging.cpp` | Stage profile trees, mark their ownership and configure engine resources |
| `cli_preset_staging.hpp` | Preset staging and engine resource interface |
| `cli_json_config.cpp` | Read JSON overrides and detect explicit nozzle maps in input files |
| `cli_json_config.hpp` | JSON loading and nozzle map provenance queries |
| `cli_percent_widths.cpp` | Convert percentage line widths in an input 3MF for the Bambu Studio engine |
| `cli_percent_widths.hpp` | Temporary rewritten project and refusal details |
| `cli_filament_config.cpp` | Build filament defaults and align configuration vectors with the roster |
| `cli_filament_config.hpp` | Filament configuration and nozzle mapping helpers |
| `cli_filament_map.cpp` | Validate the command-line filament-to-nozzle mapping |
| `cli_filament_map.hpp` | Filament map validation result |
| `cli_nozzle_diameter.cpp` | Populate and validate nozzle diameter choices per filament |
| `cli_nozzle_diameter.hpp` | Mixed nozzle diameter helpers |
| `cli_nozzle_options.cpp` | Apply nozzle and filament grouping options |
| `cli_nozzle_options.hpp` | Nozzle and grouping flag interface |
| `cli_setting_overrides.cpp` | Apply command-line values to the active configuration |
| `cli_setting_overrides.hpp` | Setting override interface |
| `cli_legacy_gcode.cpp` | Normalize legacy placeholders and identify unsupported custom G-code tokens |
| `cli_legacy_gcode.hpp` | Placeholder conversion and lookup interface |
| `cli_layer_ranges.cpp` | Fill missing layer heights for model height ranges |
| `cli_layer_ranges.hpp` | Layer range normalization interface |
| `cli_plate_settings.cpp` | Overlay plate and flag settings, nozzle maps and retained tower positions |
| `cli_plate_settings.hpp` | Per-plate configuration and manual map checks |
| `cli_check_downward.cpp` | Check plate sizes and printer compatibility for the downward check |
| `cli_check_downward.hpp` | Downward-check inputs and plate outcome |
| `cli_slice_plate.cpp` | Apply plate settings, transform, arrange and check objects before printing |
| `cli_slice_plate.hpp` | Single-plate preparation and slicing entry point |
| `cli_plate_plan.cpp` | Build the grid, instance membership and wipe tower positions across plates |
| `cli_plate_plan.hpp` | Project plan, scene bounds and grid origin interface |
| `cli_arrange_geometry.cpp` | Build exclusion polygons and derive extruder use for arrangement |
| `cli_arrange_geometry.hpp` | Geometry and extruder queries used by arrangement |
| `cli_plate_arrange.cpp` | Check bed bounds, move objects to a new bed and arrange plate instances and towers |
| `cli_plate_arrange.hpp` | Plate fit, clearance, arrangement and tower sizing interface |
| `cli_plate_scope.cpp` | Temporarily expose one plate's model instances in plate coordinates |
| `cli_plate_scope.hpp` | Scoped plate membership and coordinate restoration |
| `cli_run_steps.cpp` | Run ordered transforms and model actions and validate their arguments |
| `cli_run_steps.hpp` | Action phases, step outcomes and slice cache paths |
| `cli_orient_report.cpp` | Read the orientations the engine's Auto Orient weighs from its log lines, as one event |
| `cli_orient_report.hpp` | Orientation report entry point |
| `cli_import_positions.cpp` | `--import-positions`: place a project's objects from a positions file the desktop exported (Bambu Studio build) |
| `cli_import_positions.hpp` | Positions file entry point |
| `cli_simplify.cpp` | Reduce meshes and report simplification warnings |
| `cli_simplify.hpp` | Mesh simplification entry points |
| `cli_repetitions.cpp` | Duplicate and arrange the requested plate copies |
| `cli_repetitions.hpp` | Repetition result and arrangement callback |
| `cli_snapmaker.cpp` | Apply Snapmaker Orca printer switch, filament, paint and tower rules |
| `cli_snapmaker.hpp` | Snapmaker Orca profile and plate rule interface |
| `cli_plate_print.cpp` | Apply the prepared plate to the engine, validate, process and export G-code |
| `cli_plate_print.hpp` | Prepared plate inputs, action checks and pipe progress steps |
| `cli_pipe.cpp` | Send progress and warnings to the named Linux pipe |
| `cli_pipe.hpp` | Progress pipe lifecycle and messages |
| `cli_engine_events.cpp` | Translate engine substitutions, warnings and validation results into events |
| `cli_engine_events.hpp` | Engine diagnostic event adapters |
| `cli_events.hpp` | Structured event writer |
| `diagnostic_output.hpp` | Write each diagnostic record as one synchronized stream operation |
| `cli_failure_reason.cpp` | Build the explanation for a failed plate |
| `cli_failure_reason.hpp` | Plate failure reason helpers |
| `cli_plate_report.cpp` | Collect plate statistics and data for project export |
| `cli_plate_report.hpp` | Plate statistics and export capture interface |
| `cli_slice_export.cpp` | Check output path conflicts and write the sliced project archive |
| `cli_slice_export.hpp` | Output reservation and sliced project export interface |
| `cli_plate_pictures.cpp` | Decide which plates of an exported project get pictures, draw them, and the G-code thumbnails |
| `cli_plate_pictures.hpp` | Plate pictures for the 3MF writer and the G-code thumbnail callback |
| `cli_gl_context.cpp` | The OpenGL context: a hidden GLFW window on macOS and Windows, EGL surfaceless (libEGL opened at run time) on Linux |
| `cli_gl_context.hpp` | GL context entry points |
| `plate_pictures/plate_pictures_port.hpp` | What each engine's picture port gives the front end |
| `plate_pictures/bambu/`, `plate_pictures/orca/`, `plate_pictures/snapmaker/` | Each engine's own picture code, copied from its GUI (`GLCanvas3D` thumbnail functions, `3DScene` volumes, `Camera`, `OpenGLManager`, `GLShadersManager`, `GLModel`) without wxWidgets, and its CLI's picture steps (`plate_pictures.cpp`); every block names its upstream lines. Compiled only for its own `ENGINE`. Headers come from the engine's `slic3r/GUI` in place |
| `plate_pictures/include/GL/glew.h` | Maps the GLEW names the copied Bambu Studio and Snapmaker Orca files use onto glad (OrcaSlicer's loader, used by all three) |
| `cli_result_json.cpp` | Serialize run and plate outcomes and protect the result path |
| `cli_result_json.hpp` | Plate outcome, result codes and result writer interface |
| `cli_run_cleanup.cpp` | Create and detach model backup paths and sweep stale staging folders |
| `cli_run_cleanup.hpp` | Backup path and scoped detachment interface |
| `cli_staging_folders.cpp` | Track and remove a run's staging folders |
| `cli_staging_folders.hpp` | Run-owned staging folder inventory |

## Build and test

One engine per build tree; build three times for all three. Build per operating system and
engine by [docs/building.md](docs/building.md): its "Dependencies" and "Configure
and build" sections carry the pinned versions, the per-platform recipe and the
prefix each engine needs. The tested recipe is the `Build & Test` job of
`.github/workflows/slicer-cli-ci.yml`, in steps `Install dependencies (macOS)`,
`Install dependencies (Linux)`, `Install dependencies (Windows)`, `Configure
(macOS / Linux)`, `Configure (Windows)` and `Build`.

The job and step names quoted below are those in that workflow, with the
`${{ matrix.* }}` suffix left off where a name is parameterised. Every build and
test job is skipped on a draft pull request (`github.event.pull_request.draft ==
false`), so mark a PR ready for review before reading its checks. A change that
touches only markdown other than `README.md`, or files under `docs/`, starts no
CI run: both triggers carry an ordered `paths` filter that excludes `**/*.md`
and `docs/**` and re-includes `README.md`, which the packages, CPack and the
install rules copy. `LICENSE` and `NOTICE` are never excluded, for the same
reason.

Tests. The build-tree tests take the program the build produced; CI runs them on
Linux and macOS, never on Windows, in steps `Run structured-diagnostics event
tests`, `Run feature-exclusion regression tests`, `Test diagnostic transport`,
`Run nozzle-map provenance regression tests (bambu)`, `Run --filament-map tests`
and `Run official command-line parity check`:

```sh
bash tests/test_diagnostic_events.sh build/slicer_cli        # engine read from the binary
bash tests/test_excluded_features.sh build/slicer_cli
python3 tests/test_diagnostic_transport.py                   # no arguments; compiles its own probe
bash tests/test_nozzle_map_provenance.sh build/slicer_cli    # Bambu build only
bash tests/test_filament_map_flag.sh build/slicer_cli        # engine read from the binary
python3 tests/test_official_cli_parity.py build/slicer_cli   # any build; reads references/
```

The package tests take the packaged programs, from the `Package` job (macOS and
Windows) and the `Package - Linux-x86_64` and `Package - Linux-arm64` jobs. Linux keeps them in `bin/` (step
`Assemble and validate Linux package`); macOS (step `Assemble + validate package
(macOS arm64)`) and Windows (step `Assemble + validate package (Windows x86_64)`)
put them at the package root, with `.exe` on Windows:

```sh
# every OS, the first two programs, in that order
bash tests/test-complete-slice-path.sh <slicer_cli> <slicer_cli-orcaslicer>
# macOS and Windows; the second and third programs are optional
bash tests/test-packaged-slice.sh <slicer_cli> [<slicer_cli-orcaslicer> [<slicer_cli-snapmaker>]]
# every OS; the second and third programs are optional
bash tests/test-unknown-setting-names.sh <slicer_cli> [<slicer_cli-orcaslicer> [<slicer_cli-snapmaker>]]
# every OS; the second and third programs are optional
bash tests/test-printer-change.sh <slicer_cli> [<slicer_cli-orcaslicer> [<slicer_cli-snapmaker>]]
bash tests/test-project-inputs.sh <slicer_cli> [<slicer_cli-orcaslicer> [<slicer_cli-snapmaker>]]
# every OS; every program given is tested (CI gives all three)
bash tests/test-user-presets.sh <slicer_cli> <slicer_cli-orcaslicer> <slicer_cli-snapmaker>
bash tests/test-error-messages.sh <slicer_cli> <slicer_cli-orcaslicer> <slicer_cli-snapmaker>
python3 tests/test_presets_catalog.py <slicer_cli> <slicer_cli-orcaslicer> <slicer_cli-snapmaker>  # --all: every printer
# macOS only; both programs required
bash tests/test_list_settings.sh <slicer_cli> <slicer_cli-orcaslicer>
# Linux package only; takes the package root and checks the bin/ layout
bash tests/test-portable-bundle.sh <package root>
```

`tests/test-complete-slice-path.sh` covers the Bambu Studio and OrcaSlicer engines: the flags, plate type
rules, model formats, `result.json` and exported projects. Flags and outputs are
documented in [docs/cli-reference.md](docs/cli-reference.md); a first build
compiles about 1,500 engine files.

## Rules

- **Plate pictures are the engines' own renderers.** A change to how a
  picture is drawn goes into the copy in `src/plate_pictures/<engine>/`, as
  an edit marked `slicer-cli:` against its upstream lines; an engine bump
  copies the files again from the new pin with `scripts/plate_pictures/`
  (run from the repository root; they assert every range and edit still
  matches), and by hand for the Bambu Studio files they do not make. No
  renderer of slicer-cli's own.
- **Never edit anything under `references/`.** The pinned engine sources stay
  byte-identical upstream so an engine bump stays easy. A `libslic3r` fix goes
  in the override layer — a file at the same relative path under
  `libslic3r/bambustudio/`, `libslic3r/orcaslicer/` or `libslic3r/snapmaker/`, which CMake compiles in
  place of the engine's file ([CONTRIBUTING.md](CONTRIBUTING.md), "Engine
  source"; docs/building.md, "The override layer") — or in the front end.
  An override freezes its file at the commit it was taken from; a bump has to
  re-apply the change to the new file.
- **Port, don't invent.** Behaviour follows the desktop app's code at the
  pinned references. A commit that ports behaviour cites the upstream file and
  line numbers (`BambuStudio.cpp 1234`, `OrcaSlicer.cpp 1234`).
- **All engines, all three operating systems, every change.** No single-OS or
  single-engine code path. Where the engines differ, follow each engine's own
  code and say which one a line applies to; engine-only code is guarded by
  `#ifdef ENGINE_ORCA` / `#ifndef ENGINE_ORCA`, and Snapmaker-only code by
  `#ifdef ENGINE_SNAPMAKER` (in `src/cli_snapmaker.cpp` where it is more than a
  branch). A change for the Snapmaker build must leave the other two programs'
  output as it was.
- **New behaviour gets a new flag; an existing flag keeps its meaning.** What
  the program prints — messages, event kinds and tags, `result.json` keys,
  return codes — is read by other programs: add, never change.
- **A change to what an existing call does is allowed when it is right, and
  it does not go alone.** A defect is fixed without a flag. When a fix, or a
  decision of the owner, changes the result of a call that worked before, the
  PR says so under "Changed on purpose", gives the flag that brings the old
  result back when there is one, and states that the programs that call
  slicer-cli get their own PRs for it before they use the release that
  carries the change.
- **A project loads the way its desktop app loads it, on all three programs.**
  Each app keeps the settings the maker changed and takes every other value
  from the preset it has today, for its own projects too.
  `--project-settings-as-saved` slices the saved copy. A step an app does on
  load is checked in all three apps' source before it is ported for one.
- **slicer-cli takes what the official programs take, and what their apps'
  screens choose.** On an engine update, list every setting each official
  command line reads from the flags (`m_extra_config`) and every choice the
  app's screens offer in the area that changed, and port each one, for all
  three engines. A setting an official command line handles may be refused as
  a flag only with the repository owner's agreement, listed with its reason in
  `tests/official-cli-refused-settings.json`;
  `tests/test_official_cli_parity.py` fails on any other such refusal. "The
  engine derives it" is not a reason.
- **Refusals are clear sentences that say what to do**, and name the program
  that fits when the other engine does (`src/cli_flag_support.cpp`): a flag a
  program does not take is refused by name, before anything loads, and points
  at `slicer_cli`, `slicer_cli-orcaslicer` or `slicer_cli-snapmaker` as appropriate.
- **A test proves its fix:** it fails before the change and passes after.
- **A pull request says what it covers** (`.github/pull_request_template.md`):
  the engine versions it was tested on, one line for each of the three engines
  (changed, refused or not relevant, and why) and one for each system (tested
  or not, and where). The `PR description` check fails when a section is missing.
- **No machine-specific paths, hostnames or internal names** in code, docs or
  commits. This repository is public.
- C++17, the engine's conventions. New command-line code goes in its own
  `src/cli_*.cpp`, not in `src/main.cpp`.

## The Rust engine

`crates/libslic3r` is a line-by-line port of Bambu Studio's `libslic3r`; the
aim is G-code byte-identical to `slicer_cli` for the same job. Nothing in the
CMake build depends on it, and no flag, default, sentence or schema of the three
C++ programs changes for it. Read
[docs/rust-engine/README.md](docs/rust-engine/README.md) before working on it:
build, fixtures, the parity workflow, the scores, and what the port still has to
catch up with.

```sh
cargo build -p slicer-cli-rust        # target/debug/slicer_cli-rust and slicer-parity
cargo test -p slicer-cli-rust
bash tests/rust-engine/test_slicer_cli_rust.sh target/debug/slicer_cli-rust
cargo test -p libslic3r-bambu -p libslic3r-orca -p libslic3r-snapmaker
cargo test --workspace --no-run       # the engine's tests compile; their status is in HANDOFF.md
# one job through slicer_cli and the Rust engine, then the score
COMPARE_KEEP_DIR=<dir> target/debug/slicer-parity compare --config tests/rust-engine/configs/<job>.jsonnet
python3 scripts/parity/seq_parity.py <dir>/rust.gcode <dir>/bambu.gcode
```

Rules for it, on top of the ones above:

- **The port follows the C++ at the pin**: same functions, order, names in
  snake_case, control flow, constants, rounding and tolerances. Where the
  override layer carries a `libslic3r` file, that file is the one to follow:
  it is what `slicer_cli` compiles. Cite the
  upstream file and line in the code and the commit. No stubs: a unit that
  cannot be finished is marked `partial` in `crates/libslic3r/PORT_LEDGER.json`
  with what blocks it. Read `docs/rust-engine/PORTING_PATTERNS.md` before
  touching geometry.
- **Where the three engines differ, the shared code asks**: `crates/libslic3r`
  calls the trait `Engine` (`src/engine.rs`), and `crates/libslic3r-bambu`,
  `-orca` and `-snapmaker` answer from their own source at the pin. All three are in
  `slicer_cli-rust`; `--engine bambu|orca|snapmaker` picks one (`src/engine_choice.rs`), and the two
  the port does not follow yet are refused. What they still need is
  `docs/parity/ENGINE_DIFFERENCES.md` (`python3 scripts/parity/engine_functions.py`; `--check`); their
  option tables are written by `scripts/parity/engine_options.py`. Nothing
  shared goes in those three, and no `if` on an engine's name goes in the
  shared crate. Their READMEs give the steps. `bun run diff` in
  `crates/libslic3r-orca` or `-snapmaker` writes the C++ difference,
  `libslic3r.diff`; run it again after a pin moves.
- **Behaviour changes land behind an env gate**, so the earlier arm can be
  reproduced byte for byte (`crates/libslic3r/src/lib.rs`):
  `faithful_gate("NAME")` is on unless `NAME=0`; `opt_in_gate("NAME")` is off
  unless `NAME=1`, for work that is faithful but lowers a score until its
  counterpart lands; `probe_enabled("NAME")` is for diagnostics only and must
  never change output.
- **Localize before fixing**: dump the same intermediate from both engines and
  find the first stage that differs.
- **Two sources of work**: the G-code difference (the parity workflow) and the source map,
  `docs/rust-engine/FILE_MAP.md`, which pairs every libslic3r file with its Rust file and lists per function
  what is missing, what exists only in Rust and how closely the body follows. A round takes from both: the
  biggest gaps of the map on the path the fixtures run through first, then supports and the rest. Regenerate
  the map in every round that touches the port (`python3 scripts/parity/file_map.py`; `--check` tells whether
  the committed copy is current) and commit it with the round.
- **The checklist is where work is chosen from**: `docs/parity/PORT_CHECKLIST.md` lists every C++ file of
  `libslic3r` with its classes and functions, the Rust file each maps to and a status (not started, partial,
  ported, verified), with the overall percentage at the top. The aim is a Rust file for every C++ file, with
  the same function, type and method names and the same logic, and no FFI shim left. Regenerate it in every
  round (`python3 scripts/parity/port_checklist.py`; `--check`) and commit it with the round. A function is
  *verified* only with evidence, recorded in `scripts/parity/port_checklist_verified.json`: a twin probe that
  agreed with the C++ over a fixture, or a test that compares with C++ output. A function the mechanical
  estimate undervalues counts as *ported* once a round has read it side by side with the C++
  (`scripts/parity/port_checklist_reviewed.json`). The fixtures' byte parity and
  the engine tests are how a round's work is checked.
- **A Rust file is named after the C++ file it ports**, word for word, in snake_case. The map flags the
  ones that are not.
- **A round states its scores**: commits are `R<round>: <what>` with the
  in-order score of every fixture before and after. A round that finds nothing
  is still logged in `docs/rust-engine/parity/`, so it is not chased again.
- **Do not lower a fixture's score.** The scores depend on the Eigen and Boost
  headers the shims are built with; use the ones docs/rust-engine/README.md
  names when comparing with recorded numbers.
- `slicer_cli-rust` refuses, by name, every flag it does not take. A flag it
  gains must behave as the same flag of `slicer_cli` does.

## Releases

Tags are `slicer-cli/v<version>`; the `.github/workflows/slicer-cli-ci.yml` job
`Publish slicer-cli release assets` publishes them. Contributors do not tag or
publish.

Everything else — the CLA, what is and is not accepted, style — is in
[CONTRIBUTING.md](CONTRIBUTING.md).
