# The Rust engine

`crates/libslic3r` (crate `libslic3r`) is a line-by-line Rust port of Bambu
Studio's C++ `libslic3r`. The aim is G-code byte-identical to `slicer_cli` for
the same job. It is not there: the scores are below. `slicer_cli-rust` is the
program built from it; it is not packaged.

## What is here

| Path | What it is |
|-|-|
| `crates/libslic3r/` | The port, and the code the three engines share. `src/` mirrors libslic3r's file layout. `src/engine.rs` has the trait `Engine`, which it asks wherever the engines differ. `HANDOFF.md` has the test status |
| `crates/libslic3r-bambu/`, `libslic3r-orca/`, `libslic3r-snapmaker/` | Only what each engine does differently: one implementation of `Engine` each. Snapmaker Orca's has that engine's own `Print`, walls, fills, supports, G-code and configuration; OrcaSlicer's has its names and version, its unit of a coordinate, its option table and its static configuration classes; what is specific to Bambu Studio is still in `crates/libslic3r`. All three are in `slicer_cli-rust`; see "Choosing the engine". `bun run diff` in the last two writes `libslic3r.diff`, Bambu Studio's C++ against that engine's |
| `docs/rust-engine/FILE_MAP.md` | Every libslic3r source file and its Rust file, function by function: what is missing, what exists only in Rust, and an estimate of how closely each body follows. Written by `scripts/parity/file_map.py` |
| `crates/eigen-transform/` | Safe Rust port of the affine Eigen operations used to transform mesh vertices and compose transforms during slicing |
| `crates/boost-polygon-voronoi/` | Safe Rust port of the Boost.Polygon point and segment Voronoi builder. The engine uses it for Arachne and medial-axis geometry |
| `crates/libcxx-sort/` | Safe Rust port of libc++ comparator sorting and its heap fallback. The engine's polygon sweeps and the Voronoi builder use the same tie ordering |
| `crates/eigen-min/`, `cgal-min/`, `qhull-min/`, `mcut-min/`, `libnoise-min/`, `nlopt-min/` | The parts of Eigen, CGAL, Qhull, mcut, libnoise and NLopt that the engine reaches, ported to Rust with the same results to the last bit |
| `crates/clipper2/`, `glu-libtess/` | Clipper2 (Bambu Studio's 1.5.2 and OrcaSlicer's 2.0.1) and the GLU tessellator, ported to Rust file by file |
| `crates/nanosvg/` | Safe Rust port of NanoSVG's XML callbacks, coordinate units, lines, polygons, polylines, circles, ellipses, sharp and rounded rectangles, and transformed cubic paths with curve bounds. The engine linearizes these paths. Full styled shapes and image parsing remain partial |
| `crates/clipper-z-sys/`, `clipper2-z-sys/`, `eigen-transform-sys/`, `boost-voronoi-sys/` | The C++ the port replaced, behind C shims: Bambu's ClipperLib and ClipperLib_Z, Clipper2 with `USINGZ`, Eigen's f32 transforms, boost::polygon voronoi. None is a dependency of the engine any more (R883, R884, R903, R906); they are dev-dependencies, the reference the `*_native_parity` tests compare the Rust with |
| Root `Cargo.toml` and `src/` | `slicer_cli-rust` (`src/engine_cli.rs`) and `slicer-parity` (`src/parity/`) |
| `scripts/parity/` | The scoring scripts |
| `tests/rust-engine/` | `test_slicer_cli_rust.sh`, `test_semantic_parity.sh`, the job configs, the fixtures |
| `docs/rust-engine/` | This file; the round log (`PARITY_STATUS.md` to R471, `parity/rounds-R472-R808.md` after); `PORTING_PATTERNS.md`; the working notes of the branch the port was developed on |

## Choosing the engine

`slicer_cli-rust --engine bambu|orca|snapmaker` says which libslic3r a run slices as; without it, Bambu
Studio's. The C++ has one program per engine, this one carries all three. Cargo does not let
`crates/libslic3r` depend on the three crates that are built on it, so it calls them through the trait
`Engine`: `src/engine_choice.rs` has the table, and installs the one chosen before the command line is
read, because the option table is the engine's too.

Only Bambu Studio slices without a switch. A run with `--engine orca` or `--engine snapmaker` is refused (return
code -2) with the name of the C++ program to use, until the port follows that engine. Snapmaker Orca is close: 480 of 488
jobs and 1,077 jobs over its shipped presets are byte-identical to its C++ ([its README](../../crates/libslic3r-snapmaker/README.md) has what is
left). OrcaSlicer is as close: of 1,169 jobs over its fills, walls, supports, mixed filaments, carriages, collision volumes,
belt printers and pellet printers, 1,109 are byte-identical and 56 are refused by both; two of the others have random fuzzy
skin, and two show a defect of that C++ program. 421 command lines over its projects give the C++'s result too. Both engines
arrange several model files as their own C++ does (`scripts/parity/arrange_fuzz.py`). Fourteen real projects, sliced with the values of the presets and with their own, give
the G-code or the refusal of the C++ on both engines. `UNFINISHED_ENGINE=1` lets them run, for work on the port, and `slicer-parity`
always does, for a job with `"engine": "orca"` or `"snapmaker"`.

What is ported for the two is checked against their own C++: the option tables (881 settings of
OrcaSlicer, 706 of Snapmaker Orca) and the static configuration classes line by line, written by
`scripts/parity/engine_options.py` from what the C++ engines dump. What is not is
[`docs/parity/ENGINE_DIFFERENCES.md`](../parity/ENGINE_DIFFERENCES.md), function by function, written by
`scripts/parity/engine_functions.py`.

## The command line

`src/cli_command_line.rs` reads every flag of the three engines into one `CliOptions` (`src/cli_options.rs`), with the
sentences of the C++ program of the engine chosen. The engines' own options of the command line are
`crates/libslic3r-<engine>/src/cli_config_def.rs`, written from their `PrintConfig.cpp` by `scripts/parity/cli_options.py`;
run it again after a pin moves. A flag nothing carries out yet is in one list, `NOT_CARRIED_OUT` in
`src/cli_flag_support.rs`, and is refused by name. To add a flag, carry it out and take its name out of the list: the parser,
`--help`, `--list-flags` and the run files need no change.

A run file (`--config run.json`, `src/run_config.rs`) fills the same `CliOptions` through the same functions; the format is in
[docs/cli-reference.md](../cli-reference.md#run-files). Its schemas in `schemas/run-config.<engine>.schema.json` are written by the
program, and a test says when they are old:

```sh
for e in bambu orca snapmaker; do slicer_cli-rust --engine $e --config-schema > schemas/run-config.$e.schema.json; done
```

`tests/run_config_<engine>.rs` gives every flag and every setting from words and from a file and compares what the parser made of
them (28,500 values), and checks each file with a JSON Schema validator; `tests/rust-engine/run_config.py` compares whole runs.

The root CLI accepts the native single- and double-dash spellings of its
supported flags. Use `--` before a model name that starts with a dash.
It also accepts the desktop compatibility flag `--single-instance`.

For STL or Bambu 3MF, `--layer-height`, `--wall-loops` and
`--sparse-infill-density` set the official typed options. The legacy
`--perimeters` and `--infill` overrides apply last. For example,
`--wall-loops=2 --perimeters=3` requests three walls globally.
Unpainted Bambu projects can override walls and sparse density on an object,
part or height range. `MODEL_GEOMETRY_REGIONS=0` replays the earlier merged
region geometry. The exported config records the global request.
`CLI_GEOMETRY_OPTIONS=0` reproduces the earlier named refusals.

The official `--nozzle-diameter` accepts comma-separated diameters in
millimetres on STL and Bambu 3MF jobs. Each repeated flag appends its values.
For example, `--nozzle-diameter 0.4,0.6` sets two rows in the printer
configuration. `CLI_NOZZLE_DIAMETER=0` restores the earlier refusal.

Every other print setting of the engine is a flag of its own name, as it is of
the C++ programs (`src/cli_command_line.cpp` 677-795): `--brim-width 5`,
`--seam-position=back`, `--enable-support`, a list in one flag or in several.
Settings given together are normalized as the engine does it, and a list given
as a flag is not filled up to the printer's extruder count. A value the engine
does not take, a setting it keeps off its command line and `--post-process` are
refused with the C++ programs' sentences. Still refused by name are the
settings the command line does more with: the filaments' nozzles
(`--filament-map`, `--filament-map-mode`, `--filament-volume-map`,
`--filament-nozzle-map`, `--ams-nozzle-idx`), the nozzles of an extruder
(`--nozzle-volume-type`, `--extruder-nozzle-*`), `--filament-volume-type` and
`--filament-colour`. `CLI_SETTING_FLAGS=0` refuses all of them as before;
`tests/rust-engine/setting_flags.py` checks a selection against `slicer_cli`.

When a Bambu 3MF is sliced with an external settings bundle, that file can
override each saved nozzle diameter vector, printer model, variant and
preset ID independently. `PROJECT_PRINTER_PROFILE=0` replays the earlier
file selection for these fields.

The legacy `--nozzle` option checks a numeric diameter against every
physical nozzle on the resolved printer. A mismatch names the printer
variant to select. `CLI_NOZZLE_OVERRIDE=0` restores the earlier refusal of this flag.

For a `--config` file declaring type `machine`, `process` or `filament`, a
bundled parent supplies the settings the file inherits. The file's own
settings take precedence, followed by command-line overrides. When the
parent resolves, `--verbose` names it and the G-code config block records
`inherits`. With `CLI_FILE_INHERITS=0` the earlier file-loading path
resolves parents only for the legacy nozzle check.

For a single-plate Bambu project on a multi-extruder printer, the plate's
filament mapping mode takes precedence over the external settings file.
A manual plate supplies the physical extruder assignment for each filament
and rejects assignments the printer cannot use. With automatic grouping,
ToolOrdering selects the nozzle. `PLATE_FILAMENT_ROUTING=0` restores the
previous external-profile behavior.

A Bambu Studio project (a 3MF with its settings) loads the way `slicer_cli`
loads it (`src/cli_load_project_archive.cpp`, `src/cli_project_load.cpp`).
By default the settings are laid over the presets the program ships: the
project names its printer, process and filament presets, the run takes those
presets as they are today and keeps the values the maker changed; a setting
whose preset value replaced the saved one is listed in `result.json` under
`settings_replaced_by_presets` and in the load event. With
`--project-settings-as-saved` the values saved in the file are sliced as they
are. A 3MF that holds geometry only, with no printer or print settings, is
refused by name with exit status 1 (`CLI_GEOMETRY_ONLY_3MF_REFUSAL=0` slices
it on the engine's defaults, as before). The project goes through
`Print::apply` on its `Model` and the class `GCode`
(`crates/libslic3r/src/app_slice/project.rs`); `PROJECT_MODEL_PATH=0` gives
the earlier merged-mesh path, and `PROJECT_PATH_TAKES_SETTINGS_FILE=0` keeps a
project sliced with `--config` on it. `PROJECT_TOWERS_OF_EVERY_PLATE=0` and
`PROJECT_UNKNOWN_SETTINGS_EVENT=0` give the earlier tower placement and the
earlier event of the settings the engine does not know. A settings file
given with a project is read as `load_json_config` reads it
(`src/cli_json_config.cpp` 117-160: of a list, the entries that are text or
numbers; `PROJECT_FILE_VALUE_FORMS=0`), and the settings block states what the
command line lays over the configuration: the parent the file inherits
(`src/cli_named_presets.cpp` 119-147), `fill_density` of `--infill` and
`bed_temperature` of `--bed-temp` (`src/cli_setting_overrides.cpp` 35-37,
63-69; `PROJECT_CLI_DYNAMIC_OPTIONS=0` leaves the three out). A project
loaded over the presets has none of the defaults the command line lays under a
file's settings, also when a preset it names is saved in the file and shipped
by no program (`src/cli_load_project_archive.cpp` 373;
`PROJECT_REBASE_DROPS_CLI_DEFAULTS=0` states `bed_temperature` and
`bed_temperature_initial_layer` for such a project, as before).

A plain call on a project slices its first plate to the file `-o` names.
`--slice N` with `--outputdir DIR` slices plate N to `DIR/plate_<N>.gcode`
and writes `DIR/result.json`; `--slice 0` slices every plate, one file per
plate, as `run_slice_mode` does (`src/cli_slice_run.cpp`). The project is
read once for all plates (`CLI_PROJECT_PLATES_ONE_LOAD=0` reads it again for
each). `CLI_PROJECT_PLATES=0` refuses `--slice` with a 3MF, as before.
A plate of model files names the nozzle of each filament in result.json, as
a project's does (`src/cli_plate_report.cpp` 152-183;
`CLI_MODEL_FILES_NOZZLE_MAPS=0` leaves it out, as before).

What a run does with its models and plates before it slices works as in the C++ program of each engine
(`src/cli_run_steps.rs`, `src/cli_slice_plate.rs`, `cli_plate_plan.rs` and `cli_plate_arrange.rs` in
`crates/libslic3r/src/app_slice/`): the transforms (`--scale`, `--rotate*`, `--convert-unit`, `--ensure-on-bed`,
`--assemble`, `--orient`, OrcaSlicer's `--ground-*`), `--arrange` and its switches, `--repetitions`,
`--clone-objects`, `--skip-objects`, `--plate`, the `--simplify*` flags, model files after a project,
`--load-assemble-list`, `--import-positions`, `--load-custom-gcodes`, the `--calib-*` flags, `--layout`,
`--layout-plan` and `layout capabilities`. `CLI_MODEL_STEP_FLAGS=0` refuses them by name as before. Not there yet:

- STEP, SVG (OpenCascade) and glTF, FBX (Assimp) files, which need those libraries, and OrcaSlicer's `--repair`
  (`MeshRepair.cpp`);
- `--layout` without a bed on OrcaSlicer and Snapmaker Orca, where the nester of the port is 32-bit.

`tests/rust-engine/model_steps.py` compares them with recorded answers of the three C++ programs.

What a run writes beside its G-code works as in the C++ program of each engine, also after such steps
(`src/cli_slice_export.rs`, `src/cli_plate_pictures.rs`): `--export-3mf` with the plate pictures, `--min-save` and
`--skip-modified-gcodes`, `--export-stl`, `--export-stls`, `--export-slicedata` and `--load-slicedata`, and
`--export-statistics`. `--export-settings` is still refused, and no `engine_log` event is told: it needs the log lines of
every engine function in the port. `tests/rust-engine/run_outputs.py` compares the files with recorded answers of the three
C++ programs.

The files follow today's `slicer_cli` in what its front end adds to the
engine's G-code: the header states the filament volume in cm³
(`src/cli_plate_report.cpp` 237-279, `CLI_FILAMENT_VOLUME_CM3=0`), and the
settings block takes `bed_temperature` and `bed_temperature_initial_layer`
from the plate in use (`src/cli_plate_print.cpp` 355-376,
`CLI_PLATE_BED_TEMPERATURES=0`). Several model files are announced once, when
the run loads them (`CLI_MODEL_FILES_ANNOUNCED_ONCE=0` prints each
`model_loaded` event a second time), and their prime tower is kept inside the
plate (`CLI_MODEL_FILES_TOWER_INSIDE_PLATE=0`). That tower is sized as
`slicer_cli` sizes it at that point, for two filaments and no height, because
the plate's scope holds no object of a model file yet, and a tower that moved
is reported with the `PrimeTowerMoved` event
(`CLI_MODEL_FILES_TOWER_EMPTY_SCOPE=0` sizes it for the model's objects and
says nothing). The picture `slicer_cli`
draws into the G-code of a printer that is not a Bambu Lab one (the
`THUMBNAIL_BLOCK`) is not written: it is drawn with OpenGL.

The engine gates that came with the projects, each on unless `NAME=0`:
`GCODE_CLASS_EXPORT` (the class `GCode` writes a project; `=0` is the export
of the prints that come from model files), `CONFIG_STRUCT_LEGACY_VALUES`
(old setting names and values become today's in the typed configs, Config.cpp
636-645), `PRINT_APPLY_PLACEHOLDER_OVERRIDES` (the placeholder parser reads
the filament overrides, PrintApply.cpp 1655-1662), `PREPARE_INFILL_PIN`
(vertical shells and bridges over infill on polygons in scaled units,
PrintObject.cpp 2301-2685, 3036-3890), `PERIMETER_OPTIONS_PIN`,
`PRECISE_OUTER_WALL_LIVE` and `OBJECT_CONFIG_INTERFACE_SHELLS` (object
settings the walls and shells read, PerimeterGenerator.cpp 872, 935, 1141,
1525, 1863), `INITIAL_LAYER_INFILL_LINE_WIDTH` (PrintRegion.cpp 27-31),
`RAW_MESH_INDICES_PIN` (the adaptive octree reads the mesh with the engine's
indices, Model.cpp 1708-1735), `PAINTED_SUPPORTS` (painted enforcers and
blockers reach the supports, PrintObject.cpp 6726-6765), `SUPPORT_NEED_CHECK`
(PrintObject.cpp 1335-1356), `SUPPORT_LAYER_WITHOUT_SLICES` (a support layer
has islands and no slices for the travel planner, AvoidCrossingPerimeters.cpp
1119), `SLICED_OBJECT_FIRST_LAYER_ID` (the fill's layer id counts from the
object's first layer, Fill.cpp 701, 914), `WIPE_PATH_APPEND_RANGE` (GCode.cpp
478-481), `TIMELAPSE_PICKER_TOWER_RIB_OFFSET` (Print.cpp 4392-4393),
`MMS_DEDUP_EPS_TRUNC` and `MMS_GRID_RES_TRUNC` (two lengths of the colour
segmentation truncated as `coord_t(scale_())` gives them,
MultiMaterialSegmentation.cpp 2205, 2288). `NARROW_BBOX_EARLYOUT` is opt-in
now: Fill.cpp 156-164 finds a narrow area by the offset alone.
The plates that warn, fail or print nothing brought `SEAM_ISLAND_WITHOUT_OUTER_WALL`
(SeamPlacer.cpp 394-399), `PROCESSOR_UNCOUNTED_LINES` (GCodeProcessor.cpp
701-721), `SLICING_STEP_WARNINGS`, `CLI_NOTED_WARNINGS_OF_PLATES`,
`PROJECT_WITHOUT_PRINTABLE_ITEMS`, `REPLACED_SETTINGS_OF_FAILED_PLATE`,
`PRINT_APPLY_PLATE_INDEX` (PrintApply.cpp 248-291),
`PROJECT_FILE_LOAD_JSON_CONFIG`, `PROJECT_FLAT_CONFIG_EVENT`, and for the
progress events `PROGRESS_OF_PRINT_OBJECTS`, `EXPORT_LAYER_STATUS` and
`TREE_SUPPORT_STATUS`; `tests/rust-engine/project_edge_cases.py` checks them.
`CLI_BED_FIT_ADVICE` (src/cli_bed_fit.cpp) lets an object wider than the bed go
through the arrangement and names the turn that fits it in the refusal.
`PROCESS_FLOW_EXCEPTIONS` ends a plate whose line cannot be made (Flow.cpp
160-176) with the exception the engine throws; the warnings the slicing of an
object tells (PrintObjectSlice.cpp 1103, 2191-2232) are behind
`SLICING_STEP_WARNINGS`.
`RESULT_WARNINGS_OF_FAILED_PLATE` lists in OrcaSlicer's result.json what a plate
told before it was refused, and `ZERO_WIDTH_THROWS` ends the slicing at the
first line without a width or a section, as `Flow` throws;
`tests/rust-engine/step_events.py` checks both. `MODEL_FILES_BED_CHECK` holds model
files against the edge of the bed after the arrangement, which a round bed does not keep;
`tests/rust-engine/model_files_arranged.py` checks the arrangement on every engine.
`CONFLICT_CHECK_COPIES` says which copies the check for crossing toolpaths
compares, by engine (ConflictChecker.cpp), and `FAKE_WIPE_TOWER2_CONFLICTS`
gives OrcaSlicer's check the outline of a tower of type 2 (Print.hpp 823-897).
`PROJECT_SETTINGS_PROBE=1` is a diagnostic and prints the settings of a
project that the typed configs do not hold.

On STL and Bambu 3MF jobs, `--temp` sets the regular nozzle temperature.
The first-layer nozzle temperature keeps its profile setting. `--bed-temp`
sets both bed temperatures for the selected plate. Both flags accept the
integer prefix of a value, as the native CLI does. `CLI_TEMPERATURE_OPTIONS=0`
restores their earlier named refusals.

Run `cargo run --bin slicer_cli-rust -- --gcode-timing ORIGINAL OPTIMIZED`
to read two existing G-code files. It prints one JSON document with normal-mode
seconds for each file and carries the original file's nozzle grouping into the
second import. `CLI_GCODE_TIMING=0` restores the earlier named refusal.

`CLI_OPTION_TOKENS=0` restores the previous option spellings. During a slice,
the root driver reports any legacy placeholder rewrites. Use
`--no-normalize-legacy-gcode` to retain the original template spellings.
`CLI_LEGACY_GCODE=0` restores the previous flag and event behavior.

The rewrite covers the Bambu paths in the repository's `main.cpp` and
`cli_*.cpp`, the slicing engine and the parts of its dependencies those paths
use. Completion requires the root Cargo program to replicate the Bambu CLI's
flags, run modes, diagnostics, output files and exit codes, along with the
engine's slicing behavior. The required portions of upstream libraries belong
in `crates/`. The production CLI, engine and dependency graph must build in
safe Rust on all supported targets. Fixture scores and libslic3r checklist
counts each measure only part of that goal. The root Cargo package builds the
CLI and forbids unsafe code in its own targets. The engine still contains unsafe Rust. Compiling the production
engine on macOS arm64 with `--forbid unsafe_code` at R985 reported 111
diagnostics across 18 source files. The four native test oracles and the
three CMake programs have separate build paths. NanoSVG parsing and the
subsequent SVG geometry conversion are still partial. The source checklist
below measures libslic3r coverage.

Run `python3 scripts/parity/rust_safety.py` to count rustc's `unsafe_code`
diagnostics across the locked production CLI build, including its host build
dependencies. It checks a fresh build directory and exits 1 when it finds
unsafe code. On macOS arm64 at R1002 it reported 9,102 diagnostics in 85
packages, including 104 in the slicing engine. Passing
`--target aarch64-apple-darwin` checks the target code separately and gave
8,969 diagnostics in 81 packages. These counts cover code Cargo compiles with
the selected features. Prebuilt standard-library code, native build-script
outputs and the other target configurations require separate verification.

At R1006, the full root CLI linked on macOS arm64 and cross-linked for Linux
musl arm64, Linux musl x86_64 and Windows GNU x86_64. The cross builds used
Rust 1.95.0. With absolute extrusion, a 223 °C nozzle override and a 65 °C bed
override, both Linux binaries produced the same 474,289 bytes as the Mac
binary on the 25.6 mm cube. The Windows binary was checked as an x86_64 PE
executable. Windows runtime verification is still open.

At R1009 and R1011 the root CLI linked on all four targets. With the legacy
`--nozzle 0.6mm` argument, the macOS and both Linux binaries produced
identical 468,100-byte cube files. The Windows executable was inspected.

R1011 removed an unsafe pointer dereference from seam placement. Each
exporter now selects its own object layer and shares the prepared geometry
across layers. `EXPORTER_SEAM_CONTEXT=0` replays the previous thread-local
selection with owned geometry.

At R1015 the engine dropped five unused direct dependencies (`tokio`,
`indicatif`, `rstar`, `stl_io` and `toml`). The table shows Rust 1.95.0
compiler diagnostics in the locked production target graph before and
after that manifest change. Each package count includes the CLI and engine.

| Target | Packages before → after | Engine unsafe diagnostics | Full target unsafe diagnostics before → after | Packages reporting unsafe after |
| --- | ---: | ---: | ---: | ---: |
| macOS arm64 | 145 → 118 | 103 | 8,968 → 6,967 | 65 |
| Linux musl x86_64 | 146 → 117 | 99 | 9,635 → 7,310 | 63 |
| Linux musl arm64 | 145 → 117 | 99 | 9,106 → 7,048 | 63 |
| Windows GNU x86_64 | 152 → 120 | 103 | 9,969 → 7,274 | 65 |

With host build dependencies included, macOS arm64 went from 9,101
unsafe diagnostics in 85 packages to 7,053 in 68. The engine and its
remaining dependencies still need work for a fully safe build. The CLI
linked on all four targets. Both Linux binaries and the Mac binary
produced identical G-code for the nozzle override STL cube and the
manual and automatically grouped two-head 3MF jobs. The Windows PE was
inspected. Runtime verification on Windows remains open.

R1016 moved the shared extrusion coordinates and retraction slots into
a process-wide mutex. The engine and full production target diagnostics
fell by 15 on every target. R1020 gave the SLA support point projection and
layer building loops disjoint mutable Rayon iterators in place of a shared raw
pointer, four fewer on every target. R1021 links the Arachne half-edge graph
by edge and node handles into arenas that keep the C++ lists' order, in place
of raw pointers: 70 fewer on every target, and none left under `arachne/`.
R1022 removes the engine's last unsafe code that is not a call into the
operating system or libm: the print object base's pointer back to its print
(each member now takes the print), the extruder's pointer to the writer's
configuration (the writer and its extruders share one `Arc`, changed only
through `GCodeWriter::update_config`), `Layer`'s asserted `Send` and `Sync`,
`AnyPtr`'s raw pointer and two Windows-only sites. What is left is three macOS
`__sincos_stret` calls, which match Apple's folded `sincos` bit for bit, and
the process name, peak memory and loaded module queries of `utils.rs` and
`blacklisted_library_check.rs`, which std does not offer. The locked Rust
1.95.0 counts are now:

| Target | Engine unsafe diagnostics | Full target unsafe diagnostics |
| --- | ---: | ---: |
| macOS arm64 | 5 | 6,869 |
| Linux musl x86_64 | 1 | 7,212 |
| Linux musl arm64 | 1 | 6,950 |
| Windows GNU x86_64 | 3 | 7,174 |

On multi-filament jobs without a purge tower, each switch evaluates the
departing filament's end template with its physical extruder, the layer's
nozzle and the zero-based layer number. The first switch uses the physical
extruder selected at startup. `SWITCH_FILAMENT_END=0` replays R1016.

When the external settings file names an explicit physical nozzle map and
neither the plate nor a command-line mode fixes the filament map, the root CLI
inverts it into a manual filament map before slicing, as `slicer_cli` does
(main.cpp 784–791, 848–879, 1023–1107, 10493–10518).
`EXPLICIT_NOZZLE_MAPPING=0` replays R1017.

The grouped filament map that `update_filament_maps_to_config` writes is
also the typed configuration's map on multi-filament jobs, so the live writer
switches to the grouped physical extruder (Print.cpp 3241–3259).
`TYPED_FILAMENT_MAP_GROUPED=0` replays R1018.

On the live 3MF path a model of one object takes the object's own
`layer_height`, its height ranges and its variable layer height profile:
`PrintObject::update_layer_height_profile`, then `generate_object_layers`, one
layer per pair as `new_layers` lays them (PrintObject.cpp 3925–3967,
Slicing.cpp 723–779, PrintObjectSlice.cpp 37–60, 1099–1109). A range without a
layer height takes the object's, else the project's, and the run prints
`slicer_cli`'s `RangeLayerHeightFilled` event (cli_layer_ranges.cpp 14–42,
main.cpp 11678–11702). `LIVE_OBJECT_LAYER_HEIGHTS=0` replays R1021.

The cooling buffer's slow-down passes sort the extruders with libc++'s
`std::sort` after the feedrate scan, reset the line spans, and compare against
`EPSILON` in double (CoolingBuffer.cpp 28, 123–139, 178, 202–210, 244);
`COOLING_SORT_PIN=0` and `COOLING_EPSILON_PIN=0` replay R1022.
`ExtrusionEntityCollection::collect_polylines` asks each entity for its
polylines (ExtrusionEntityCollection.hpp 132–135);
`COLLECTION_COLLECT_POLYLINES_PIN=0` replays the list of every path.

The port was developed on the branch `alex/frame-unify` (1,233 commits, rounds
R1 to R808), which forked from `main` before the three-engine front end. The
older notes here still use that branch's paths:

| In the older notes | Now |
|-|-|
| `libslic3r/bambustudio/references/BambuStudio` | `references/BambuStudio` |
| `libslic3r/bambustudio/build/slicer_cli` | `build-bambu/slicer_cli` |
| `slicer-cli compare`, `slicer-cli slice --engine` | `slicer-parity compare`, `slicer-parity slice --engine` |
| `scripts/*.py` | `scripts/parity/*.py` |
| `tests/configs/`, `tests/.tmp/` | `tests/rust-engine/configs/`, `tests/rust-engine/.tmp/` |
| `native.gcode` in `COMPARE_KEEP_DIR` | `bambu.gcode` |
| `devbox run -- cargo ...` | `cargo ...` (see "Build") |
| "the bun suite" | not brought over; it tested the branch's wrapper program |

## Build

```sh
git submodule update --init references/BambuStudio
cargo build -p slicer-cli-rust     # target/debug/slicer_cli-rust, target/debug/slicer-parity
```

The dev profile compiles the engine at `opt-level = 3` with debug assertions
off: the port mirrors C++ `assert()` as `debug_assert!`, and the C++ it is
scored against is a release build. Tests keep the assertions on.

**The Eigen version changes the G-code.** `eigen-transform-sys` compiles its
mesh-simplification kernels against the Eigen that `pkg-config eigen3` (or
`EIGEN3_INCLUDE_DIR`) names, because they have to round as the C++ engine's
build does. The recorded scores were taken with Eigen 3.4.0. Measured on
Benchy, same sources:

| Compiler | Eigen | Boost | Output |
|-|-|-|-|
| clang 21.1.8, rustc 1.94.1 | 3.4.0 | 1.87 | the R808 bytes |
| Apple clang 17, rustc 1.95.0 | 3.4.0 | 1.87 | the R808 bytes |
| Apple clang 17, rustc 1.95.0 | 3.4.0 | 1.90 | the R808 bytes |
| Apple clang 17, rustc 1.95.0 | 5.0.1 | 1.87 or 1.90 | 14,023 lines differ; 114,124 lines in order against the 02.06.00.51 engine, not 121,714 |

The right Eigen for scoring against a given `slicer_cli` is the one that
`slicer_cli` was built with. The scores from R809 on were taken with both
programs built against Homebrew's Eigen 5.0.1; Ubuntu 22.04's `libeigen3-dev`
is 3.4.0, which is what the R808 scores against the 02.06.00.51 engine used.

## The programs

`slicer_cli-rust [--config FILE] [-o FILE] [-v] MODEL` slices an STL (with a
settings bundle) or a Bambu Studio 3MF. It refuses every other flag by name
([cli-reference.md](../cli-reference.md), "slicer_cli-rust").

`slicer-parity` runs one job through the C++ program of its engine and through the Rust engine:

```sh
slicer-parity compare --config tests/rust-engine/configs/benchy-016.jsonnet
slicer-parity slice --engine cpp|rust --config <job>
```

A job config is JSON or Jsonnet (`jsonnet` on `PATH`): the model, and for an STL
the machine, filament and process profiles, which are resolved through their
`inherits` chains into one flat settings bundle. Both sides get that same
bundle: `slicer_cli --config <bundle> --output <file> <model>` and the Rust
engine in-process. The job's field `engine` is `bambu` (the default), `orca` or
`snapmaker`, and the C++ program is that engine's: `--cpp-binary`, or the one beside
the program, in `build-<engine>/` or in `build/` (`$BAMBUSTUDIO_SLICER` for a Bambu
Studio job). `COMPARE_KEEP_DIR=<dir>` keeps `<engine>.gcode` and `rust.gcode`.

## Fixtures

| Fixture | Job config | Model |
|-|-|-|
| Benchy classic | `benchy-016.jsonnet` | `tests/rust-engine/fixtures/3DBenchy.stl`, not in the repository: `curl -L -o tests/rust-engine/fixtures/3DBenchy.stl https://helioadditive-public.s3.ap-east-1.amazonaws.com/3DBenchy.stl` |
| Benchy arachne | `benchy-016-arachne.jsonnet` | the same |
| Majora | `nu3mf.jsonnet` | a painted eight-colour MakerWorld 3MF with a prime tower, not redistributable; put it at `tests/rust-engine/fixtures/28_MAJORASMASK_FULLCOLOUR_Makerworld_1plate_multicol.3mf` |
| Cube | `stl-cube-config.jsonnet` | `tests/rust-engine/fixtures/Cube_25.6.stl` |
| Painted cube | `painted-cube.jsonnet` | `crates/libslic3r/tests/data/painted_cube.3mf` |

The STL job configs take their profiles from `references/BambuStudio`, so the
settings move with the engine pin.

## Parity workflow

1. `COMPARE_KEEP_DIR=<dir> slicer-parity compare --config <job>`.
2. `python3 scripts/parity/seq_parity.py <dir>/rust.gcode <dir>/bambu.gcode`.
   It counts lines that are the same to 1e-3 mm and reachable in order, per
   (layer, feature) group. It is a lower bound, and the headline score.
   The bound is not tight: it counts difflib's matching blocks, and a change that brings
   lines onto the oracle's can make it anchor on another block of a group and read lower.
   Measured in R899-R900 (Benchy classic: +74 verbatim, +50 by a true longest common
   subsequence, -37 by this count); when a round's score falls, check the changed groups
   by LCS before taking the fall for a regression.
   `line_parity.py` (content, order ignored), `order_loss_kinds.py`,
   `island_order.py` and `semantic_compare.py` (is it the same printed object)
   look at the same pair from other sides.
3. Find the first stage where the two engines differ before changing anything:
   dump the same intermediate from both.
4. Land the change behind an env gate (`faithful_gate`, `opt_in_gate` in
   `crates/libslic3r/src/lib.rs`), state every fixture's score before and
   after in the commit, and log the round.

`slicer_cli` is not reproducible run to run to the line: two runs of the same
C++ binary moved the Majora score by about 900 lines and Benchy arachne by 19.
One Majora run scored against another reaches 99.87% to 99.92% in order (R855);
the multi-material segmentation differs between runs on 80 of its 656 layers.

## Fuzzing the settings

`scripts/parity/benchy_fuzz.py` slices the Benchy with a C++ program and with `slicer_cli-rust` under settings nobody chose:
it takes the values from the C++ program's own `--list-settings`, on top of a printer preset, and deals them 1 to 32 a job.
A job passes when the G-code is identical or both programs refuse it with the same sentence; one that differs is reduced to
the smallest set of settings that still does. The same seed gives the same jobs.

```sh
python3 scripts/parity/benchy_fuzz.py --engine orca --cpp <slicer_cli-orcaslicer> --rust target/release/slicer_cli-rust \
    --printer "Voron 2.4 350 0.4 nozzle" --seed 1 --count 200 --out target/fuzz-orca
python3 scripts/parity/benchy_fuzz.py --out target/fuzz-orca --again    # after a fix: the jobs that did not pass
python3 scripts/parity/benchy_fuzz.py --out target/fuzz-orca --report   # what differs, and how many settings are covered
```

The C++ program must run on one worker thread, and random fuzzy skin is left out unless both programs take a fixed seed
(`--fuzzy-skin`).

`--route` says how the job reaches the programs: the model with a settings file (the default), the settings as flags
(`flags`), a project sliced as saved (`saved`) or loaded over the shipped presets (`presets`), and `parts`, a project whose
object has modifier parts, height ranges, paint, copies and settings of its own (`scripts/parity/benchy_parts.py`).
`--events` compares the `[[SLICER_EVENT]]` records of the two programs too, but those of the engine's log. `--result` slices
the routes with a project by `--slice 1 --outputdir` and compares `result.json` as well, without its times.

`--missing 4` deals the values that no job with identical G-code holds yet, in small hands, so that a refusal hides none.
Every difference that was found and fixed is kept as a regression test with the C++ program's answer
(`--export <file> --failures-of <folder>` writes them). The program needs its `resources` folder beside it:

```sh
python3 tests/rust-engine/benchy_settings.py target/release/slicer_cli-rust --model tests/rust-engine/fixtures/3DBenchy.stl
```

The same script runs over other models (`--model`) and any shipped printer, process and filaments. What such runs found is in
`tests/rust-engine/model_settings.py`, with the models in its data file; `--export <file> --hand '{"enable_support": "1"}'`
adds a case there (`--hand '{}'` the preset alone), with the answer of the C++ program.

```sh
python3 tests/rust-engine/model_settings.py target/release/slicer_cli-rust
```

Runs of several objects with plate actions (`--clone-objects`, `--arrange`, `--rotate-y`, `--ensure-on-bed`, ...) are in
`tests/rust-engine/model_scenes.py`. Its `--record` takes the C++ program and writes the program's answer; the events
name warnings that need the `resources` of every engine beside `slicer_cli-rust`.

```sh
python3 tests/rust-engine/model_scenes.py target/release/slicer_cli-rust
```

What project files found is in `tests/rust-engine/projects_by_engine.py`: small projects the script makes, each printed by
all three engines with its own settings, so that no presets are needed. `--record` takes the C++ program of an engine.

```sh
python3 tests/rust-engine/projects_by_engine.py target/release/slicer_cli-rust
```

## Scores

In-order matched lines (`seq_parity.py`) against this repository's `slicer_cli`
(Bambu Studio 02.09.01.70), both programs built on one machine with the same
Eigen (5.0.1) and Boost (1.90). `slicer_cli` is not reproducible run to run, so
one oracle G-code per fixture is kept and every round is scored against it.
Since R1049 the kept G-code of Majora and of the H2D job is that of a
`slicer_cli` limited to one worker, which gives the same bytes on every run;
the kept multi-threaded runs are still scored and named beside it. The
round log is [`parity/rounds-R809-on.md`](parity/rounds-R809-on.md). The checklist of every C++ file and function with its
status is [`../parity/PORT_CHECKLIST.md`](../parity/PORT_CHECKLIST.md); work is chosen from it. What still runs as C++
behind the shims, what the port does differently by construction and what it lacks is listed in
[`parity/not-ported.md`](parity/not-ported.md).

| Fixture | As brought over (R808) | Now (R1055) |
|-|-|-|
| Benchy classic | 30,486 (15.72%) | 190,680 (100.00%) |
| Benchy arachne | 32,769 (13.68%) | 243,167 (100.00%) |
| Majora, against the one-worker `slicer_cli` | | 2,867,951 (100.00%) |
| Majora, against the kept multi-threaded run | 1,512,438 (55.88%) | 2,863,693 (99.85%) |
| Majora, prime tower | 83.5% | 99.96% |

The kept G-code of these fixtures was written by a `slicer_cli` built in November 2026. The engine is at the same pin
since, the command line is not: today's `slicer_cli` writes the filament volume in cm³ and other bed temperatures into the
header and the settings block, and loads a project over the presets it ships unless `--project-settings-as-saved` is given.
The Rust command line does the same now ("The command line" above), so a reference is the G-code of today's `slicer_cli`,
limited to one worker: a job with a 3MF has two, one of the plain call and one with `--project-settings-as-saved`. The
recorded data of `tests/rust-engine/` comes from today's `slicer_cli` as well; the tests of a project's own settings pass
`--project-settings-as-saved`.

Against today's one-worker `slicer_cli` the four fixtures are byte-identical as well: the two Benchy jobs (197,655 and
249,350 lines of G-code), and Majora and the H2D job in both ways of loading (the plain call 3,025,988 and 4,104,165
lines, `--project-settings-as-saved` 3,025,987 and 5,073,363 lines). `slicer-parity` loads a project over the presets
only when the engine's `resources` lie beside it, as `slicer_cli` does; without them both programs slice the file's own
settings.

Fuzzy skin draws from `std::random_device`, so no two runs agree on such a job. For a comparison, the environment variable
`FUZZY_SKIN_SEED=<number>` seeds every thread's generator of the Rust engine (`crates/libslic3r/src/fuzzy_skin.rs`), against
a `slicer_cli` built with a `std::random_device` that answers the same number; with one worker (`RAYON_NUM_THREADS=1`) the
layers draw in order. It is a diagnostic: without the variable the seed comes from the operating system.

`seq_parity.py` scores the moves and leaves comments, empty lines and most
M-codes out. `python3 scripts/parity/exact_lines.py <rust.gcode> <oracle.gcode> [n]`
counts every line of the body as written; with `n` it lists the line shapes
missing most often. Lines of the oracle's body the port has verbatim, at R1055:
Benchy classic 196,495 of 196,495 (100.0%), Benchy arachne 248,190 of 248,190
(100.0%), Majora 3,024,694 of 3,024,694 (100.0%) against the one-worker run
and 3,022,685 of 3,024,752 (99.9%) against the kept multi-threaded run.

On the H2D Majora job, R1055 is byte-identical to the one-worker `slicer_cli` (4,616,014 of
4,616,014 in order) and matches 4,614,210 and 4,615,158 motion lines in order against the
two saved multi-threaded C++ runs (99.96% and 99.98% of the Rust body). The R960 short-wipe fix added
809 and 458 matches. Preserving the native vertical-shell polygon order in R961 adds one
match against each run and makes layer 671 byte-identical apart from M73 progress.
R964 matches two more wipe retractions verbatim on each of Majora and H2D. The
in-order score rounds their extrusion values to the same three decimals as before.
R965 corrects the gap-fill width comment on H2D layer 498.
Both saved native runs and the single-worker native run emit 0.0928802 mm.

Since R952 both Benchy fixtures are byte-identical to their oracle G-code (`cmp` finds no
difference, header and config block included): Benchy classic since R951, Benchy arachne since R952.

R1023 sorted what is left of Majora and the H2D job against 12 and 10 saved
runs of `slicer_cli`. The program is multi-threaded and two of its runs differ
from each other on 35 to 49 Majora layers. Of the 3,948 Majora lines the port
loses in order against the kept run, 3,530 are matched in order by another run
and 376 are M73 progress lines; no whole path or island is out of order. What
no run explains is three tie or conversion classes, each behind an opt-in gate:
the sort of the slab chaining (`TMS_CHAIN_LIBCXX_SORT`), `generateSegments`'
sort of the upward quad middles (`ARACHNE_UQM_LIBCXX_SORT`,
SkeletalTrapezoidation.cpp 1488), and a seam coordinate beyond `coord_t`'s
range that the arm64 program wraps to its low 32 bits (`SEAM_NEW_SCALE_NARROW`,
SeamPlacer.cpp 1597 and 1619). With the three set to 1 the port's G-code is
byte-identical, on Majora and on the H2D job, to that of a `slicer_cli` linked
with one more object file holding a static
`tbb::global_control(max_allowed_parallelism, 1)`; that one-worker program
gives the same bytes on every run. Both Benchys stay byte-identical with the
three gates set. The gates were opt-in until R1049 because the kept
multi-threaded runs score that arm lower (Majora 2,863,693 in order;
`slicer_cli`'s own reruns score 2,863,766 to 2,864,266 against the kept
run); R1049 made them faithful when the owner had Majora's and the H2D
job's references re-recorded from the one-worker program.

R1024 took jobs the four fixtures do not cover; the fixtures keep their bytes.
The brim (`Brim.cpp` `make_brim`) now runs by default on the STL and the 3MF
path: nine jobs recorded from `slicer_cli` have its brim lines, first-layer
order and exit status (`tests/rust-engine/live_brim.py`). Tree supports print
through the pin's step by default (`TREE_SUPPORT_ORGANIC_PIN`, opt-in since
R932): a pillar under a slab is 23,502 of 23,584 lines in order and a Benchy
with tree(auto) supports 118,951 of 119,154. A cube painted in two colours on
an eight-filament project, which crashed the flush-order solver, is 25,984 of
26,244. A 3MF another program wrote is read without its settings, as
bbs_3mf.cpp 2261-2271 does, and sliced on the defaults in one colour. What
these jobs still lack is listed under "Front end" below.

R1025 went on with those jobs; the fixtures keep their bytes. A 3MF project is
sliced in the pin's object frame (`THREEMF_OBJECT_FRAME`: the importer centres
a volume's mesh, Model.cpp 3513-3529, and moves the offset of an object's only
volume into its instances, bbs_3mf.cpp 2637-2657), and the first layer's hull
for the bed-mesh area holds the first-layer islands (Print.cpp 3229-3236). With
both, `tests/fixtures/calib_base.3mf` (14,907 lines) and the two-colour painted
cube (29,820 lines) are byte-identical to a one-thread `slicer_cli`; R1024 had
10,186 of 25,366 and 25,984 of 26,244 lines in order. Normal supports print
through the pin's `PrintObjectSupportMaterial::generate`
(`NORMAL_SUPPORT_PIN`), a support-only layer is cooled with the next object
layer (GCode.cpp 6399), and a travel's lift sees the layer's overhangs from the
layer's start (GCode.cpp 8372-8384): the pillar under a slab is 9,112 of 9,119
lines in order with normal(auto) supports (no support printed before), 23,530
of 23,537 with tree(auto), and the Benchy with tree(auto) supports 119,153 of
119,159. Tree supports print on the 3MF path too.

R1026 closed the supported jobs; the fixtures keep their bytes. The pillar
under a slab with tree(auto), with normal(auto) and with the snug style, the
same model without supports, a brim job with supports and the Benchy with
tree(auto) supports (123,628 lines) are byte-identical to a one-thread
`slicer_cli`. Three causes: `extrude_support` positioned the nozzle a second
time for a nested collection (GCode.cpp 7039-7042, 7068-7069, 7611), the
layer-time slowdown was switched off on the first layer (GCodeEditor.cpp 117
leaves it on), and a settings file did not get the optional auxiliary fan's
fallback keys (Config.cpp 43-48, 1088-1131). The slim, strong and hybrid tree
styles are 14,481 of 14,668, 12,893 of 13,004 and 11,540 of 12,269 lines in
order; a raft is not laid yet.

R1027 brought the arrangement's optimizer and placer into the engine and went
on with the job on the defaults; the fixtures and the eight jobs above keep
their bytes. `crates/nlopt-min` is a port of NLopt's subplex chain (sbplx.c,
nldrmd.c, redblack.c, stop.c, qsort_r.c) and of libnest2d's `NloptOptimizer`;
it replays 1,320 recorded optimizer runs evaluation by evaluation, bit for bit.
On it, `arrange::nfpplacer` has libnest2d's `EdgeCache`, `calcnfp` and the
placer's `trypack` for a box bed, equal to the pin on 2,500 shapes, 2,000 beds
and 815 packed items. Nothing is wired yet: the arrangement's own object
function and the first-fit selection are missing. A job on the defaults has
`slicer_cli`'s config block (618 keys), skirt, travel lifts and the split first
travel of a layer (5,918 of 7,753 lines in order on the painted cube, 5,698 of
8,638 before), and a multi-nozzle printer's job that prints with one filament
publishes `slicer_cli`'s `filament_nozzle_map`.

R1028 closed the job on the defaults: another program's 3MF, sliced on the
full print config's defaults, is byte-identical to a one-thread `slicer_cli`
(8,173 lines; the painted cube). What was left were the nozzle temperature
lines of every extruder of the print, the lift window of the immediate lift,
the order of the height tag and the fan marker, and the sparse infill: only a
grid's paths may not be reversed (Fill.cpp 832-833), and the port froze the
cubic, triangles and stars patterns too. A settings file's filament overrides
apply to all fifteen retraction keys as at the pin; two more jobs (a cube with
a settings file without the override keys, 13,756 lines, and one with a 50%
retraction before the wipe, 15,240 lines) are byte-identical with that. The
arrangement's own object function (`AutoArranger::objfunc`, Arrange.cpp
286-823) is in the engine and places 908 items on 300 beds exactly as the pin
does. The fixtures keep their bytes.

R1029 made three more jobs byte-identical to a one-thread `slicer_cli`: the
X1C calibration project with an H2D machine's settings file (28,966 lines,
#56: the smooth time-lapse alone gives the print a prime tower, Print.cpp
3655-3669, and the time-lapse G-code names the physical extruder, GCode.cpp
4768-4769), a cube without a retraction at the layer change (14,781 lines)
and the pillar under a slab with two skirt loops and an outer brim (6,945
lines). `arrangement::arrange` runs end to end for a rectangular bed: the
nester, first-fit and the placer's `finalAlign` place 1,024 items on 200 beds
exactly as the pin; it is not wired to the command line yet. The fixtures
keep their bytes.

R1030 lays the raft in the live slice: an object on a raft starts above it, as
PrintObjectSlice.cpp 37-60 numbers and lifts its layers, and both support
generators build the raft under it. The pillar under a slab on two raft layers
is 23,892 of 24,029 lines in order with tree(auto) supports (8,337 of 24,086
before) and 9,153 of 9,202 with normal(auto) (3,146 of 6,187). A job in the
multi-diameter mode with one nozzle diameter on the plate is refused as
`slicer_cli` refuses it. The fixtures keep their bytes.

R1031 closed the raft: the pillar under a slab on two and on three raft layers,
with tree(auto) and with normal(auto) supports, and on a raft without a
contact gap, is byte-identical to a one-thread `slicer_cli` (24,555, 24,540,
9,810, 9,958 and 9,816 lines). The last differences were the raft's base layer
taken for the object's first layer, the cooling of each raft layer on its own
(GCode.cpp 4941-4949, 6399), the filler's layer id counted from the object's
first layer (Fill.cpp 701, 914), the speed of a bottom surface off the bed
(GCode.cpp 7777-7778) and a truncated spacing of the concentric fill
(FillConcentric.cpp 22). `arrangement::arrange` takes a circular bed too, and
the command line's arrangement of several model files places two and three
cubes where `slicer_cli` places them; the live path still builds one object.
The fixtures keep their bytes.

R1032 made the slim, strong and hybrid tree styles byte-identical to a
one-thread `slicer_cli` on the pillar under a slab (14,666, 13,004 and 12,275
lines), and the honeycomb and 3D honeycomb infill patterns on it without
supports (6,425 and 6,101 lines). The pin chains a layer's support twice at
export, first with `chained_path_from` (GCode.cpp 5908, 6286;
ExtrusionEntityCollection.cpp 89-98) and then in `extrude_support` (7042);
a support loop with an overhang degree takes no speed tag (7930-7936); the
honeycomb's anchors are laid by its own filler (Fill.cpp 912, 971), and 3D
honeycomb runs through `Fill::fill_surface` with the layer's `print_z` and
the region's density (Fill3DHoneycomb.cpp 190-296). The start G-code's
bed-mesh box takes the skirt's convex hull (Print.cpp 3013-3015). The command
line's arrangement of model files places a smooth time-lapse's prime tower as
a fixed item (main.cpp 4547-4651), and four, six and eight cubes land where
`slicer_cli` puts them; slicing several model files runs behind an opt-in
gate. EdgeGrid's signed distance, the AABB tree's queries and build (double
and float), clipper's tree walk and Polyline's members agree with the pin on
generated input. The fixtures keep their bytes.

R1033 wired the lightning infill: the object's lightning generator is built
as the pin builds it (PrintObject.cpp 1467-1477, 2865-2952; FillLightning.cpp
34-37; Generator.cpp 66-98), and the pillar under a slab at 15% and 40% and
the Benchy without supports are byte-identical to a one-thread `slicer_cli`
(5,032, 5,088 and 93,577 lines in order before).
The skirt's loops are clipped in print coordinates (GCode.cpp 5761,
Polyline.cpp 67), which closes the last micrometre of a clipped loop, and the
skirt goes around a prime tower's corners (Print.cpp 2922-2923). The
arrangement takes boost's R*-tree (`boost_rtree_rstar.rs`): plates of 17 to
60 items now land where the pin puts them. Two to eight cubes sliced
together with `--slice 1` are `slicer_cli`'s G-code byte for byte, behind
an opt-in gate on the command line. A 3MF's transforms are read with
`boost::split` and C's `atof` as the pin reads them. The fixtures keep their
bytes.

R1034 put the adaptive octree on the live path (PrintObject.cpp 1430-1465,
2958-2966; Model.cpp 1708-1735): support cubic and adaptive cubic on the
pillar under a slab and on the Benchy without supports are byte-identical to
a one-thread `slicer_cli`, and adaptive cubic is no longer refused. With a
prime tower the first layer primes the tower before the skirt (GCode.cpp
5696-5786) and the tower's G-code takes its rib offset (759-779): the pillar
with two filaments, a tower and two skirt loops is byte-identical, with a
brim too. The skirt goes around several objects (Print.cpp 2893-2918).
`--slice` is taken by default now: the slice mode writes `plate_<N>.gcode`
and `result.json` in `--outputdir` as `slicer_cli` writes them, refuses a
plate past the last one, and prints its own events; two and three cubes, and
two cubes with a skirt, are byte-identical. Names are normalized to NFC from
tables generated from the pin's ICU, and an irregular bed is arranged as the
pin arranges it, its int64 overflow included. Ten jobs joined the
byte-identical list, thirty-eight in all. The fixtures keep their bytes.

R1035 printed the supports inside the tool loop as the pin does (GCode.cpp
5262-5422, 5876-5912; ToolOrdering.cpp 1112-1194): the base in the support
filament's pass and the interface in the interface filament's, "don't care"
support filaments flushed into by a tool change, and an object's brim after
its supports on a first layer with a prime tower. The pillar with two support
filaments under normal and tree supports, on "don't care" filaments with a
skirt, with a brim too, and with only the interface filament set, is
byte-identical to a one-thread `slicer_cli`. The ids of `--slice` jobs come
from the `ObjectBase` counter as cli_model_load.cpp creates and copies its
Models, and the slice mode prints the engine's progress lines and the
`config_substituted` events as `slicer_cli` does. A circle's centre takes
clang's fused multiply-add, an MTL file's texture options are skipped as the
pin skips them, and native tests cover SVG, the SLA bicubic kernels, Point,
Polygon, the clipper's vertex test, the circle fits, the convex polygons'
intersection, Arachne's extrusion lines, the sloped extrusion loops and the
binary OBJ writer. Five jobs joined the byte-identical list, forty-three in
all. The fixtures keep their bytes.

R1036 started the port's configuration structs from the pin's defaults (102
keys differed, the prime tower's position among them: 0 / 0 against 15 /
220), split a settings file's lists as `load_json_config` splits them,
scaled a nil `retraction_length` to the nozzle's diameter, and emptied the
filament diameter map of a printer whose nozzles share one diameter as
`Print::apply` does (an H2D job the port refused now slices). The prime
tower's wipe on the first layer is clipped in the bed frame, as the pin's
origin is still 0 there: the tower without tool changes is byte-identical.
A raft under an object with its own height ranges lays the object's layers
as the pin does (a range with five walls byte-identical); "don't care"
supports with a soluble or support filament print in the tool loop. The
open-path difference goes through ClipperLib as ClipperUtils does (the
port's approximation matched 29 of 600 cases), the Taubin circle fit
follows clang's vectorized moment loop, and the polynomial fit solves with
a port of Eigen's float HouseholderQR. Four jobs joined the byte-identical
list, forty-seven in all. The fixtures keep their bytes.

R1037 began porting the third-party libraries libslic3r calls as minimal
crates named after them, in place of crates.io stand-ins whose numbers or
order can differ: `crates/eigen-min` (Eigen's fixed-size inverse and
determinant, HouseholderQR, FullPivHouseholderQR and PartialPivLU, bit for
bit with Eigen, now under the engine's inverses) and `crates/cgal-min`
(CGAL 5.4's filtered exact predicates, `spatial_sort`, and the
`Surface_mesh` port with the polygon-soup repairs). The checklist counts
these libraries in a section of their own. A tower printed while the
nozzles share one diameter in the multi-diameter mode takes the C++ driver
and its blocks' line width (an H2D job 68.6% in order to byte-identical);
a raft under a 0.12 mm height range lays the tree's hybrid support as the
pin does; tool changes without a prime tower and a support filament first
go through the ported `set_extruder`. The command line prints the
`gcode_check`, `filament_map_limited`, `timelapse_warning` and
`filament_unprintable` events. Five jobs joined the byte-identical list,
fifty-two in all. The fixtures keep their bytes.

R1038 printed several objects one filament at a time across all of them, as
the pin's export does (GCode.cpp 5698-6010; ToolOrdering.cpp 305-347,
457-469): two and three cubes with a prime tower, with a brim or a skirt,
and two cubes without a tower are byte-identical to a one-thread
`slicer_cli`. Support layers between the object layers get their own tool
changes when no tower prints. `crates/cgal-min` gained CGAL's constrained
Delaunay triangulation, face for face with CGAL 5.4, and
`Triangulation::triangulate` runs on it; `crates/eigen-min` gained
ColPivHouseholderQR, JacobiSVD, the quaternion and Euler-angle code, and
every nalgebra call left sits in the off arm of a gate. The crates.io
voronoi crate is reached by no job (each live path builds the faithful
diagram). A 3MF whose objects sit in production-extension parts is read,
`print_sequence` is kept from the settings file, the per-filament soluble
and support flags are read per filament, the `slice_warning` events are
printed, and the 3MF reader follows expat on duplicate attributes and
internal entities. Eight jobs joined the byte-identical list, sixty in
all. The fixtures keep their bytes.

R1039 printed objects of different heights one filament at a time across
all of them (two cubes of 25.6 and 10.2 mm, with a prime tower and a brim
and without a tower, are byte-identical to a one-thread `slicer_cli`), gave
each filament its own retraction when the filaments do not share one
extruder (`single_extruder_multi_material` off, with ooze prevention too:
byte-identical), and flushed a change to the other nozzle of an H2D from
what that nozzle holds (a tee without a prime tower: the filament totals
now equal). Several objects whose support filaments are set take the tool
loop. The engine's ports of `Vec3d::dot`, `Vec3d::cross` and Point.hpp's
`cross2` evaluate as clang compiles them, and the adaptive cubic octree
turns through eigen-min. R1038's note that every nalgebra call sat in the
off arm of a gate was wrong: a coverage run found the octree's rotation
(now on eigen-min) and float norms and dots in the seam placer and the
G-code processor (still on nalgebra). `crates/cgal-min` gained the exact
kernel's 2D point on exact rationals, `Arr_segment_traits_2` and the
surface sweep (`compute_intersection_points` equals CGAL 5.4 point for
point), and `repair_polygon_soup`. VoronoiVisualUtils and
`signed_vertex_distances` run on the faithful Voronoi diagram, and
SlicingAdaptive, which only the GUI calls, equals the pin's. Four jobs
joined the byte-identical list, sixty-four in all. The fixtures keep their
bytes.

R1040 placed several model files with supports where the pin's arrangement
places them (the brim width supports add, ModelArrange.cpp 158-181), took
the tower position the arrangement clamps into the slice, and arranged on
the settings as main.cpp holds them before it aligns the filament lists:
two tees with normal or tree supports sliced together are byte-identical
to a one-thread `slicer_cli`. Ooze prevention parks the idle nozzle at its
standby temperature on the skirt (GCode.cpp 2266-2298, 332-376), and the
skirt prints on later layers when `skirt_height` asks for it or the skirt
is infinite (ooze prevention, a draft shield): each byte-identical.
Several objects whose support layers lie at their own heights take the
tool loop. The keys the live loader dropped (45 print and 57 object keys)
reach the configuration structs as the pin loads them. The seam placer's
float dot products and the adaptive cubic infill's triangle-box test
evaluate as clang compiles the pin's (R1039's vector gate had not reached
FillAdaptive's own vector type). `crates/cgal-min` now holds the one
`Surface_mesh` (cut_surface.rs's port moved there), `stitch_borders`,
`does_self_intersect`, the lazy exact number's interval stage and
`do_curves_intersect`. Six jobs joined the byte-identical list,
seventy in all. The fixtures keep their bytes.

R1041 read a 3MF project of several plain objects as one object per build
item (two cubes, and a cube with a tee of another height, from
`slicer_cli`'s own export: byte-identical, where the port refused them),
printed several objects one after the other when the settings ask for it
(GCode.cpp 3366-3477: two and three cubes by object 99.98% and 99.97% in
order, the rest from the arrangement placing the second object 0.0001 mm
off), and printed several objects with "don't care" supports, with and
without a tower, byte-identical. The arrangement reads its settings as
doubles, not as six-digit text, and six fuzzy-skin region settings load as
the pin loads them. `crates/cgal-min` gained CGAL's box intersection (its
segment tree, random median and libc++ partition decide the order of the
pairs), Epeck's lazy 3D point and the first stages of the corefinement
(the exact intersection nodes, the edge-face intersection type, coplanar
triangles, the box filter, `copy_face_graph` and `Face_filtered_graph`).
SLA's pad, `triangulate_wall` and the step labels equal the pin's. The
owner decided that third-party code is ported only where it is mathematics
for slicing: threads, JSON, archives, XML and the like are done with Rust's
own tools (rayon, serde, zip, quick-xml), and the checklist no longer
counts them. Five jobs joined the byte-identical list, seventy-five in all.
The fixtures keep their bytes.

R1042 made printing by object byte-identical: the second object's offset
was one corner of the bed's excluded region, which main.cpp scales with
truncation (3739-3744), and several filaments by object now take a tool
ordering per object and the tool change before the next object
(ByObjectPrintData.cpp 86-208, ToolOrdering.cpp 478-553, GCode.cpp
3393-3406). Two and three cubes, a cube with a box, walls, solid or sparse
infill on a second filament, and two tees with supports, all by object,
equal a one-thread `slicer_cli`. "Don't care" supports at heights of their
own print in the tool loop. A settings file over a 3MF project keeps the
project's keys the file does not state (main.cpp 9548-9582). The
Voronoi offset runs on the faithful diagram, the auto-orienter's sort and
target function and Clipper2's scaling equal the pin's, and SLA's pad
outline is sliced as the pin slices it. `crates/cgal-min` gained CGAL's
intersection of two triangle meshes and the corefinement up to its edge
splits (its nodes are numbered in Boost's unordered-map order, which the
port reproduces), `orient_to_bound_a_volume` and `does_bound_a_volume`.
Seventeen jobs joined the byte-identical list, ninety-two in all. The
fixtures keep their bytes.

R1043 sliced 3MF projects whose objects carry settings of their own (two
cubes, one with four walls, or one with one wall and 40% infill:
byte-identical, where the port refused them; PrintApply.cpp 2214-2291),
read the filament temperature types from `filament_info.json` when the
resources are found and from Print.cpp's fallback lists when they are not,
and shifted each object's support islands into its own frame for the skirt
(two tees with "don't care" supports and a brim byte-identical). Printing
by object groups the filaments onto an H2D's extruders and takes flushing
into an object's infill (byte-identical). SLA's pad outline equals the pin's
in all 60 cases (MTUtils' grid is fused), the slicer's facet intersection
is fused as clang fuses it, and Eigen's `SelfAdjointEigenSolver` is in
eigen-min. `crates/cgal-min`'s triangulations are generic over their
traits, and the corefinement equals CGAL 5.4 through
`PMP::corefine` (each intersected face triangulated in Epeck's
projection). Sixty more functions of the export, the layers, slicing, tree
supports and extrusions are verified one by one against the pin. Four jobs
joined the byte-identical list, ninety-six in all. The fixtures keep their
bytes.

R1044 sliced 3MF projects of several objects with parts: a part with
settings of its own is byte-identical, where the port refused it, each
such object sliced with its own ModelGeometryRegions plan (PrintApply.cpp
1045-1091, PrintObjectSlice.cpp 645-690); a modifier part is 83.76% in
order and a negative part 99.90%. An object's filament past the project's
filaments is filament 1, as bbs_3mf.cpp 2676-2685 loads it
(byte-identical). An H2D printing by object places its time-lapse as the
pin does, at the end of the layer or before a tool change, with the
per-layer safe position and the farthest point of a print of several
filaments, and smooths the outer walls' speed object by object: 71-78% to
99.6% in order. `crates/cgal-min` has the corefinement's output builder:
`corefine_and_compute_union`, `_intersection`, `_difference` and
`PMP::clip` equal CGAL 5.4, MeshBoolean's CGAL booleans and CutSurface run
on them, and `cut_surface` gives the pin's result end to end. Orient's
cooling directions, SVG's overloads, CutUtils' progress ranges, Time,
Surface and SurfaceCollection are verified against the pin. Two jobs
joined the byte-identical list, ninety-eight in all. The fixtures keep
their bytes.

R1045 printed an island's walls of every region before any of its infill
(GCode.cpp 5973-6000), so a cube with a modifier part went from 91.47% to
99.33% in order, and put objects whose regions use other filaments in the
one tool loop, each by its own regions' filaments: slicer_cli's
two-filament project is byte-identical and the port takes it now. Prints by
object on rafts, with `first_layer_print_sequence`, and on an H2D (the move
up after a layer-end time-lapse, the cooling per extruder) went from 41-99%
to byte-identical, and so did a cube with a negative part (the floating
concentric fill's box test). A 3MF build item that is not printable stays
out of the print, and a part's own filament loads as the pin loads it.
`crates/cgal-min` has `remove_degenerate_faces` and `triangulate_hole`'s
search without the 3D Delaunay triangulation; `crates/qhull-min` is begun
(qhull 2020.2's sets, memory sizes and geometry, bit for bit); Orient's
`process` and `area_cumulation` (libc++'s hash table order), Point's
`transform`, Eigen's scaling and 2D rotation, Emboss's helpers and the G-code
processor's commands are verified against the pin, and the 3MF writer and
reader work on the live Model. Thirteen jobs joined the byte-identical list,
one hundred and eleven in all. The fixtures keep their bytes.

R1046 sliced a 3MF object with a modifier part in the pin's frame: the
loader moves an object's offset into its instance only for an object of one
volume (bbs_3mf.cpp 2642), and the slices are taken in the object's frame
(PrintObjectSlice.cpp 2130-2133), so the modifier part is byte-identical,
alone and beside another object. A prime tower turned by
`wipe_tower_rotation_angle` is byte-identical: the tower's G-code, its box
in the template and the detour around it turn as Eigen's `Rotation2Df * v`
turns them (GCode.cpp 401-437, 997-998, 1206-1215). The engine finds the
toolpath conflicts `slicer_cli` finds (ConflictChecker.cpp 223-287, with the
fake wipe tower, Print.cpp 5855-5888); `slicer_cli-rust` does not yet refuse
the plate or report them. `crates/cgal-min` has CGAL's 3D Delaunay
triangulation and `triangulate_hole`'s default call over it; `crates/qhull-min`
has qhull's initial simplex and facet planes; `crates/mcut-min` is begun
(Shewchuk's predicates, mcut's vector maths), all bit for bit. The 3MF writer
and reader keep the layer height profile and the height ranges, and the
conflict checker, Eigen's homogeneous product, `Polygon::transform` and
nineteen 3MF functions are verified against the pin. Eleven jobs joined the
byte-identical list, one hundred and twenty-two in all. The fixtures keep
their bytes.

R1047 finished the command line around the conflict check: `slicer_cli-rust`
refuses a plate whose toolpaths meet (exit 155, main.cpp 12177-12187),
reports a conflict where the G-code is still written (main.cpp 324-338),
takes `--no-check` as slicer_cli takes it, and checks the G-code against the
printable area after the export (exit 152, main.cpp 5337-5423), with the
G-code processor's arc interpolation it had lacked (GCodeProcessor.cpp
4945-4967). Painted objects print by object, and several painted objects by
layer without a tower, byte-identical to the pin once a 3MF of several
painted objects loads as several objects, which stays opt-in. A Print
without objects no longer panics, the seam before the first move is chosen
from the bed's origin as the pin's `set_origin` leaves it, and the
sequential clearance check runs. `crates/qhull-min` builds the hull up to
the premerge's facet merge, `crates/mcut-min` has everything mcut's kernel
builds on (its mesh, BVH, preprocessing and constrained Delaunay
triangulation), and Eigen's coefficient-wise operations, reductions,
`AlignedBox` and `Translation2d` are verified, bit for bit. Twelve jobs
joined the byte-identical list, one hundred and thirty-four in all. The
fixtures keep their bytes.

R1048 loads a 3MF of several painted objects as several objects for every
job, and several painted objects printed by layer with a prime tower flush
into each object's infill (ToolOrdering.cpp 4152-4170). A 3MF of several
plain items with inline meshes is split into one object per item
(bbs_3mf.cpp 4696-4735), the `clearance_violation` event is written as
slicer_cli writes it (main.cpp 11997-12033), and the brim keeps out of the
fake prime tower made before it (Brim.cpp 1096-1104). The seam's search
radius is taken in double (SeamPlacer.cpp 624) and the occlusion only for
aligned and nearest seams (SeamPlacer.cpp 1505-1519); aligned rectilinear
infill keeps its angle (FillRectilinear.hpp 36-44); concentric and line
infill anchor with their own fillers (Fill.cpp 869-978); the Hilbert,
Archimedean-chords and octagram-spiral fills are laid by FillPlanePath; the
start G-code's first-layer box is made from the instances' boxes (GCode.cpp
1965-1984); and the unlift after a short travel sets the travel
acceleration again (GCodeWriter.cpp 851-860). `crates/qhull-min` builds
qhull's whole "Qt" hull with its merges and triangulation, and
`crates/mcut-min` has mcut's kernel `dispatch` and `preproc` up to the
output conversion, all bit for bit. Majora and the H2D job keep their
scores against the kept multi-threaded runs. Fifty-eight jobs joined the
byte-identical list, one hundred and ninety-two in all. The fixtures keep
their bytes.

R1049 scores Majora and the H2D job against the one-worker `slicer_cli`, at
the owner's decision, and makes the three gates of R1023 faithful: both jobs
are byte-identical to it. Against the kept multi-threaded runs Majora moves
from 2,864,040 to 2,863,693 lines in order and the H2D job from 4,614,342 and
4,614,863 to 4,614,210 and 4,615,158, inside the spread of `slicer_cli`'s
own reruns. The Benchys and the one hundred and ninety-two identical jobs keep
their bytes.

R1050 was cut short twice by a usage limit and holds what its four workers
had finished and checked. XY contour and hole compensation runs on the live
slicing path (PrintObjectSlice.cpp 2271-2330), `infill_combination` combines
the sparse infill of several layers (PrintObject.cpp 5724-5832), and a path
takes the first layer's speed, acceleration and flow only when its height
reaches the bed (GCode.hpp 716-718), which was the difference with solid
ironing. `its_convex_hull` runs on `crates/qhull-min` through a port of
qhull's C++ interface (TriangleMesh.cpp 1737-1818), vertices and faces equal
to the pin's. Several model files without `--slice` are sliced together as
slicer_cli places them (cli_model_load.cpp 280-378). `crates/mcut-min` has
mcut's entry points, and MeshBoolean's mcut functions give the pin's results
on it. Majora and the H2D job stay byte-identical to the one-worker
`slicer_cli`. Thirty-three jobs joined the byte-identical list, two hundred and twenty-five in
all. The fixtures keep their bytes.

R1051 was cut short by a usage limit after forty minutes and is closed on
what was in the tree, the checks its workers had not reached run at the
close. `reduce_crossing_wall` plans the live travels with the ported
AvoidCrossingPerimeters (GCode.cpp 8203-8251), around the skirt, the brim
and supports as well. Several objects in one job follow the pin in three
more places: the support pass decides on a retraction with the support
layer, which has no regions (GCode.cpp 5875), the last position moves with
the origin from one object to the next (6446-6456), and the layer count of
the layer-change G-code counts every object (2522-2540). The first layer's
box holds the brim islands' area in place of every object's brim loops
(Print.cpp 2752-2760). `xy_hole_compensation`, `xy_contour_compensation`
and `infill_combination` are read into fields of their own.
`TriangleMesh::convex_hull_3d`, SLA's `get_chull_rotations` and Orient's
cost texts are equal to the pin's; `crates/eigen-min` gained the float
quaternion, angle-axis, hyperplane and line; `crates/mcut-min` reports
mcut's debug messages, and `csg::perform_csgmesh_booleans_mcut` and
`ModelObject::make_boolean` give the pin's results on it. Twenty-three
jobs joined the byte-identical list, two hundred and forty-eight in all.
Majora and the H2D job stay byte-identical to the one-worker `slicer_cli`;
the fixtures keep their bytes.

R1052's workers were stopped after half an hour by a network error and the
round is closed on what they left, every test of theirs run again at the
close. `is_infill_first` is read from the settings (GCode.cpp 5946), with
ironing after the walls (5976-6000) and the wipe tower's flush order
(ToolOrdering.cpp 3961, 4078); the travels to and from the prime tower are
planned by AvoidCrossingPerimeters (GCode.cpp 791-797, 1182, 1376). Several
model files printed by object are refused as `slicer_cli` refuses them when
they stand too close, with its `clearance_violation` event (Print.cpp
777-1122). The first layer's box adds an object's shift in scaled units
(Print.cpp 3073-3077). SLA's `find_best_misalignment_rotation` and
`find_min_z_height_rotation`, the CGAL arm of the CSG booleans and the .off
files mcut's kernel writes for a verbose context are equal to the pin's.
Thirty-six jobs joined the byte-identical list, two hundred and
eighty-four in all. Majora and the H2D job stay byte-identical to the
one-worker `slicer_cli`; the fixtures keep their bytes.

R1053's workers were stopped by the usage limit six minutes after their
start and ran again for a quarter of an hour that evening; every test of
theirs was run again at the close. A pass of an extruder that has nothing
binned for an object walks no instance and writes no object label
(GCode.cpp 5542-5543, 5826-5843), and AvoidCrossingPerimeters' layer is
initialised for every pass (5829-5840), so a tower with supports and
`reduce_crossing_wall` and a tower that flushes into infill are
byte-identical. Model files arranged with `--slice` take their offsets
through the front end's `PlateScope` (main.cpp 7942-7994), whose round trip
puts the first file one scaled unit lower. SLA's
`find_least_supports_rotation`, `is_on_floor` and Rotfinder's scores, the
brute-force optimizer and MeshBoolean's `mcDebugOutput` are equal to the
pin's; CutSurface's ray counts run on cgal-min's AABB tree. Twenty-five
jobs joined the byte-identical list, three hundred and nine in all. Majora
and the H2D job stay byte-identical to the one-worker `slicer_cli`; the
fixtures keep their bytes.

R1054 was a round of a quarter of an hour. An object with neither
`flush_into_objects` nor `flush_into_infill` does not make a layer
overridable by its sparse infill (ToolOrdering.cpp 3874-3883), so supports
on the second filament with a tower are byte-identical. An arrangement of
model files that does not fit the bed is refused as `slicer_cli` refuses
it, with exit code 235, its `plate_error` event and its sentence (main.cpp
4731-4758). Eigen's constants and index type are in eigen-min, and
`StopCriteria::stop_condition` has the pin's name. Two jobs joined the
byte-identical list, three hundred and eleven in all. Majora and the H2D
job stay byte-identical to the one-worker `slicer_cli`; the fixtures keep
their bytes.

R1055 was a round of half an hour. A pass of several objects that visits
the prime tower first starts its first instance with new travel
boundaries, as the pin's instance loop does (GCode.cpp 5700-5790,
5837-5840), and several objects with one support filament set and the
other left to the engine change tools (5367-5401): two and three tees
with a tower, supports and `reduce_crossing_wall` are byte-identical. A
model file larger than the bed is refused before the arrangement, with
exit code 206 and the `plate_error` event `ObjectLargerThanBed` (main.cpp
4481-4511), and one model file with `--slice` is not arranged
(11205-11209). Eigen's dynamic float, integer and double matrices and
vectors, their packet minimum and maximum, and `adjoint` are in
eigen-min; CGAL's cone of rays for one facet, its box and segment test
and the segment traversal of the SDF tree are in cgal-min. Fourteen jobs
joined the byte-identical list, three hundred and twenty-five in all.
Majora and the H2D job stay byte-identical to the one-worker
`slicer_cli`; the fixtures keep their bytes. The round also measured the
multi-threaded `slicer_cli` against itself and found the two places that
make a painted job's G-code depend on thread scheduling (the rounds log,
R1055).

R853 removed 3,339 repeated width tags after prime tower visits on Majora. R967
removes another 71 where more than one part of the exporter prepares the first path.
Excluding M73 progress, that brought the match from 517 to 575 of the 586 layers
shared by four C++ runs. R968 groups gyroid paths by their original surface.
All four runs agree with the 26 corrected purge moves on four Majora layers.
That brought agreement to 578 of the 586 shared layers. R969 completes the
2.0 mm toolchange retraction after a 0.8 mm ordinary retraction. Four more
whole layers match, bringing the count to 582. Including the resulting progress
command placement, the in-order score gains 219 lines. R970 covers the full
overhang filter window on short paths. Layer 24 brings consensus agreement to
583 of 586. Layer 150 now also matches two native runs. R971 and R972 trace the
remaining slab-order and seam-coordinate differences in the round log. R973
reproduces the native tagged-layer metadata for spiral and scarf profiles.
R974 also copies the profile’s build height and polygons into the processor
result. R975 records pause stops and uses them when writing the opening M73
commands. A Benchy profile with a pause in its end G-code now matches the
entire native file (197,591 lines). R976 records a color change on the active
filament and preserves color changes queued for another filament. Replacing
the pause with a color change in that Benchy also reproduces the full native
export. R977 records the layer and estimated time of hardware pauses. A
Benchy with `M400 U1` on layer 300 reports 99% complete with zero whole
minutes remaining in both processors. R978 derives the processor’s scarf-seam
flag from the model and its settings. All 20 native model cases agree on the
flag, as do both STL and 3MF exports across 14 supplemental jobs. R979
maps M104 and M109 temperatures to the requested filament or physical
extruder. In the H2D startup the T0 preview now reads 220 °C at line 838.
R980 computes preview times for consecutive extrusion heights. On the native
G-code from a 128-layer mixed-filament cube, both timing modes now match all
381 preview runs. R981 reads the global sparse- and solid-infill filament
slots. All 72 native profile and applied-region cases agree. R982 passes the
first filament to the machine-start template and the first non-support filament
to the filament-start template. Cubes assigned to filament 2 or 3 now select
that filament and report its material use. R983 also reads the filament
from a 3MF's object and part settings when every part and role uses one
physical slot. Five of 23 supplemental projects now select the native
startup filament. R984 assigns each wall and infill collection to its
physical filament on a single unpainted region. Six cube jobs match the
native tool commands layer by layer, including 120 switches for a separate
sparse-infill filament. A tower-disabled job still misses the material
purged by the filament-change script. The four standard fixtures still match R970 byte for byte.

The percentages of R852 are lower than R851's while the matched counts are
higher: R852 writes the `M73 P.. R..` progress lines, which `seq_parity.py`
counts in the port's body and does not match (5,809 lines on Majora, 1,093 of
them in the prime tower's sections).

Against the engine the port was written for (02.06.00.51, with the branch's own
driver) R808 scored Majora 66.06%, Benchy classic 121,714 lines and Benchy
arachne 138,771 lines. Those numbers are not comparable with the table: the
oracle is a different engine version with a different front end, and the Benchy
jobs now take the 02.09.01.70 profiles.

The oracle these numbers are taken against is a macOS arm64 build. Two of its
results depend on that: the order of a `std::unordered_map` (libc++) decides
the sign of a bridge direction with tied costs, and clang fuses multiply-adds
in `float` expressions on arm64. The port reproduces both behind the gates
`BRIDGE_DIR_HASH_ORDER` and `PCA_FP_CONTRACT`; against a Linux or x86-64 build
of `slicer_cli` those two would have to follow that build instead.

Where each fixture stands, from the `PP` probe (below):

- **Benchy classic.** Slices identical on 299 of 300 layers, perimeters on 298
  of 300, gap fills on 248 of 254. The fill surfaces the perimeter step leaves
  are identical on 197 of 204 layers, the top surfaces on all 48 through
  `prepare_infill`, the sub-top surfaces on all 3, the bottom bridges on all 4.
  The internal bridges of `bridge_over_infill` are identical on all 11 layers,
  and the fills on 185 of 289 layers. Walls are 97% in order; top surface 92%,
  solid infill 91%, sparse infill 91%, bridges 92%, gap infill 83%, floating
  vertical shell 75%.
- **Benchy arachne.** Slices as classic. 2,695 of 2,721 `WallToolPaths` calls
  get the oracle's outline and return its toolpaths to within two units. 90.9%
  of the lines match in content, 89.7% in order: inner walls 96%, outer walls
  90%, solid infill 82%, bridges 72%, floating vertical shell 61%.
- **Majora** (probe run of R849, scores of R851). The merged slices are identical on 633 of 656 layers, the
  region slices on 618, the perimeters on 121; `WallToolPaths` returns the
  oracle's toolpaths on 99.8% of its 40,760 calls, so most of the perimeter
  differences come after it (overhang splitting and clipping). At R851 96.9% of
  the lines match in content, 96.3% in order: outer walls 96.3%, inner walls
  95.8%, sparse infill 98%, solid infill 99%, floating vertical shell 90%,
  bridges 93%, top surface 72%, bottom surface 18%.

## The source map

[`FILE_MAP.md`](FILE_MAP.md) is the second way to find work, next to the G-code difference. It is written
by `python3 scripts/parity/file_map.py` from the pinned C++ tree and the Rust tree: every C++ unit with the
Rust file of the same name, the C++ functions the Rust file lacks, the Rust functions C++ does not have,
and for each matched function a mechanical estimate (faithful, partial, divergent, stub) of how closely the
body follows. The estimate compares identifiers, numeric constants and size; it says where to read first.
The map also lists the C++ units with no Rust file, the Rust files named after no C++ file, and the names
that are used by two Rust files. Regenerate it in every round and commit it with the round.

## Finding the first stage that differs

`PP=1` makes the Rust engine print one checksum line per layer and stage
(`crates/libslic3r/src/stage_dump.rs`): after `slice()`, after
`make_perimeters()`, after each step of `prepare_infill()` and after `infill()`.
`PPL=<layer>` adds every perimeter entity and fill-surface point of one layer.

The C++ side is [`probes/pp_probe.hpp`](probes/pp_probe.hpp). To use it, copy
`references/BambuStudio/src/libslic3r/PrintObject.cpp` to
`libslic3r/bambustudio/libslic3r/PrintObject.cpp` (the override layer), include
the header there, and call `Slic3r::pp::slices(m_layers)` after `this->slice()`
in `make_perimeters`, `pp::perimeters` before `set_done(posPerimeters)`,
`pp::typed("<stage>", m_layers)` after each step of `prepare_infill` (stage
names `a_detect`, `b_prepfill`, `c_vshell`, `d_external`, `e_hshell`, `f_clip`,
`g_bridge`, `h_combine`, `i_subtop`) and `pp::infill` before
`set_done(posInfill)`. Configure and build that in a build tree of its own, not
the one the oracle comes from, give it to `slicer-parity slice --engine cpp
--cpp-binary`, and delete the copied file afterwards: it must never be
committed, and a configure run of any other build tree would pick it up.

`FBIS=1` prints the same kind of line for the stages inside the classic
perimeter generator that lead to the fill boundary (`last`, `notfilled`,
`infillraw`, `topfills`, `fillclip`, `topinfill`, `final`, `nooverlap`, and
`t_*` inside the top-one-wall branch), and `FBISL=<layer>` every point of one
layer; the C++ twin is the same `fprintf` at the same places of a probed
`PerimeterGenerator.cpp`.

`ARCP=1` prints every arc as it is written: start, end and centre in scaled units and the
radius; the C++ twin is one `fprintf` after GCode.cpp:8041.
`RECT=1` prints three lines per `fill_surface_by_lines` call (`RECT1` the
intersections, `RECT2` the links and the link limit, `RECT3` the polylines), as sums;
the C++ twin is three `fprintf` in a probed FillRectilinear.cpp, after
`slice_region_by_vertical_lines`, after `connect_segment_intersections_by_contours`
and after the traversal.
`MONO=1` prints one line per `chain_monotonic_regions` call: the number of regions
and scan lines, the chosen path (`region:flipped`) and every region's boundaries,
`len1`, `len2` and `flips`. The C++ twin is one `fprintf` of the same line after
each of the two calls in a probed `Fill/FillRectilinear.cpp`. Calls run on several
threads, so compare the lines as a set. `FFC=1` (R851) does the same for the
floating concentric fill: its inputs, Arachne's output and the split loops.

`TIMEPROC_REPLAY=1 TIMEPROC_REPLAY_FILE=<oracle.gcode>` runs the port's G-code
processor and `TimeProcessor::post_process` over another engine's G-code, less its
`M73 P.. R..` lines, and writes `<file>.replay` (the G-code with the port's `M73`
lines) and `<file>.times` (the total, the prepare time and the planner's
`g1_times_cache`). With `TIMEDBG_BLOCKS=<file>` it also writes one line per planner
block: line id, move type, role, distance, acceleration, entry, cruise and exit
feedrate, the trapezoid's time and the block's time. What differs is the
estimator's, not the slicing's. The C++ twin is two `fprintf` in a probed
`GCode/GCodeProcessor.cpp`: the same block line in `TimeMachine::calculate_time`
before `time += block_time`, and the cache at the top of
`TimeProcessor::post_process`.

Sort the `PP` lines of both engines and diff them. A stage whose lines all
agree is done; the first stage with differing layers is where to look.

## What the port has to catch up with

`main` moved the Bambu Studio engine while the port was developed
(02.06.00.51 → 02.08.01.55 → 02.08.02.61 → 02.09.01.70 → 02.09.02.65), and its
front end now does work the branch's driver did not.

Engine, `references/BambuStudio/src/libslic3r` between the port's pin `b506005`
and `56a57d0`:

- To 02.08.02.61: 111 files, +19,710/−1,904. Most in `GCode.cpp`,
  `FilamentGroup.cpp`, `Print.cpp`, `PrintConfig.cpp`, `ToolOrdering.cpp`,
  `TreeSupport3D.cpp`, `MultiNozzleUtils.cpp`, `GCodeProcessor.cpp`,
  `AvoidCrossingPerimeters.cpp`, `PerimeterGenerator.cpp`, `PrintApply.cpp`,
  `TriangleMeshSlicer.cpp`, `GCodeWriter.cpp`.
- To 02.09.01.70 (`engine-bump-expected-diff.md`): 217 more files,
  +36,554/−5,339. 53 new settings and `nozzle_type` gone; the sub-top-surface
  pattern defaults to monotonic; top-surface travel optimisation; the
  multi-nozzle rework in `PrintObject`, `ToolOrdering`, `WipeTower` and
  `TreeSupport`; conformal infill; mixed nozzle diameters.
- Ported from that range so far: the machine G-code placeholders of 02.09
  (R810), farthest-point timelapse (R812). Known and not ported:
  `discover_sub_top_surfaces` and the `stSubTop` surface type, `combine_infill`,
  the settings block's 74 new keys. The `M73` lines are written from the
  processor's time estimate (R852). The estimator's differences are found and
  fixed behind the gates `GCODE_FLAVOR_KEY`, `ARC_ABS_POS_DOUBLE`,
  `G28_HAS_CHAR` (R853), `TIME_FLOAT_MODEL` and `TIME_ARC_STALE_STATE` (R854): with
  the five on, the processor run over each oracle's own G-code plans every block
  to the same float as C++ (checked on all 131,695 Benchy blocks) and writes every
  `M73` line of the three oracles at its place. They are on by default since R857
  (they were opt-in before): the port's G-code, and so its times, still differ,
  and with the exact estimator the moved `M73` lines take 2 in-order lines off
  Benchy arachne (238,663 to 238,661), which come back when that fixture's moves
  agree. This is the one accepted exception to "do not lower a fixture's score".
- To 02.09.02.65 (pin `7aff212`): 105 files of `libslic3r` changed and three
  units are new (`FilamentRemapper`, `Format/ExternalMixedFilament`,
  `BuildInfo`); 185 functions are new. Everything the port took from that range
  sits behind a `PIN_7AFF212_<AREA>` gate (the list `PIN_7AFF212_GATES` in
  `crates/libslic3r/src/lib.rs`). The gates are on. With all of them at `0` and
  the resources of `56a57d0` the port writes what it wrote for that pin: every
  kept job is byte-identical with that pin's `slicer_cli`. With the gates on,
  the kept jobs are byte-identical with the `slicer_cli` of 02.09.02.65, except
  one that differs by its picture block. The tests hold the expectations of
  both pins, each written by that pin's C++: they pass with the gates on and the
  sources of `7aff212` as `references/BambuStudio`, and with all gates off and
  the sources of `56a57d0` there. A vector file of the older pin is
  `<name>_pin_56a57d0.<ext>`, or `<name>_pin_56a57d0.lines.gz` with only the
  lines that differ; `crates/libslic3r/tests/pin_vectors/mod.rs` picks it by the
  gate. A generator compiled with `-DPIN_56A57D0` writes the older pin's file;
  the ones that need the rule sets of the multi-diameter mode read them from the
  folder `RESOURCES_DIR` names. Not ported from the range: what only a plate
  printing with two nozzle diameters reaches (`layer_under_fill` in
  `Fill.cpp`), the filament
  remap of `--old-to-new-filament-map`, the mixed filaments of another app's
  project, the cutting tool's new functions, and what only the desktop app's
  screens call. `crates/libslic3r/PORT_LEDGER.json` has a note for each file.
- The override layer: `libslic3r/bambustudio/libslic3r/Fill/FillFloatingConcentric.cpp`
  fixes five out-of-bounds reads in the engine's floating-concentric fill. It is the
  file `slicer_cli` compiles, so the port follows it (gate `FFC_OVERRIDE`, R826), and
  the source map reads the override layer's checked-in files in place of the engine's.
  R801 had found the unfixed code reading freed memory, which switched the floating
  detection off in effect; with the fix it runs.

Front end (`main.cpp`, `cli_*.cpp`), each of which changes what the engine is
given. Ported so far: placement of an STL on the plate (R809), the alias of
`initial_no_support_filament_id` (R810), `is_BBL_Printer` (R810), per-filament
setting arrays extended to the project's filament count (#25), the manual
filament map from an explicit external nozzle map and `filament_map_mode`
(#22, #11; R1018-R1019), the printer preset's plate type when the settings name
none (#35, R1021), the nozzle inventory and per-slot keys of a settings-file
run (#56, R1021), an object's layer height, height ranges and variable
layer height profile on a model of one object (#55, R1022), the brim on the
STL and the 3MF path (#35, R1023-R1024), a 3MF another program wrote
(bbs_3mf.cpp 2261-2271: its settings are not read, the slice runs on the
defaults and reports `FlatThreeMfConfigFallback`; R1024), no prime tower
without multi-material printing (main.cpp 10535-10583, R1024), the published
`filament_nozzle_map` of a one-nozzle printer (Print.cpp 3241-3262, R1024), and
the first layer's hull for the start G-code's bed-mesh area in print
coordinates with the skirt's and brim's outer edge (Print.cpp 2756-2760,
3013-3015; R1024) and the first-layer islands (Print.cpp 3229-3236; R1025),
the object frame of a 3MF project (bbs_3mf.cpp 2637-2657, Model.cpp 3513-3529,
PrintApply.cpp 148-152; R1025), the project's Model for the support step on the
3MF path (R1025), normal supports through the pin's step (PrintObject.cpp
5931-5934; R1025), the optional auxiliary fan's keys of a settings file
(Config.cpp 1088-1131; R1026), and the refusal `No valid nozzle found. Please
check nozzle count.` of a grouping without an installed nozzle, with
`slicer_cli`'s event, messages and exit status (FilamentGroup.cpp 1029,
main.cpp 12324-12330; #45, R1026), the published maps of a multi-nozzle
printer's job that prints with one filament (ToolOrdering.cpp 2789-2812,
3530-3614; #45, R1027), the keys `set_default_config` lays under every
run (main.cpp 1111-1376; R1027), a settings file's filament overrides of
every retraction key (PrintApply.cpp 229-246, PrintConfig.cpp 10573-10635;
R1028), a painted object's regions for every filament of the job
(PrintApply.cpp 2132-2139; R1028), and the refusal of the grouping for flush
that `calculate_and_store_statistics` runs (ToolOrdering.cpp 2774-2776, 3622;
R1028), and the brim of the live STL path from an unknown position and with
the skirt's wipe path (GCode.cpp 3213, 6830-6837; R1029), and the refusal of
a multi-diameter plate with one nozzle diameter (main.cpp 11941-11970,
cli_nozzle_diameter.cpp 93-113; R1030), and the skirt's convex hull for the
start G-code's bed-mesh box (Print.cpp 3013-3015; R1032), and the slice mode
of `--slice N` for model files: `--outputdir`, `plate_<N>.gcode`,
`result.json` (main.cpp 3103-3160, 3301-3497, 5097-5190), the refusal of a
plate past the last one (13178-13195), the `model_loaded`,
`config_unknown_keys` and front-end progress events (R1034), and the ids of
`--slice` jobs from the `ObjectBase` counter (cli_model_load.cpp 110-280,
Model.hpp 1807), the engine's progress lines and the `config_substituted`
events of the slice mode (main.cpp 216-228, 11842-11865; R1035), and the
configuration structs from the pin's defaults (PrintConfig.cpp), a settings
file's lists split as `load_json_config` splits them (main.cpp 795-826), a
nil `retraction_length` scaled to the nozzle's diameter (PrintConfig.cpp
10552-10571), and the filament diameter map emptied when the nozzles share
one diameter (`normalize_fdm_1`, PrintConfig.cpp 8802-8808, PrintApply.cpp
1323-1325; R1036), and the `gcode_check` and `filament_map_limited` events
(GCodeProcessor.cpp 1785-1963, GCode.cpp 2129-2139), `timelapse_warning`
(main.cpp 364-369, GCode.cpp 2089-2099) and `filament_unprintable` (main.cpp
345-357, GCode.cpp 2117-2127; R1037), and the `slice_warning` events
(GCodeProcessor.cpp 2885, GCode.cpp 2089-2106, main.cpp 314-323), a 3MF's
objects in production-extension parts, and `print_sequence` from the
settings file (R1038), and a 3MF project of several plain objects as one
object per build item, and the arrangement's settings read as doubles
(main.cpp 4092-4095, 4208-4223, 4556-4563; R1041). Open:

- Plates of a project (#35): `--slice N` slices plate N with its instances moved
  by minus the plate's origin on the grid (`cli_plate_plan.cpp`
  `plate_grid_origin`), and `--slice 0` every plate. Not ported:
  `precheck_slice_plates` (`src/cli_slice_run.cpp` 204-251), which refuses
  a call before any plate is sliced; here a later plate's refusal comes after
  the earlier plates' G-code is written. A 3MF that does not go the project's
  way (`PROJECT_MODEL_PATH`) still slices as one merged mesh.
- Several model files (#35): without `--slice` they are sliced together,
  placed as on load and not arranged (R1050, main.cpp 11028-11036), and
  refused when printed by object too close to each other (R1052). Files
  arranged with `--slice 1` take their offsets through the front end's
  `PlateScope` since R1053 (main.cpp 7942-7994). An arrangement that
  does not fit the bed is refused as `slicer_cli` refuses it since R1054:
  exit code 235, the `plate_error` event and its sentence (main.cpp
  4731-4758). A file larger than the bed is refused before the
  arrangement since R1055 (exit code 206, the event `ObjectLargerThanBed`;
  main.cpp 4481-4511), and one file alone is not arranged (11205-11209).
  Not ported: the inside check that refuses one oversized file alone
  (main.cpp 3558-3630; `slicer_cli` exits 204, the port 152 after the
  slice), and `--repetitions` (4720-4730, 11324-11337). With
  `--slice`, `slicer_cli`
  arranges them (main.cpp 11178-11246) with libnest2d's nester. Of that, the
  engine has the no-fit polygon of two convex shapes and the placer's bed and
  vertex helpers (R1026), the optimizer (`crates/nlopt-min`) and the placer's
  edge cache, `calcnfp` and `trypack` for a box bed (R1027), and the
  arrangement's own object function for a box bed (Arrange.cpp 286-823;
  R1028), and `_Nester::execute`, the first-fit selection, the placer's
  `finalAlign` and `arrange` itself for a rectangular or infinite bed
  (Arrange.cpp 915-1099, 1195-1236; R1029), each equal to the pin on
  generated input, a circular bed too (R1031), an irregular bed too (R1034:
  the pin's `boost::geometry::within` wraps in int32 and int64 on some hulls
  and throws, and `_trypack` keeps a zero score that wins; the port follows
  that path). The R*-tree the object function queries (boost's rstar<16,4>)
  is ported (R1033). The command line's arrangement of model files (main.cpp
  3685-3745, 4659-4762, ModelArrange.cpp 91-150) places two to eight cubes
  where `slicer_cli` does (R1031, R1032), around a prime tower's fixed item
  too (4547-4651, R1032). With `--slice N`, the flag `slicer_cli` arranges
  model files with (11181), two, three, four, six and eight cubes sliced
  together are `slicer_cli`'s G-code byte for byte, each file its own object
  (GCode.cpp 5545-5563, 5869, 5925-5937, 6446-6456; R1033), and the slice
  mode's outputs are `slicer_cli`'s (R1034), the ids and progress lines too
  (R1035). With a project, `--slice` takes the plate the project saved
  ("The command line" above); a model file other than an STL is still open
  there. Model files go the way a project's plate goes (`Print::apply` on one
  `Model`, then the class `GCode`); `MODEL_FILES_GCODE_CLASS=0` brings back
  the first exporter, which gives the same bytes on the kept jobs but not on
  every job of the fuzzer.
- Supports: the supports go in the tool loop (R1035) for one object whose
  support filaments are set or "don't care", also with a soluble or support
  filament among them (R1036, R1037), without a prime tower (R1038), for
  several objects whose support filaments are set (R1039, placed as
  `slicer_cli` places them since R1040), and for several objects whose
  support layers lie at their own heights, the same for every object
  (R1040), for several objects with "don't care" supports (R1041), and for
  "don't care" supports at heights of their own, by layer or by object
  (R1042); each object's support islands are in its own frame for the skirt
  (R1043, Print.cpp 3061-3080). Several objects whose support layers lie at
  different heights, "don't care" supports with `flush_into_infill` by
  layer, and regions with supports still print them before the loop. `nozzle_can_print_layer` is
  ported (R1038) but no job reaches it while a plate of several nozzle
  diameters is refused.
- Infill patterns: every sparse pattern measured on the pillar without
  supports is `slicer_cli`'s byte for byte (R1034: support cubic and
  adaptive cubic). `adaptive_fill_line_spacing` does not take
  `extrusion_width_for_nozzle` for a printer of several nozzles.
- Several objects take the per-feature tool path (R1038) when they share one
  region configuration and layer height and have no paint or raft, of
  different heights too (R1039), with supports as above; the others still
  go object by object. Printing by object (`print_sequence`, GCode.cpp
  3366-3477) is ported (R1041) and byte-identical for one filament or
  several, with or without supports (R1042), with flushing into an object's
  infill (R1043). On an H2D the filaments are grouped onto the extruders per
  object (ByObjectPrintData.cpp 117-130, 182-203; R1043), and the time-lapse
  and z-direction wall smoothing follow the pin by object (R1044):
  byte-identical since R1045, as are rafts and `first_layer_print_sequence`
  by object. Painted objects print by object since R1047, byte-identical,
  and several painted objects by layer with a prime tower since R1048.
  The conflict check refuses a plate as slicer_cli does (R1046 in the
  engine, R1047 on the command line, with `--no-check`), and the G-code is
  checked against the printable area (exit 152).
- A 3MF project of several objects (#55): plain objects slice one object
  per build item (R1041), objects with settings of their own too (R1043),
  and parts with settings of their own (R1044, byte-identical); a negative
  part, an object on another filament, a part's own filament and items that
  are not printable are byte-identical since R1045, a modifier part, alone
  or beside another object, since R1046. A settings file over such a
  project keeps the project's other keys since R1042. A height range's other settings take
  effect (a range with `wall_loops` is 11,166 of 11,171 lines in order).
- The filament temperature types follow the resources lookup since R1043:
  `filament_info.json` when the resources are found, Print.cpp's fallback
  lists when not. The references come from a build that does not find
  them, while a `slicer_cli-rust` under `target/` does: the two differ for
  PETG, PCTG, ASA-CF, ASA-AERO, TPU-AMS, PETG-CF and ABS-Aero, which no
  reference job uses.
- XY contour and hole compensation is applied since R1050; two Benchy jobs
  with `xy_hole_compensation` 0.1 are at 99.86% and 99.87% in order (the
  geometry is equal; empty gap-fill comments and cooling speeds differ on
  five layers). `reduce_crossing_wall` is live since R1051 and
  `is_infill_first` since R1052, also together and with a prime tower;
  with supports as well, and with a tower that flushes into infill,
  since R1053, with supports on the second filament since R1054, and
  for two and three objects with a tower and supports since R1055.
  Open: two tees with a tower that flushes into infill (52.43% in order:
  the port changes tools on 54 layers, the pin on 8), and two tees with
  tree supports on the second filament (99.83%: points of the first
  travel of a pass into an object after the tower). The Hilbert curve
  is at 99.94% (its clip is an approximation).
- Nozzle statistics when a machine settings file over a project names another
  printer (#56; cli_load_settings.cpp 686-691, 1158-1180).
- Third-party code (the checklist's own section): the owner's decision of
  R1041 is that only mathematics for slicing is ported. 77.8% of the
  symbols libslic3r uses from those libraries are ported or verified (318
  of 409; 35 of them mcut.h's enumerators and typedefs, 42 clipper's
  and boost::polygon's enumerators and types, which were ported and are
  paired by name since R1053, thirteen of Eigen's and CGAL's
  constants, types and namespaces since R1054, and Eigen's five dynamic
  float, integer and double types and `adjoint` since R1055), and 25
  engine call sites still use a crates.io stand-in (nalgebra, earcutr and
  boostvoronoi: twenty-two in the off arms of faithful gates, and
  boostvoronoi's other three called only from such arms). Threads, JSON, serialization, archives, XML, number
  parsing and boost's utilities are done with Rust's own tools (rayon,
  serde, zip, quick-xml, std) and not counted; where such a library's
  behaviour decides the result (a parallel sum's order, a hash map's
  iteration order, the text of a number), the calling code reproduces it.
  Still open in CGAL: the in-place operations `PMP::clip` does not ask
  for. `triangulate_hole`'s default call over CGAL's 3D Delaunay
  triangulation is ported (R1046) and takes the order of the
  triangulation's cell blocks as an input. qhull's 3D hull (Orient's
  `preprocess` and `orient`) is under way in `crates/qhull-min`, from
  qhull 2020.2, the version the engine links (`references/` carries
  2015's): `qh_qhull` with its merges, `qh_triangulate` and
  `qh_prepare_output` are bit for bit (R1048), and `its_convex_hull` runs
  on it through a port of `orgQhull::Qhull`, its facets, vertices and
  points (R1050); Orient's `orient` over a model is ported and its test
  is in the tree, and `TriangleMesh::convex_hull_3d` and SLA's
  `get_chull_rotations` run on the same hull (R1051). In `crates/mcut-min` the kernel's `dispatch` (9,138
  lines), `preproc`, the floating-polygon partitioning, the connected
  components and maps, the mc* entry points and every connected-component
  query are ported and verified
  (R1048, R1050), but for the exhaustive sealing arms preproc never asks
  for; MeshBoolean's mcut functions, `csg::perform_csgmesh_booleans_mcut`
  and `ModelObject::make_boolean` give the pin's results on it in native
  tests (R1050, R1051). In the pin only the desktop app's screens call
  them, so no job reaches them. The CGAL arm of the CSG booleans gives
  the pin's meshes too, and the .off files the library's kernel writes for
  a verbose debug context are written, the same names and bytes (R1052).
  CutSurface's ray counts run on cgal-min's AABB tree (R1053). CGAL's corefinement takes three orders
  from where the allocator placed memory (the two meshes, the face and
  edge box lists, the triangulation's face blocks): the port takes them as
  inputs, and MeshBoolean and CutSurface fix them (the pin's own layout
  for MeshBoolean: 432 of 432 with the recorded orders, 428 with the
  fixed ones).

`--simplify`, `--layout-plan`, calibration and the rest of
the command line are refused by `slicer_cli-rust` by name until ported.

## Tests

```sh
cargo test -p slicer-cli-rust
bash tests/rust-engine/test_slicer_cli_rust.sh target/debug/slicer_cli-rust
cargo test --workspace --no-run      # compiles; crates/libslic3r/HANDOFF.md lists what fails
bash tests/rust-engine/test_semantic_parity.sh   # needs slicer_cli, numpy, jsonnet, Benchy
```

## Before this is published

The working notes brought from the branch (`PARITY_STATUS.md`,
`semantic-parity.md`, `main-cpp-correspondence.md`, `parity/R*.md`,
`crates/libslic3r/PARITY.md`) and a few comments and probe paths under
`crates/libslic3r/src` still name temporary files and private notes of the
machine they were written on. They need the same scrub `HANDOFF.md` had.
