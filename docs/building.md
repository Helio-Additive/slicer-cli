# Building slicer-cli

slicer-cli builds one engine per build tree. Build it three times to get all
three programs:

| CMake option | Program | Engine source |
|-|-|-|
| `-DENGINE=bambu` (default) | `slicer_cli` | `references/BambuStudio` |
| `-DENGINE=orca` | `slicer_cli-orcaslicer` | `references/OrcaSlicer` |
| `-DENGINE=snapmaker` | `slicer_cli-snapmaker` | `references/SnapmakerOrca` |

The release builds run in GitHub Actions
(`.github/workflows/slicer-cli-ci.yml`) for Linux x86_64, Linux arm64, macOS
arm64 and Windows x86_64, all three engines each. That workflow is the full, tested recipe;
this page is the short form.

## Get the source

```sh
git clone --recurse-submodules https://github.com/Helio-Additive/slicer-cli.git
cd slicer-cli
```

The engines are git submodules, pinned to one commit each:

| Engine | Submodule | Pin | Version |
|-|-|-|-|
| Bambu Studio | `references/BambuStudio` | `7aff212` | 02.09.02.65 |
| OrcaSlicer | `references/OrcaSlicer` | `74449c7` | 2.5.4 |
| Snapmaker Orca | `references/SnapmakerOrca` | `4e2cec3` | 2.4.3 |

The Snapmaker Orca engine is a Snapmaker fork of OrcaSlicer. It builds with the
dependencies Snapmaker itself pins: its bundled Eigen 3.3.7 and the patched CGAL
5.4 that BambuStudio also pins (the same archive and patch). All three engines are built, tested,
packaged and released by the same workflow: `slicer_cli-snapmaker` ships beside
`slicer_cli` and `slicer_cli-orcaslicer`, with Snapmaker's own profile tree at
`resources/snapmaker/profiles`.

The submodules point at the upstream projects' official repositories and are
pinned to the commit of the release tag: `bambulab/BambuStudio` tag
`v02.09.02.65`, `OrcaSlicer/OrcaSlicer` tag `v2.5.4` and
`Snapmaker/OrcaSlicer` tag `v2.4.3`. From v2.4.2 Snapmaker Orca keeps its
own presets in a nested submodule, `submodules/Profiles`; the build copies them
with the rest of its resources into `resources/snapmaker` of the build folder
(`cmake/snapmaker_resources.cmake`), and the packages carry the same folder. The engine source is
used as it is (see "The override layer" below); no Helio commit lives inside
`references/`.

## Dependencies

Each engine keeps the dependency versions its own project pins, where the
platform allows it:

| Dependency | Bambu Studio engine | OrcaSlicer engine | Snapmaker Orca engine |
|-|-|-|-|
| CGAL | 5.4, commit `c58ac97e`, with Bambu's `0001-clang19.patch` | 6.2.1 on Linux and in macOS CI (the archive OrcaSlicer 2.5.4 pins); Homebrew's CGAL on a local macOS build (6.2 or newer); 6.2.1 from the overlay port `ci/vcpkg-overlays-orca/cgal` on Windows | as Bambu Studio |
| OpenCASCADE | 7.6.0 static on Linux; Homebrew's 7.9.3 bottle on macOS; vcpkg 7.9.3 on Windows | 8.0.1 static on Linux, macOS and Windows, with OrcaSlicer's `0001-BRepMesh-seam-pcurve-selection.patch` (Windows: the overlay port `ci/vcpkg-overlays-orca/opencascade` with the triplet in `ci/vcpkg-triplets-orca`) | as Bambu Studio |
| libnoise | bambulab/libnoise `7e7c98c0` | SoftFever/Orca-deps-libnoise `f25d5331` | as OrcaSlicer |
| Boost | 1.84.0 static on Linux, with Bambu's process patch | the same | the same |
| Assimp | required (model import) | not used | not used |
| OpenGL (plate pictures) | GLFW 3 on macOS (Homebrew) and Windows (vcpkg `glfw3`); EGL headers on Linux (`libegl-dev`) | the same | the same |

The CGAL 5.4 headers need one Boost MPL include that newer Boost no longer
pulls in; `libslic3r/bambustudio/cgal_54_compat.hpp` adds it without changing
the engine source. The Windows Bambu build takes CGAL 5.4 from the overlay
port in `ci/vcpkg-overlays/cgal`. OrcaSlicer 2.5 needs CGAL 6.2
(`MeshBoolean.cpp` includes `CGAL/boost/graph/border.h`); the pinned vcpkg
baseline has 6.1.1, so the Windows OrcaSlicer build takes 6.2.1 from the
overlay port in `ci/vcpkg-overlays-orca/cgal`, the same archive upstream pins.

The plate pictures load OpenGL with OrcaSlicer's own glad
(`references/OrcaSlicer/src/glad`, compiled into every engine's build). The
Linux program links no OpenGL library: it opens `libEGL.so.1` when it draws,
and a machine without it slices and says the pictures were not drawn. To draw
there, install libEGL with Mesa's EGL and DRI drivers (Ubuntu: `libegl1
libegl-mesa0 libgl1-mesa-dri`).

### Linux (Ubuntu 22.04) and macOS

`install_deps.sh` installs the system packages (apt or Homebrew) and builds the
pinned dependencies for one engine:

```sh
ENGINE=bambu ./install_deps.sh
ENGINE=orca ./install_deps.sh
```

On Linux it builds the engine's own pinned CGAL either way — 5.4 (Bambu, with
its Clang 19 patch) into `/opt/slicer-cli/cgal-5.4`, or 6.2.1 into
`/opt/slicer-cli/cgal-6.2.1` — and that prefix is what `-DCGAL_DIR` takes in the
configure command below. It also builds the engine's own OpenCASCADE: 7.6.0
into `/opt/slicer-cli/occt-7.6`, or for `ENGINE=orca` 8.0.1 with OrcaSlicer's
patch into `/opt/slicer-cli/occt-8.0`; the configure step finds the one for
`-DENGINE` by itself.

On macOS it builds the pinned 5.4 keg for the Bambu engine only: a local
OrcaSlicer build takes the CGAL Homebrew installs, which is not the 6.2.1 the
Linux build and the macOS CI build use (docs/engine-dependency-contract.md,
"Compatibility exceptions"). The macOS CI build holds Orca at 6.2.1 — its step
`Build macOS pinned CGAL (Orca)` builds that prefix from the CGAL 6.2.1 release
archive, and the configure step passes
`-DCGAL_DIR=/opt/slicer-cli/cgal-6.2.1/lib/cmake/CGAL`. Build the same prefix
locally when the engines' CGAL has to match.

For `ENGINE=orca` the script also builds OpenCASCADE 8.0.1 with OrcaSlicer's
patch into `/opt/slicer-cli/occt-8.0` on macOS, as on Linux, and the configure
step takes that prefix by itself. The build stops when the OpenCASCADE it finds
for the OrcaSlicer engine is not 8.0.1.

For the Bambu Studio and Snapmaker Orca engines on macOS it installs Homebrew's
bottle of OpenCASCADE 7.9.3 from a local tap (`slicer-cli/pinned`): Homebrew's
current formula is OpenCASCADE 8, which these two engines do not compile
against. With another version installed the script stops and names the command
that removes it; the build stops when it finds OpenCASCADE 8 for them.

On Linux the release build also links a static Boost 1.84.0; the
`linux-boost` job of the workflow shows how it is built (the Boost source,
its checksum and the Bambu patch it takes).

### Windows

Dependencies come from vcpkg at the commit the workflow pins
(`de03680510e75aa77d07750159adac4e570a6a81`):

```powershell
vcpkg install tbb eigen3 boost cgal "opencv[core]" assimp opencascade qhull cereal nlopt `
  openssl libpng zlib expat freetype libjpeg-turbo glfw3 --triplet x64-windows
# Bambu Studio and Snapmaker Orca engines: add --overlay-ports=ci/vcpkg-overlays for CGAL 5.4
# OrcaSlicer engine: add --overlay-ports=ci/vcpkg-overlays-orca for CGAL 6.2.1 and
#   OpenCASCADE 8.0.1 with OrcaSlicer's patch, and --overlay-triplets=ci/vcpkg-triplets-orca
#   so that OpenCASCADE is a static library
```

The OrcaSlicer engine links OpenCASCADE 8.0.1 statically because the package
holds the three programs in one folder with one set of `TK*.dll`: the 7.9.3
of the Bambu Studio and Snapmaker Orca engines. Give the OrcaSlicer engine its
own vcpkg install folder (or its own cache, as the workflow does): vcpkg does
not replace an installed OpenCASCADE 7.9.3 by itself.

The OrcaSlicer engine needs Visual Studio 2019 16.8 or newer: its build sets
`/Zc:lambda` and `/bigobj`, as OrcaSlicer's own build does.

libnoise is not in vcpkg, so build it before configuring, from the engine's own
pinned fork — `bambulab/libnoise` `7e7c98c` for the Bambu Studio engine,
`SoftFever/Orca-deps-libnoise` `f25d533` for OrcaSlicer and Snapmaker Orca. Install it into a
prefix of its own and pass that prefix as `-DCMAKE_PREFIX_PATH` in the Windows
command below; the workflow's "libnoise" steps do the same before they
configure:

```powershell
git clone https://github.com/bambulab/libnoise.git
git -C libnoise checkout 7e7c98c06a67d5203dd780b45e9a25d3ec930fd8
cmake -S libnoise -B libnoise/build -G "Visual Studio 17 2022" -A x64 `
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build libnoise/build --config Release
cmake --install libnoise/build --config Release --prefix C:\libnoise-prefix
```

## Configure and build

Linux and macOS:

```sh
cmake -S . -B build-bambu -G Ninja -DCMAKE_BUILD_TYPE=Release -DENGINE=bambu \
  -DCGAL_DIR=<the CGAL 5.4 prefix>/lib/cmake/CGAL
cmake --build build-bambu --target slicer_cli

cmake -S . -B build-orca -G Ninja -DCMAKE_BUILD_TYPE=Release -DENGINE=orca \
  -DCGAL_DIR=<the CGAL 6.2.1 prefix>/lib/cmake/CGAL
cmake --build build-orca --target slicer_cli
```

Add the prefixes of anything you built yourself (Boost, libnoise, qhull) to
`-DCMAKE_PREFIX_PATH`.

Windows (from a Visual Studio developer prompt; `$env:VCPKG_ROOT` is your own
vcpkg checkout — the CI runners call the same place
`VCPKG_INSTALLATION_ROOT`):

```powershell
cmake -S . -B build -G Ninja -DENGINE=bambu `
  -DCMAKE_TOOLCHAIN_FILE="$env:VCPKG_ROOT\scripts\buildsystems\vcpkg.cmake" `
  -DCGAL_DIR="$env:VCPKG_ROOT\installed\x64-windows\share\cgal" `
  -DCMAKE_PREFIX_PATH="<libnoise prefix>"
cmake --build build --config Release --target slicer_cli
```

Both trees build a program named `slicer_cli`; the package step renames the
OrcaSlicer one to `slicer_cli-orcaslicer`. A first build compiles the whole
engine library (about 1,500 files) and takes a while.

## The Rust engine

`slicer_cli-rust` is built by cargo, apart from the CMake build:

```sh
git submodule update --init references/BambuStudio   # Eigen for the FFI shims
cargo build --release -p slicer-cli-rust             # target/release/slicer_cli-rust, slicer-parity
```

It needs the Rust compiler `rust-toolchain.toml` names, a C++17 compiler, and
the Eigen 3 and Boost headers (`libeigen3-dev libboost-dev pkg-config` on
Ubuntu; `eigen boost pkg-config` from Homebrew). The shims find Eigen through
`EIGEN3_INCLUDE_DIR` or `pkg-config eigen3`, and Boost through
`BOOST_INCLUDE_DIR`, the CMake cache of `build-bambu/` or `build/`, or the
system prefixes. Which header versions the recorded parity scores were taken
with, and why that matters, is in
[docs/rust-engine/README.md](rust-engine/README.md). The program is not in the
packages, and there is no Windows build of it yet.

## Packages

`scripts/bundle-linux.sh` and `scripts/bundle-macos.sh` put a program, its
libraries and the engine's `resources` (profiles and engine data) into the
layout the release archives use. The program looks for its profiles in
`resources` beside it (`../resources` on Linux, where it sits in `bin/`). The
plate pictures need each engine's `resources/shaders` there too (the
workflow's package steps copy them).
`scripts/smoke-clean-host.sh` checks a package on a machine without the build
tools.

## Tests

The tests run against packaged programs:

```sh
tests/test-complete-slice-path.sh <package>/bin/slicer_cli <package>/bin/slicer_cli-orcaslicer
tests/test_diagnostic_events.sh <package>/bin/slicer_cli
tests/test_excluded_features.sh <package>/bin/slicer_cli
tests/test-packaged-slice.sh ...
```

`test-complete-slice-path.sh` covers both engines: the flags, the plate type
rules, model files other than STL, the result document and the exported
projects.

### Release hardening and Assimp I/O

On Linux and macOS, add `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON` to the Release
configuration above. After building, check the CLI and engine compile flags
and, on Linux, the executable's RELRO and immediate binding. For Bambu Studio,
run the Assimp test in a fresh directory for its temporary files.

```sh
python3 tests/test_hardening.py build-bambu/compile_commands.json build-bambu/slicer_cli
cmake --build build-bambu --target test_assimp_io
mkdir -p build-bambu/io-test
(cd build-bambu/io-test && ../test_assimp_io)
```

Run `python3 tests/test_model_imports.py` with the three packaged executable
paths to check layout imports, linked GLB files on Unix and export refusals.
On Linux, run `python3 tests/test_hardening.py --packaged` with those paths
after extracting the archive to check the final ELF headers.

### Fuzz the 3MF loader

Use a separate build tree with Clang, libFuzzer and AddressSanitizer. On macOS,
put Homebrew LLVM's `bin` directory first on PATH and pass
`-DCMAKE_AR=/usr/bin/ar -DCMAKE_RANLIB=/usr/bin/ranlib` on the first configure
so the static archives use Apple's format. Use the same dependency
prefixes as for a normal build. For example, with `CGAL_DIR` pointing at
the Bambu Studio CGAL package directory, run

```sh
CC=clang CXX=clang++ cmake -S . -B build-fuzz -DENGINE=bambu \
  -DCMAKE_BUILD_TYPE=Release -DCGAL_DIR="$CGAL_DIR" -DSLICER_CLI_FUZZ_3MF=ON
cmake --build build-fuzz --target fuzz_bbs_3mf
mkdir -p build-fuzz/corpus
cp tests/fixtures/calib_base.3mf build-fuzz/corpus/
(cd build-fuzz && ./fuzz_bbs_3mf -runs=100 corpus)
```

The option instruments the engine and its bundled libraries. Only
`fuzz_bbs_3mf` links the libFuzzer main function. Each input gets a fresh
temporary directory and model. Omit `-runs=100` for a continuous run.
Until the miniz callback leak is fixed, use both `ASAN_OPTIONS=detect_leaks=0`
and `-detect_leaks=0` for continuous runs. The sanitizer build omits
`_FORTIFY_SOURCE=2` so AddressSanitizer can intercept libc calls.
Pass a single file instead of the corpus directory to replay it.

## The override layer

The engine source under `references/` is never edited. When a libslic3r file
has to differ for a command-line build, a file with the same relative path
goes under `libslic3r/bambustudio/`, `libslic3r/orcaslicer/` or
`libslic3r/snapmaker/`, and CMake
compiles it in place of the engine's file (the "override layer" section of
`CMakeLists.txt`). Each override says what it changes and why, citing the
engine lines it replaces.

An override is a whole-file copy, so it also freezes that file at the commit
it was taken from: an engine bump does not reach it. Regenerate it from the
new pinned file with the same change re-applied, or the engine's own fixes to
that file are lost.

### Files that shadow engine source

| File | What it changes | In the current pin? | Can it move to the front end? |
|-|-|-|-|
| `libslic3r/bambustudio/libslic3r/Format/AssimpImport.cpp` | Installs `SingleFileIO` for read-only access to the canonical input and uses embedded textures only. | Based on `7aff212`. | No. The engine constructs its own importer and collects textures internally. |
| `libslic3r/bambustudio/libslic3r/Fill/FillFloatingConcentric.cpp` | Five crash/UB fixes: `is_floating` is kept the same length as `points` in both `rebase_at` (write the closure flag in place, never append); the floating-vertical-shell flag is read from the surviving line rather than one just erased; the extracted line's float flags are captured before `erase`/`insert` invalidate it; `prev`/`next` fall back to `curr` at the path ends instead of reading `path[-1]`/`path[size]`; the grid point buffer is owned by a vector that outlives the `EdgeGrid::Grid` query. Plus the engine's local `"../X.hpp"` includes rewritten as `<libslic3r/X.hpp>`. | Regenerated at v02.09.01.70: upstream changed the file once since v02.08.02.61 (the Arachne thresholds follow the nozzle that prints the fill, not the smallest one, and `wall_transition_length` is one nozzle diameter), and the override is that copy with the five fixes re-applied. The file is unchanged at v02.09.02.65 (`7aff212`). | No. All five are inside the fill path, and there is no front-end call site: the corrupting reads happen while a contour is resampled. The motivating input is `LV_nano_bag_rel_multipart.3mf` plates 2 and 3 (PR #25), where Windows PageHeap reported heap failure `0xC0000374`; the two use-after-frees were measured on a build whose only difference from the pin was elsewhere in the front end. |
| `libslic3r/bambustudio/libslic3r/Thread.cpp`, `libslic3r/orcaslicer/libslic3r/Thread.cpp`, `libslic3r/snapmaker/libslic3r/Thread.cpp` | In `name_tbb_thread_pool_threads_set_locale()`, the wait for every TBB worker to reach the naming barrier (`cv.wait` at line 246 of the engine's `Thread.cpp`; line 259 in OrcaSlicer 2.5.2) gets one deadline, 1 s after the barrier starts, shared by every task (`cv.wait_until`). TBB does not promise to run all `max_concurrency` tasks at once, and a worker that is never woken held every other thread in that wait for ever: a macOS CI slice hung 21 min there. After the deadline a thread goes on, and tasks TBB runs in later waves do not wait again; a task that runs later still counts and wakes the rest. A task that stops waiting at the deadline still names its thread. Only a worker that never gets one of these tasks stays unnamed and keeps the process locale, which the command line never changes from "C". | No. The wait has no limit at any of the three pins. `Thread.cpp` is byte-identical in BambuStudio 926a719 and Snapmaker Orca bac6fd5; OrcaSlicer changed other parts of the file by v2.5.2 (`f92a7c0`), so its override is that release's file with the same change. None of the three files changed at the current pins (`7aff212`, `74449c7`, `e8f1aa0`). | No. `Print::process` calls it (BambuStudio `Print.cpp:1946`, OrcaSlicer `Print.cpp:3311`, Snapmaker Orca `Print.cpp:2411`), once per process, and the wait is local to it; the front end cannot reach it. |
| `libslic3r/snapmaker/libslic3r/Fill/FillConcentric.cpp`, `libslic3r/snapmaker/libslic3r/Fill/FillConcentricInternal.cpp` | Each builds an `Arachne::WallToolPathsParams` and sets six of its eight members (`FillConcentric.cpp:86-91`, `FillConcentricInternal.cpp:30-35` at `bac6fd5`). `Arachne::WallToolPaths::removeSmallLines` reads the other two, `min_length_factor` and `is_top_or_bottom_layer` (`Arachne/WallToolPaths.cpp:682`), so leftover stack bytes decided which short odd lines of a concentric solid fill were dropped, and the same input could give different G-code from run to run. The overrides set the two members to 0.5 and false, the defaults OrcaSlicer gave them in `Arachne/WallToolPaths.hpp` (OrcaSlicer `e2fd46f82`). Plus the engine's local includes rewritten as `<libslic3r/X.hpp>`. | No. Snapmaker Orca 2.4.1, 2.4.2 and 2.4.3 (`4e2cec3`, the two files unchanged) leave the two members unset. OrcaSlicer has the fix from 2.5.0, so that engine needs no override. | No: the struct is built inside the engine's fill code. |

The rest of the layer is dependency compatibility, not engine logic:
`libslic3r/bambustudio/libigl/` (Eigen `DynamicSparseMatrix` API replacements)
and `libslic3r/bambustudio/cgal_54_compat.hpp` (the Boost.MPL include CGAL 5.4
used to get transitively). `libslic3r/snapmaker/libslic3r/libslic3r_version.h.in` adds a
file Snapmaker Orca does not have: the version header the front end includes,
filled from Snapmaker's own identity macros.

### The Print.cpp overrides are gone

Both engines' `Print.cpp` used to be shadowed for one hunk in
`Print::get_physical_unprintable_filaments`, which reads
`m_config.filament_printable.values[filament_idx]` with no bounds check
(OrcaSlicer v2.4.2 `Print.cpp:3229`, BambuStudio v02.08.02.61 `Print.cpp:3091`)
while walking every used filament. OrcaSlicer reads it with `get_at`, which
clamps, from v2.5 on (`Print.cpp:4973` at v2.5.2). The vector is short or empty only on this
build's flat-config path; the desktop sizes it before slicing.

`filament_printable` is a filament option (`Preset.cpp:1525` at v2.5.2,
`Preset.cpp:1088` at v02.08.02.61), so the desktop's own rule reaches it:
`Preset::normalize()` sizes every filament vector to the filament count,
filling a slot it has to add with that option's definition default
(`Preset.cpp:555-602` at v2.5.2, `442-487` at v02.08.02.61), and
`PresetBundle::full_fff_config` then assembles the slicing config out of the
normalized presets. No vector the engine slices with is ever shorter than the
roster.

The front end now does the same, so neither override is needed:

| Engine | Where |
|-|-|
| Bambu | `align_per_filament_config_vectors()` in `src/cli_filament_config.cpp`, called before `print.apply()`. It sizes every key `is_per_filament_config_key()` names — `filament_printable` included — to the roster, and `ensure_vector_config_sizes()` gives a missing or empty `filament_printable` its definition default first. |
| Orca | `normalize_filament_config_vectors()` in `src/cli_filament_config.cpp`, called immediately before `print.apply()`. It applies the `Preset::normalize` rule over the engine's own `Preset::filament_options()` list. Only a vector shorter than the roster is resized; one already at the roster length keeps every value it holds, so a project's own `filament_printable` is never overwritten. |

The files the build leaves out of each engine, and why:

| File | Why |
|-|-|
| `PostProcessor.cpp` | runs user scripts on the G-code; neither official command line runs them |
| `GCodeSender.cpp` | sends G-code to a printer over the network |
| `OpenVDBUtils.cpp`, `SLA/Hollowing.cpp` | SLA only; needs OpenVDB |
| `CutSurface.cpp` | mesh cutting; needs the CGAL 5 API on every platform |
| `PressureEqualizer.cpp` | not used by the FDM profiles |
| `LogSink.cpp` | logs into a GUI widget |
| `NSVGUtils.cpp` (Bambu) | replaced by the override without the wxWidgets image path |

## Pellet printers (OrcaSlicer engine)

The features of [GingerSlicer](https://github.com/gingeradditive/GingerSlicer) for pellet printers are
in `libslic3r/orcaslicer-pellet`:

- `files/`: whole files that the engine does not have.
- `patches/`: the hooks in the engine's own files, one patch per feature.

`cmake/pellet_engine.cmake` copies the engine's `src/libslic3r` into the build tree (`engine-src`), adds
the files and applies the patches in order. `references/` is only read. If a patch does not apply after
an engine update, the configure step stops and names it: redo that patch against the new source.

Every hook acts only when the printer profile sets `pellet_modded_printer`. For any other printer the
G-code must stay byte for byte what it is without the patches, apart from the time in its first lines:
its settings block does not list the pellet settings (`0007-settings-block.patch`, `is_pellet_setting`
in `files/GCode/PelletGCode.hpp`; a new pellet setting goes in there too).

What differs from GingerSlicer:

| Setting or feature | Here |
|-|-|
| `use_extruder_rotation_volume` | off by default: its command replaces the calibration of the printer |
| `adaptive_layer_height` | named `pellet_adaptive_layer_height`: the engine drops the old name from every profile |
| `exclusion_volumes` | not ported: `bed_exclude_volumes` does the same |
| Multi-line infill | the engine's own, which is newer |
| Single path | fills every island of a surface, and leaves doubled lines at the wall |
| Flow ramps | go below 1 mm/s, so a thick bead reaches the lowest flow asked for; the speed is rounded down, never up; a tower and custom G-code stay as they are; no arcs |
| Heating zones and screw | also set at a change of filament, before its start G-code; the commands for the screw and the feeder are written for Klipper only |
| Wall ribs | a rib rests only on walls that print ribs with the same line widths, so ribs that are on in the upper part only start where something solid is below them. A rib never crosses the walls of another height range or modifier. No ribs for a wall that OrcaSlicer prints after the infill, for walls of two filaments and with Z contouring |
| Adaptive layers | never thinner than the printer allows; a height range keeps its own layer height, however thin it is; the checks for the prime tower and for organic supports see the adaptive layers |
| Cooling by bead size | also counts for a filament that goes on at the layer height of the one before it |

`profiles/orca` holds the printer profiles that we add to OrcaSlicer's. The package copies them into
`resources/profiles-orca`. A binary run from a checkout reads `references/` and does not see them;
`tests/test_g5_ultra_profile.sh` shows how to lay out a folder that does.

## Moving an engine pin

Moving a submodule to a newer engine commit can change the dependencies and
the override layer. Check the engine's own `deps` folder for version changes,
rebuild both engines on all three systems, and run the tests. The workflow's
caches are keyed by the pinned versions.
