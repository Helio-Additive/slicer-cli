# Engine bump: expected diff

This bump moves all three engines to their projects' latest releases.

| engine | was | is |
|-|-|-|
| BambuStudio | `56a57d0` = v02.09.01.70 | **`7aff212`** = **v02.09.02.65** (485 commits) |
| OrcaSlicer | `f92a7c0` = v2.5.2 | **`74449c7`** = **v2.5.4** (169 commits) |
| Snapmaker Orca | `bac6fd5` = v2.4.1 | **`e8f1aa0`** = **v2.4.2** (35 commits) |

Upstream `libslic3r`: Bambu Studio 105 files (+8,844 / -2,000), OrcaSlicer
42 files (+1,230 / -429), Snapmaker Orca 47 files (+3,121 / -772). No
dependency the build takes from an engine's `deps/` changed version (CGAL,
OpenCASCADE, Boost, libnoise); Bambu Studio's new OpenMeshCraft patches are
for a backend slicer-cli leaves out. No file under `references/` is edited.
A version bump is expected to change G-code; this file records what the
change *is*, so a reviewer can tell expected drift from a defect.

## What the front end had to change

Every item is a port of the official command line or the desktop at the new
pin, cited in the code.

| Change | Where | Why |
|-|-|-|
| Snapmaker presets from its profiles submodule | `cmake/snapmaker_resources.cmake`, `CMakeLists.txt`, `src/cli_snapmaker.cpp`, the three package steps, two tests | Snapmaker Orca 2.4.2 keeps `Snapmaker.json` and `Snapmaker/{filament,machine,process}` in `submodules/Profiles` (4aacbb2) and its build mirrors them into its own source tree (`cmake/SyncSnapmakerProfiles.cmake`). slicer-cli makes the same tree in the build folder and in the package (`resources/snapmaker`) |
| Three new Bambu flags | `src/cli_import_positions.cpp`, `src/cli_load_settings.cpp`, `src/cli_flag_support.cpp` | `--import-positions` (9c83b9d4), `--switch-process` (4911007f, `CLIUtils.cpp` compiled from the reference), `--old-to-new-filament-map` (ed6a9367). The OrcaSlicer and Snapmaker programs refuse them by name |
| No single-diameter plate refusal | `cli_load_settings.cpp`, `cli_plate_print.cpp`, `cli_result_json.cpp` | Bambu Studio dropped it (1a0e2f59); -108 stays reserved |
| Multi-diameter mode | `cli_nozzle_diameter.cpp`, `cli_nozzle_options.cpp`, `cli_arrange_geometry.cpp`, `cli_check_downward.cpp` | the mode from the command line and off without rules (63adf651), slot diameters (feb2f962, e7a27ad8), tool changes ignored (69064253), TPU285 nozzles (f802666f, 29e5765f), nozzle-change flush and the layer grid in the tower estimate (651274d6, PartPlate.cpp) |
| Project checks | `cli_load_project_archive.cpp` | filament variant lengths (5781b5a2) and colours (69e305c3) as the official checks them |
| Plate pictures | `src/plate_pictures/` | copied again from the new pins; MSAA off for command-line pictures (49c51d3c); OrcaSlicer draws a selected volume in its filament colours (3a8e4beb) |
| OrcaSlicer filament map and variant columns | `cli_nozzle_options.cpp`, `cli_plate_print.cpp` | a filament the map leaves out prints on nozzle 1 (7bedd6b4); one variant column per filament (e64d6e79) |
| macOS link | `CMakeLists.txt` | CoreFoundation, as Bambu Studio's libslic3r links it (read, not built here) |

Already covered: OrcaSlicer 862ded4b (plates matched on the saved bed before a
bed move; slicer-cli builds plate membership on the file's own grid) and
Snapmaker Orca's file version check (b070bcf: compared with its own 2.x version,
newer files only, as slicer-cli already did). Not ported: the project refresh
branch OrcaSlicer f397dfb7 changes (slicer-cli never ported project refresh).

## Changed on purpose

- A Bambu Studio plate that uses one nozzle diameter in multi-diameter mode
  slices; it was refused with -108.
- New refusals on the Bambu build, as the official command line refuses:
  -18 for a filament colour it cannot read, -6 for filament variant lists of
  the wrong length, and -2/-3/-6 for the new flags' inputs.
- `extruder_ams_count` for a one-extruder rack in estimate mode is
  `"1#0|4#0"`, was `"0#0"` (32e4cd55).

## Changed by the engines and their profiles

- OrcaSlicer: a bed temperature of 0 on a printer other than Bambu Lab's is a
  warning, no longer the -61 refusal (43c34c8c). The shipped U1 trio on its
  default Textured PEI plate now stops at the first-layer check (-103), which
  names the plate.
- OrcaSlicer: a Bambu Lab printer's arcs are timed as one smooth move
  (bf41994f), so `--gcode-timing` with `--printer-vendor-bbl true` reads
  shorter on G-code with arcs.
- Bambu Studio: the PLA presets state an Engineering Plate temperature, 55,
  where they had 0 (7ead3450). A project saved with 0 that does not list the
  key as changed takes 55, and the plate hint of a -61 refusal names the
  Engineering Plate first.
- Bambu Studio: a project whose `filament_extruder_variant` and
  `filament_self_index` do not cover every filament is refused (-6,
  5781b5a2), as the official command line refuses it.
- Snapmaker Orca: profiles 02.03.09. The U1 has its own generic PLA,
  `Generic PLA @U1 0.4 nozzle`, which is also its default filament; plain
  `Generic PLA` no longer lists the U1 and is refused for it by name. Its
  presets changed start and filament G-code, plate temperatures and ramming,
  so a project saved by 2.4.1 that does not list those as changed takes the
  new values.

## Old against new: the real projects

See the pull request for the run on its final head.
