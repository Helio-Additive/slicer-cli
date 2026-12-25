# Engine bump: expected diff

This bump moves the Snapmaker Orca engine only.

| engine | was | is |
|-|-|-|
| BambuStudio | `7aff212` = v02.09.02.65 | the same |
| OrcaSlicer | `74449c7` = v2.5.4 | the same |
| Snapmaker Orca | `e8f1aa0` = v2.4.2 | **`4e2cec3`** = **v2.4.3** |

`4e2cec3` is one squashed release merge (upstream pull request 1368); the
commits named below are the ones inside it. No file under `references/` is
edited. The earlier bump's record is in this file's history (`8b22679`).

## What changed upstream in the parts slicer-cli compiles

`src/libslic3r`: 29 files (+2,915 / -896). The slicing code changes in four ways:

| Change | Upstream | Effect |
|-|-|-|
| `SET_VELOCITY_LIMIT` lines are read by a small parser, with regular expressions compiled once as the fallback (`GCodeProcessor.cpp` 3951-4079) | f1eb3806, cf2c7e31 | Reading Klipper G-code is faster: `--gcode-timing`, and the estimate at the end of a slice |
| G-code is built in blocks and not copied from string to string (`GCodeString.hpp`, `GCodeArena.hpp`, `GCode.cpp`, `GCodeWriter.cpp`, cooling, pressure advance, fan, spiral vase); seam data is not computed twice for shared objects; the export pipeline uses at most six threads | f1eb3806, cf2c7e31, 80ddab97 | Speed and memory. Meant to leave the G-code as it was |
| With `wipe_tower_wall_gap` off, the nozzle travels to the tower at the lifted height after a tool change and only then goes down (`GCode.cpp`, `append_tcr2`); empty tower results are merged without a move (`WipeTower2.cpp`) | f1a667ae | G-code changes on multi-filament plates with the wall gap off |
| With the tower at the bed edge, where the detour back does not fit on the bed, the nozzle travels straight back to the wipe start before it loads filament | 1472d55d | G-code changes for a tower at the bed edge |

No setting was added, removed or given a new default, and `submodules/Profiles`
is the same commit, so the presets do not change. The dependencies the build
takes from the engine's `deps/` (CGAL, OpenCASCADE, Boost, libnoise, Eigen)
keep their versions.

## What the front end had to change

Nothing. The engine files the override layer replaces (`Thread.cpp`,
`FillConcentric.cpp`, `FillConcentricInternal.cpp`) are the same at both
releases, and so are the command line (`Snapmaker_Orca.cpp`), `Preset.cpp`,
`Plater.cpp`, `PartPlate.cpp` and every GUI source the plate pictures copy.
`scripts/plate_pictures/snapmaker.py` was run at the new pin; only the pin in
the copies' headers changed.

## Changed for a caller

- The G-code and `Application` of an exported project name Snapmaker Orca
  2.4.3. The file version check compares major and minor only, so projects
  saved by 2.4.3 were read before and still are.

## Old against new

Generated models on the Snapmaker U1 (0.4 nozzle) with its generic PLA: the
released Linux arm64 program (2.4.2) and this branch's CI build, in the same
Ubuntu 22.04 container on 4 cores. Each cube was sliced twice per build; both
builds give the same G-code every time.

| Input | G-code difference |
|-|-|
| One 20 mm cube | none but the version line |
| Two cubes, one filament each, prime tower, 100 tool changes | none but the version line |
| The same with `wipe_tower_wall_gap` off | 100 travel moves added, one per tool change, before the nozzle goes down; the `F30000` of 99 Z moves is now on that travel. Everything else is the same text; some progress, preheat and extrusion lines trade places with their neighbours. Same estimated time |
| Star-shaped tower, 45.2 MB of G-code, 37,409 `SET_VELOCITY_LIMIT` lines | none but the version line |

| Time | 2.4.2 | 2.4.3 |
|-|-|-|
| `--gcode-timing` on two copies of the 45.2 MB file, three runs | 31.6 to 34.8 s | 1.4 to 1.5 s |
| Slicing that model, one run | 32.3 s | 15.4 s |

The two programs report the same print time for the file, 21,618.6 s. The
tower at the bed edge (1472d55d) was read, not measured: these cubes make no
detour.
