# Command-line reference

Flags that share a name with Bambu Studio's or OrcaSlicer's own command line
behave the same way.

A package holds three programs. `slicer_cli` slices with the Bambu Studio
engine, `slicer_cli-orcaslicer` with the OrcaSlicer engine and
`slicer_cli-snapmaker` with the Snapmaker Orca engine. The "Works in" column of
each table names the programs that take the flag:

- all binaries
- slicer_cli only (Bambu Studio engine)
- slicer_cli-orcaslicer and slicer_cli-snapmaker (the OrcaSlicer engines)
- slicer_cli and slicer_cli-orcaslicer

A flag that a program does not take is refused by name, with the program that
has it, before anything is loaded.

`--help` prints the same list for the program you run.

## Two ways to call it

The default call slices one plate and writes one G-code file:

```sh
slicer_cli model.3mf --plate 1 -o plate1.gcode
```

The official call, as the desktop apps' own command lines take it, slices the
plates you name and writes `plate_N.gcode` files and `result.json` into a
folder:

```sh
slicer_cli model.3mf --slice 0 --outputdir out            # every plate
slicer_cli model.3mf --slice 2 --outputdir out --export-3mf sliced.3mf
```

With `--slice 0` on a project of several plates, every plate is checked
(bed, settings) before any plate is sliced, as the official command lines do.
A plate that fails ends the run, and no plate's G-code is written.

Every flag below works with both calls unless its row says otherwise.

## Input files

Give one or more model files. A project 3MF (one saved by Bambu Studio,
OrcaSlicer or slicer-cli) comes first; other files are added to its plate.

| Kind | Extensions | Works in |
|-|-|-|
| Project or geometry 3MF | `.3mf` | all binaries |
| STL, OBJ, AMF | `.stl`, `.obj`, `.amf` | all binaries |
| STEP | `.step`, `.stp` | all binaries |
| glTF, FBX | `.glb`, `.gltf`, `.fbx` | slicer_cli only (Bambu Studio engine). Embed buffers and textures in the input file. glTF and GLB files with external buffers or textures are refused. FBX external textures are skipped. |
| SVG | `.svg` | slicer_cli-orcaslicer and slicer_cli-snapmaker (the OrcaSlicer engines) |

A project 3MF brings its printer, process, filaments and plates. Any other
file needs a printer: name one with `--printer-preset`, or give settings files
with `--load-settings`, `--machine` or `--config`. A 3MF that holds only
geometry (no `Metadata/project_settings.config`, or one that names no
printer, as OrcaSlicer saves its sample models) is treated like an STL: it
takes the named presets in full and keeps its objects' own filaments. A
member of the archive with a rooted path (`C:/slicer-created/x`,
`//server/share/x`, `\server\share\x`, `/x`) is skipped: nothing is written for
it, inside or outside the run's own folder, a `ThreeMfMemberSkipped` event names
it, and the project loads as it does in the desktop app, whose loader skips
such a member too.

`--printer-preset` on a project 3MF moves the project to that printer, the way
the desktop app's printer list does: the printer's process is the one the
desktop selects for it (or the project's own, while the printer is one it
suits), and the plate is moved onto the new bed.

The settings the project's maker changed stay. A project lists the process
settings its maker changed from the preset (`different_settings_to_system`):
their supports, wall count, infill and so on. Those values are kept over the
process the new printer or `--process-preset` brings, as the desktop keeps
them when it asks to transfer the modified settings, and a setting flag
(`--wall-loops 2`) still wins over both. The `presets_resolved` event
`MakerSettingsKept` lists the kept settings (`kept`) and those not kept
(`not_kept`, with the maker's value and the run's in `not_kept_values`): a setting the named process file itself changes, and the prime
tower switch when the new printer has another number of nozzles, and a
setting whose value the project's own preset has too today, when the new
process has another (loading the project takes it off the changed list, as in
the desktop app, which then has nothing to transfer). A setting
not kept is also in `settings_replaced_by_presets`. The prime tower moves
inside the new bed when its saved place is off it (`PrimeTowerMoved`), and a
project whose filaments have more than one colour keeps its tower when the
same filament preset is named for every slot: a different colour is a
different filament. A project made for a printer this engine does not have
is still moved to a printer it has (`ProjectPrinterNotInEngine`), where the
engine reads the project's settings. `slicer_cli` reads the settings of a
project whose `Application` is Bambu Studio's (`BambuStudio-...`) only, as
Bambu Studio does. OrcaSlicer writes that name too, so an OrcaSlicer project is
read as a Bambu Studio one. Of any other project, such as a Snapmaker Orca one
(`Snapmaker_Orca-...`), it takes what Bambu Studio takes: the geometry, the
colours and each object's own settings and filament, on one plate. It slices
them with the presets the run names, whatever printer the project was saved
for, and the `model_loaded` event `ProjectSettingsNotRead` names what the
project held that is not kept: its printer, process and filaments, and its
plates. With no printer named such a project is refused (-2), and the message
names the binary that reads its settings. The filaments added for its objects
take the app's colours, not the file's. A project with mixed filaments
(`mixed_filament_definitions`, as Snapmaker Orca saves them) given alone is
the exception, as in Bambu Studio 2.9.2: the run takes its physical filaments
in the file's colours, each the run's filament where that is the file's
material and else a preset of that material for the printer, then makes its
mixed filaments after them, so every object keeps its filament number
(`presets_resolved` event `MixedFilamentsTakenFromProject`;
`ProjectSettingsNotRead` then names only what is still not kept). `slicer_cli-orcaslicer` reads a
Snapmaker Orca project, and `slicer_cli-snapmaker` a project that names itself
`OrcaSlicer-...`, as a project, settings and plates, as their apps do.

A Bambu Studio project states `filament_notes` as one value; OrcaSlicer and
Snapmaker Orca keep one per filament. Each filament takes the value
(`config_normalized` event `FilamentSettingReadPerFilament`) and the project
loads over its presets like any other.

The filaments a model uses. Model files sliced with presets by name get a
filament for every filament number their objects, parts or paint use, as the
desktop apps give a loaded model: with one `--filament-preset` and a part in
filament 3, the run has three filaments. Each added filament is a copy of the
last one named. The filaments take the colours the 3MF's own settings file
states; an added filament the file states no colour for takes the next colour
of the app's list (`presets_resolved` event
`FilamentsAddedForModel`). Name every filament to choose them. In the
BambuStudio build the prime tower those filaments need is put inside the plate
(`PrimeTowerMoved`), unless `--wipe-tower-x` / `--wipe-tower-y` or `--arrange 1`
place it. With settings
files in place of presets the run has the filaments the files bring, and a
plate that uses a higher number draws a `warning` event
`PlateFilamentNotDefined`.

One filament per toolhead. On a printer with several nozzles that does not
feed many filaments to one nozzle (the Snapmaker U1 has four toolheads), a
plate that uses more filaments than the printer has toolheads is refused
(-2, `plate_error` event `MoreFilamentsThanToolheads`, whose `filaments`
list gives each one's number, colour and material); `--replace-filament`
prints one filament's parts and paint with another. A job that defines
more filaments than toolheads, each plate within them, slices with a
`warning` event of the same tag.

A plate within the count may use any filament numbers on a Snapmaker U1
(filaments 1, 5 and 6): the engines write a filament's number as its tool
(`T0`, `T4`, `T5`), and the U1 takes, when the print starts, which of its
toolheads holds each tool of the file. Its firmware knows 32 tools for 4
toolheads; with nothing set, every tool above `T3` prints from the first
toolhead. Such a plate slices with a `warning` event `ToolheadMapNeeded`,
whose `tools` list gives each filament's number, tool, colour and material,
for whoever starts the print. On another printer of this kind a filament
number above the toolhead count is refused, with the tool the G-code would
call. A Bambu Lab printer is not checked this way: it maps filaments onto
its nozzles. A Snapmaker
Orca mixed filament (a number above the real filaments, printed by taking
turns between two or more of them) counts as the real filaments it is made of.

A settings file given to any of these flags is read the way the desktop reads
a preset: if it states `inherits`, the file's parents are resolved out of this
engine's own profiles tree and applied under the file's own values, so a file
the package ships — which holds only its differences from its parents — means
the same here as it does in the desktop app. A parent this engine does not
ship refuses the run before slicing, naming the preset to pass instead.

The desktop's own files load too: a preset saved from the settings panel
carries no `type` (the kind comes from the keys it states, or from the flag
that read it), and an "Export current configs" file carries an empty `from`.

Model files are placed the way the desktop apps place them when you add a
file: the first object at the centre of the bed, the next ones in the nearest
free spot, each lowered onto the bed. With `--slice`, several objects from
model files are then arranged, as the official command lines arrange model
files. With `--arrange 0` or `--arrange 1` a model file keeps its own
coordinates instead of this placement (and `1` then arranges it). A model that looks like it was saved in
meters or inches is reported (`model_warning` event `ModelUnitsLookWrong`,
and in `result.json`'s `error_reason` when the plate then fails);
`--convert-unit` converts it, and says so when it changed nothing
(`ConvertUnitNotApplied`: the engine converts only a model its own test takes
for meters or inches; `--scale 25.4` or `--scale 1000` converts any model). The test looks at the size the run slices: a
model `--scale` brings to a normal size is not reported. The load also says
what it did to a mesh and what the slice makes of it (`model_warning` events):
`MeshRepaired` with the repair counts (for an STL, `facets_removed`: the
triangles of the file the load dropped), `MeshNotClosed` with the open edges,
`MeshNotManifold` with the edges shared by more than two triangles and the
points where surfaces touch (`slicer_cli` only: the Orca engines do not count them),
and `ModelHasSeveralBodies` when one file holds several separate bodies,
which are sliced as one object. An object larger than the bed is scaled down to
fit when it is far too large, as the desktop does, and reported.

### Assemble lists

`--load-assemble-list list.json --slice 0 --outputdir out` builds the plates
from a list instead of model files, as the official command lines do (no
model files with it; slicer_cli-orcaslicer also takes no transforms with it).
Every plate of the list is sliced, whatever plate `--slice` names. The list:

```json
{"plates": [
  {"plate_name": "left", "need_arrange": true,
   "plate_params": {"sparse_infill_density": "25%"},
   "objects": [
     {"path": "part.stl", "count": 2, "filaments": [1, 2],
      "assemble_index": [0], "pos_x": [60], "pos_y": [60], "pos_z": [0],
      "print_params": {"wall_loops": "3"},
      "height_ranges": [{"min_z": 0, "max_z": 5, "range_params": {"sparse_infill_density": "50%"}}]}],
   "assembled_params": [{"assemble_index": 1, "print_params": {"wall_loops": "4"}}]}]}
```

- `plate_params` are the plate's own settings; `print_params` and
  `height_ranges` an object's.
- A height range's `range_params` are the settings that band slices with. The
  band's layer height is `layer_height` in `range_params`; a band that states
  none keeps the object's own layer height (its `layer_height`, else the
  project's), and the run says so with a `config_normalized` event,
  `RangeLayerHeightFilled`. The same holds for a 3MF's own height ranges
  (`Metadata/layer_config_ranges.xml`): one that states no layer height keeps
  the object's, as the desktop's height-range editor always writes one.
- `count` copies of each part. Each per-copy list (`filaments`,
  `assemble_index`, `pos_x`, `pos_y`, `pos_z`) holds one value per copy or one
  value for all.
- `filaments` are filament numbers of this run: 1 is the first filament
  named with `--filament-preset` or `--load-filaments`, and 0 is the default
  filament. A number the run has no filament for is refused (-2) on all
  binaries; the sentence names the object, the number and the count. Without
  this rule the engine prints the object with the first filament and says
  nothing. The official command lines have the rule only for
  `--load-filament-ids`.
- Parts with the same `assemble_index` above 0 are merged into one object,
  `assemble_<n>`, whose settings come from `assembled_params`.
- `need_arrange` arranges the plate; otherwise the objects stay at their
  positions. A copy is moved by its own position from where the first copy is.
- STL parts, and OBJ parts (an OBJ's colours become filaments; on slicer_cli
  that needs `--load-filaments`). slicer_cli also reads `"subtype"` (`normal_part`,
  `modifier_part`, `negative_part`, `support_enforcer`, `support_blocker`)
  for a part that is merged into another.

A missing list or part is -3, a list that cannot be read or has wrong counts
-5, an unreadable part -6, a part of another kind -2, and a plate that does
not fit -21.

### Progress pipe

On Linux, `--pipe NAME` writes the official progress lines into the named
pipe NAME (make it with `mkfifo` and read it before the run starts; a pipe
nobody reads within 1 second is left unused). One JSON object per line:

```json
{"message":"Slicing begins","plate_count":2,"plate_index":1,"plate_percent":4,"total_percent":4}
```

A slicing warning comes as `"warning"` in place of `"message"`. As in the
official command lines, the pipe carries the latest step each time its writer
wakes, so a fast slice can skip steps; the run ends with `"All done, Success"`
at 100. Before "Exporting 3mf" (97) comes "Generate thumbnails" (94), as in
the official ones.

## Plate type

The plate type (`curr_bed_type`) follows the desktop app:

1. a project 3MF keeps its own plate type, and a plate with its own type uses
   it;
2. a model file takes the type the desktop app picks for the printer:
   - Bambu Studio: the printer model's default plate (for example Textured
     PEI Plate on the A1 mini, X1 Carbon, P1S and H2D), else High Temp Plate;
   - OrcaSlicer: the printer preset's `default_bed_type`, else the type for
     its printer model (Cool Plate for the Bambu Lab X1, P1 and A1 models),
     else High Temp Plate;
3. `--curr-bed-type` wins over both, for every plate.

| Program | `--curr-bed-type` values |
|-|-|
| slicer_cli | Cool Plate, Engineering Plate, High Temp Plate, Textured PEI Plate, Supertack Plate |
| slicer_cli-orcaslicer | Cool Plate, Engineering Plate, High Temp Plate, Textured PEI Plate, Textured Cool Plate, Supertack Plate |

Any other value is refused with this list (return code -2).

## Flags

A switch (a flag whose value column is empty or says `=0` or `=1`) takes no
separate value, as on the official command lines (`DynamicConfig::read_cli`,
Config.cpp 1719-1726 at both pins): `--normative-check` or
`--normative-check=1` turns it on, `--normative-check=0` turns it off, and
`--normative-check 0` turns it on and reads `0` as a model file. Every other
flag takes its value as the next word or after `=`.

### Files and presets

| Flag | Value | What it does | Works in |
|-|-|-|-|
| `-o`, `--output` | file | G-code file of the default call (default `output.gcode`) | all binaries |
| `--plate` | N | Default call: the plate of a 3MF to slice (1-based) | all binaries |
| `--printer-preset` | name | A printer preset by name (a system preset, or one `--user-presets` gives), every parent applied; on a project 3MF, the printer the project moves to | all binaries |
| `--process-preset` | name | A process preset by name, system or user (default: the printer's) | all binaries |
| `--filament-preset` | name | A filament preset by name, system or user; repeat for more filaments | all binaries |
| `--user-presets` | file or folder | A person's own presets: a preset file, a desktop export archive, or a folder of them; repeat for more. They are picked by name with the three flags above (see "User presets") | all binaries |
| `--filament-map` | "1[,2...]" | Printers with a left and a right extruder (H2D, H2D Pro, H2C, X2D): the one each filament prints with, one value per filament (1 = left, 2 = right); sets `filament_map_mode` to `Manual` (see "Every print setting") | slicer_cli and slicer_cli-orcaslicer |
| `--machine` | file | A printer settings file (JSON) | all binaries |
| `--process` | file | A process settings file (JSON) | all binaries |
| `--filament` | file | A filament settings file (JSON) | all binaries |
| `--config` | file | A settings bundle (JSON) | all binaries |
| `--load-settings` | "machine.json;process.json" | Printer and process settings files, merged over the project's | all binaries |
| `--load-filaments` | "f1.json;f2.json;..." | Filament settings files, one per filament | all binaries |
| `--load-defaultfila` | `=0` or `=1` | Use the first filament file for filaments without one | all binaries |
| `--uptodate` | | Update the project's settings to the current system presets | all binaries |
| `--uptodate-settings` | "machine.json;process.json" | The system printer and process files for `--uptodate` | all binaries |
| `--uptodate-filaments` | "f1.json;..." | The system filament files for `--uptodate` | all binaries |
| `--estimate-mode` | | After a printer change, fill filament presets and extruder state for an estimate | slicer_cli only (Bambu Studio engine) |
| `--switch-process` | `=0` or `=1` | After a printer change (a Bambu Studio project, `--load-settings` with another printer, no process given): take the new printer's system process of the same layer height and keep the settings the project's maker changed; anything that fails keeps the project's process. `result.json` reports it as `process_switch` | slicer_cli only (Bambu Studio engine) |
| `--old-to-new-filament-map` | "1,2,3" | Remap a project's filaments to a new list: one 1-based new filament per old filament. The new list is `--filament-colour` with `--filament-is-mixed` (and `--filament-mixed-components`, `--filament-mixed-sublayer-ratios`, `--filament-mixed-gradient` for mixed slots), one `--load-filaments` preset per new filament (`--load-defaultfila` fills empty and mixed slots); objects, parts, paint and tool changes follow the map. A bad list is refused (-2) | slicer_cli only (Bambu Studio engine) |
| `--import-positions` | file | Place a Bambu Studio project's objects (and each plate's prime tower) from a positions file the desktop arrange exports (`"type": "bbs_arrange_config"`) instead of transforming and arranging them; each object then prints on the plate its place is on. Refused (-2) for input that is not a Bambu Studio project, with any of `--arrange`, `--orient`, `--rotate`, `--rotate-x`, `--rotate-y`, `--scale`, `--repetitions`, `--convert-unit`, `--assemble`, `--ensure-on-bed`, `--clone-objects`, `--load-assemble-list`, `--allow-rotations`, `--allow-multicolor-oneplate`, `--avoid-extrusion-cali-region`, or for a file of another printer model; a missing file is -3 and an unreadable one -6 | slicer_cli only (Bambu Studio engine) |
| `--load-filament-ids` | "1,2,3" | The filament of each loaded object | all binaries |
| `--clone-objects` | "1,3" | Copies of each loaded object | all binaries |
| `--load-custom-gcodes` | file | Plate custom G-code (tool changes, pauses) from JSON | all binaries |
| `--skip-modified-gcodes` | `=0` or `=1` | Keep the system presets' G-code where the project changed it | all binaries |
| `--allow-newer-file` | `=0` or `=1` | Slice a 3MF saved by a newer app version | all binaries |
| `--allow-substitution` | | With `--slice`: slice a 3MF whose values this engine has to substitute | all binaries |
| `--project-settings-as-saved` | | Slice a project with the values saved in the file | all binaries |
| `--no-plate-pictures` | | Draw no plate pictures and no G-code thumbnail (see "Plate pictures" below); the official command lines have no such switch and always draw them | all binaries |
| `--datadir` | folder | Accepted; no effect (slicer-cli keeps no settings between runs; a person's presets are given with `--user-presets`) | all binaries |

**User presets.** `--user-presets PATH` takes the presets a person made in the
desktop app, the way its import takes them (`PresetBundle::import_presets`,
BambuStudio `PresetBundle.cpp` 1024 at 56a57d0, OrcaSlicer 2355 at f92a7c0,
Snapmaker Orca 935 at bac6fd5), over this engine's system presets:

- a preset file (`.json`) as the app saves or exports it: its `name`, a
  `version`, its parent in `inherits` (or none), and the key that tells its
  kind (`printer_settings_id`, `print_settings_id` or `filament_settings_id`);
- an export archive: `.bbscfg`, `.bbsflmt`, `.zip` (slicer_cli);
  `.orca_printer`, `.orca_filament`, `.orca_bundle`, `.zip`
  (slicer_cli-orcaslicer); `.orca_printer`, `.orca_filament`, `.zip`
  (slicer_cli-snapmaker);
- a folder: every file of those kinds in it and below it, so a desktop
  app's user folder (`<data folder>/user/default`) works as it is.

A preset is picked by its `name` with `--printer-preset`, `--process-preset` and
`--filament-preset`, and `--list-presets` lists it (`user_presets`; a user printer
has `"user": true`). Its parent is a system preset or another user preset of the
same run, in any order: parents are imported first. The run refuses (-5), naming
the file, the preset, its parent and `--user-presets`, a preset whose parent is
neither; it refuses a file it cannot import (no `version`, no kind key, not JSON)
the same way, and a path that does not exist with -3. A user preset with a
system preset's name is not loaded and the system preset is used, as the import
does (`UserPresetNameClash`). A settings file given with `--machine`, `--process`,
`--filament`, `--config` or `--load-settings` may name a user preset as its parent;
one whose parent is known nowhere is refused (-5) instead of sliced with the
parent's settings at the engine defaults.

**A project loads the way the desktop app loads it.** A project
file holds a full copy of its printer, process and filament settings from the
day it was saved, and the list of the settings the maker changed
(`different_settings_to_system`). The app keeps the changed ones and takes
every other value from the preset it has today (`load_config_model`,
`Plater.cpp` 12155 at v02.09.01.70, `load_external_preset` in `Preset.cpp`);
the presets saved inside the project and the file's own nozzle rack are kept
(`Plater.cpp` 11953-11958, 12160). OrcaSlicer and Snapmaker Orca load a
project the same way, their own projects too (OrcaSlicer `Plater.cpp`
9250-9440, 9626 and `Preset.cpp` 3028-3070 at f92a7c0; Snapmaker Orca
`Plater.cpp` 12103 and `Preset.cpp` 2121-2148 at bac6fd5). All three programs
do the same with the presets the package ships, and say so (event
`config_normalized` / `ProjectRebasedOnSystemPresets`). So a project saved by an older version
slices with today's start G-code, as it does in the app. A project whose
printer or process preset the package does not ship keeps its saved values
(`ProjectPresetRebaseSkipped`).

`--project-settings-as-saved` turns this off: the run slices the values in
the file. That is what Bambu Studio's command line does. OrcaSlicer's own
command line, from 2.5, also takes today's preset values for a project that
lists changed settings (or with `--uptodate`), and only adds missing settings
to a project that lists none (`OrcaSlicer.cpp` 2800-2843 and 3189-3225 at
f92a7c0); `slicer_cli-orcaslicer` keeps the two readings above: the app's by
default, the file's own with this flag.

Bambu Studio also puts each plate's saved prime tower position back inside
the plate when it opens a project, by the size the tower has for that plate's
filaments (`Plater.cpp` 12270-12276, `PartPlate.cpp` 5141-5221,
`WipeTowerPlacement.cpp` 86-97 at v02.09.01.70), and `slicer_cli` does the
same. OrcaSlicer and Snapmaker Orca keep the saved position, and so do
`slicer_cli-orcaslicer` and `slicer_cli-snapmaker`. A plate the project holds
no tower position for takes the first plate's in all three apps (Bambu Studio
fills the list at load, `PartPlate.cpp` 5146-5148; OrcaSlicer and Snapmaker
Orca read a missing entry as the first one, `ConfigOptionVector::get_at`), and
in all three binaries. With `--project-settings-as-saved` such a plate keeps
the official command line's reading: the option's default corner in Bambu
Studio, the first plate's position in OrcaSlicer from 2.5 (its command line
fits every plate's tower before it slices, `OrcaSlicer.cpp` 6495-6526 at
f92a7c0).

The app can also download newer presets than the ones its installer ships,
and slices with those. slicer-cli has the presets of its pinned engine
version, so a setting Bambu changed after that version differs.

Settings priority, highest first: setting flags on the command line, then
`--load-settings` and `--load-filaments`, then the 3MF.

`SNAPMAKER_ORCA_ALLOW_NEWER_FILE` (in the `slicer_cli-snapmaker` binary only):
any value but empty or `0` turns on `--allow-newer-file`, as Snapmaker Orca's
own CLI does (`Snapmaker_Orca.cpp:1274-1279`). It prints
`Forcing CLI newer-file compatibility from SNAPMAKER_ORCA_ALLOW_NEWER_FILE` to
stderr.

A refusal that a flag gets past says so in its own sentence: a file newer than
the engine names `--allow-newer-file`, and a value this engine does not know
names the setting's own flag (`--<setting> <value>`) and `--allow-substitution`,
which lets the engine use its own default instead.

`slicer_cli-snapmaker` reads a nozzle or filament flow type written the way
Bambu Studio and OrcaSlicer spell it (`Standard`, `High Flow` in
`nozzle_volume_type` or `filament_volume_type`) as the same flow type in
Snapmaker Orca's words (`standard`, `high_flow`), in a project and in a
settings file, and says so (event `config_normalized` /
`FlowTypeSpellingConverted`). Snapmaker Orca itself substitutes its default,
`standard`, for those words, so a `High Flow` nozzle would load as a standard
one; this conversion is slicer-cli's own. Any other word is left as the engine reads it: in a project sliced with `--slice` (without `--allow-substitution`) it is refused as above, and in a settings file the engine substitutes its default, as before (event `config_substituted`).

`--allow-mix-temp` in the `slicer_cli-snapmaker` binary: slice a plate whose
filaments mix high- and low-temperature materials. Snapmaker Orca's engine has
no `allow_mix_temp` setting, so this build takes the desktop's rule (a used
filament flagged `filament_is_high_temperature` next to one that is not) as a
refusal, code `-62`, and this flag lifts it. It is read as the other builds
read theirs: bare or `=1` lifts the refusal, `=0` keeps it.

A project moved to a printer with another bed (a machine file in
`--load-settings`) has its plate moved onto the new bed, as the official
command lines do: on a larger bed the plate keeps its place around the bed
centre; on a smaller one, or one with another exclusion area, the objects and
the prime tower are centred (event `arranged` / `MovedToNewBed`). The
OrcaSlicer engine decides this from the two beds alone, as its official command
line does. A plate chosen with `--slice N` that is printed by object, and
whose printer has other extruder clearances, is arranged again (`arranged` /
`ClearanceArrange`); `--slice 0` is never re-arranged. Works in the BambuStudio
build only after a printer change; in the OrcaSlicer build with or without one.

In the BambuStudio build, a project moved to another printer keeps the file's
nozzles only on the same printer model (an H2D project given the H2D 0.6 mm
printer), and there only on an extruder where they hold the new diameter, as
the Bambu Studio app does; another extruder, and every extruder of another
model, takes the new printer's default nozzles (event `config_normalized` /
`ProjectNozzlesFitToPrinter`). On a printer with a nozzle rack, an extruder
keeps its nozzles while any is installed. A plate's own filament map does not
go to a printer with one extruder: every filament is on extruder 1 there.

Which process settings such a change slices with differs between the two
binaries. The BambuStudio build keeps the project's own process and only points
its extruder variants at the new printer, as its official command line does
(the printer's default process comes from the `process_full` folder its package
ships). The OrcaSlicer build takes the process the desktop app takes when the
printer is picked: the preset of the current recipe first (the part of the
project's process name before its `@`), else the printer's
`default_print_profile`, else the best other preset the printer is compatible
with, searched in the new printer's own vendor bundle (the desktop tags each
preset with the bundle it came from and resolves a printer model through that
bundle's `machine_list`; with no bundle naming the preset, the project's is
searched), with the preset's settings resolved over their `inherits` chain, and
the slice is named for the preset taken. A printer the project's process already
says it suits keeps it. (The OrcaSlicer package ships no `process_full` folder,
and its own command line refuses every such change with `cannot find the
settings file .../BBL/process_full/<name>.json`, -3.)

### Every print setting

Every setting of the program's engine is a flag of the same name, with dashes:

```sh
slicer_cli part.stl --printer-preset "Bambu Lab X1 Carbon 0.4 nozzle" \
    --sparse-infill-density 15% --wall-loops 4 --layer-height 0.16 -o part.gcode
```

The values win over the presets' and the file's, for every plate. A value the
setting does not take is refused before slicing (return code -2), naming the
setting. `post_process` is refused: neither official command line runs
post-processing scripts. `--list-settings` marks every setting a binary
refuses as a flag (`refused_as_flag`).

Nozzles and filament grouping. Each binary takes the settings its official
command line reads from the flags, and what its desktop app's own screens
choose:

| Setting | slicer_cli | slicer_cli-orcaslicer | slicer_cli-snapmaker |
|-|-|-|-|
| `--filament-map-mode` | `Auto For Flush`, `Auto For Match`, `Auto For Quality`, `Manual`, `Nozzle Manual` | `Auto For Flush`, `Auto For Match`, `Manual` | refused: the engine keeps no map on a plate |
| `--filament-map` | the extruder of each filament (1 = left, 2 = right); on a printer with one extruder and a nozzle rack, Bambu Studio's grouping (1 = the nozzle the AMS feeds, 2 = the fixed nozzles) | the extruder of each filament, Bambu Lab printers with two extruders | refused |
| `--nozzle-volume-type` | the flow type of each extruder (`Standard`, `High Flow`, ...) | the same | the flow type of each extruder's nozzle (`standard`, `high_flow`) |
| `--filament-volume-map`, `--filament-nozzle-map` | the flow type and the rack nozzle of each filament | refused: the official command line does not read them | no such setting |
| `--extruder-nozzle-count`, `--extruder-nozzle-volume-type`, `--extruder-nozzle-diameter`, `--extruder-nozzle-slot`, `--ams-nozzle-idx` | the nozzle rack: how many nozzles each extruder holds, each one's flow type and diameter, and the nozzle the AMS feeds | refused: the official command line does not read them | no such setting |
| `--filament-volume-type` | no such setting | no such setting | with standard and high-flow nozzles mixed, the nozzle type of each filament |

The mode and the map from the command line win over the plate's and the
project's, as in the official command lines. `--filament-map` with no
`--filament-map-mode` means `Manual`, so the engine keeps that grouping; with
an automatic mode the engine groups the filaments itself, whatever the map
says. `-1` in the map takes the first value given. The run says what it
applied with a `config_normalized` event (`FilamentMapFromCommandLine`, or
`FilamentMapModeFromCommandLine` for a mode alone). `--export-settings` and
an exported 3MF state the mode with the map.

`--filament-map` on a printer with a left and a right extruder (the H2D,
H2D Pro, H2C and X2D in `slicer_cli`; the H2D, H2D Pro and X2D in
`slicer_cli-orcaslicer`): one value per filament of the project, in filament
order (`--filament-map 2,1`). Refused before slicing (return code -2): a
count other than the project's filament count, an extruder the printer does
not have, a one-nozzle printer, and in `slicer_cli-orcaslicer` any printer
that is not a Bambu Lab one with two extruders, where every filament has its
own extruder. On the H2C the right extruder changes between up to six
nozzles; with `Manual` the engine picks among them. A model with no saved
prime tower gets the tower inside the area both nozzles reach. In a manual
mode `slicer_cli` refuses a filament the plate uses that cannot print with
the extruder its map names (the filament's `filament_printable`; return code
-68, as the official command line), whether the map comes from the flag or
from the plate. An object placed where only one nozzle reaches is checked
before slicing, in `slicer_cli` and `slicer_cli-orcaslicer`: a manual map
that names the other extruder for its filament, or in an automatic mode a
filament no single extruder can print, ends the run with return code -66 and
a `plate_error` / `FilamentCannotMapToExtruder` event.

A project and its plates remember whether the maker's printer had a filament
switcher (`has_filament_switcher`) and the smart filament assignment that
needs it (`enable_filament_dynamic_map`). As in the official command line,
`slicer_cli` slices with both off unless a flag states them
(`--enable-filament-dynamic-map=1`, `--has-filament-switcher=1`).

`--filament-map` on a printer with one extruder and a nozzle rack (the H3C,
`slicer_cli`): 1 puts a filament on the nozzle the AMS feeds, 2 on the fixed
nozzles, where the engine picks the nozzle that fits. The settings must
state an AMS: a project saved with one does, and `--ams-nozzle-idx N` names
the rack nozzle it feeds (0 is the first; -1 is no AMS). Nothing is assumed:
with no flag the run slices with what the file says, as Bambu Studio does
with no printer connected (the official command line instead puts an AMS on
every such plate, `BambuStudio.cpp` 7448-7455). State the AMS the person has.
Without an AMS every nozzle is a fixed one, and a value of 1 is refused.

`--filament-map-mode "Nozzle Manual"` (`slicer_cli`, printers with a nozzle
rack) names the rack nozzle of each filament. As in the official command
line it needs all of `--filament-map`, `--filament-volume-map`,
`--filament-nozzle-map`, `--extruder-nozzle-count` and
`--extruder-nozzle-volume-type`, and is refused on a printer with no rack:

```sh
slicer_cli two-colours.3mf --printer-preset "Bambu Lab H2C 0.4 nozzle" --slice 1 --outputdir out \
    --filament-map-mode "Nozzle Manual" --filament-map 2,2 --filament-volume-map 0,0 \
    --filament-nozzle-map 1,3 --extruder-nozzle-count 1,3 \
    --extruder-nozzle-volume-type "Standard,Standard,Standard,Standard"
```

`--extruder-nozzle-count` with `--extruder-nozzle-volume-type` describes the
rack in any mode: the count per extruder, then one flow type per nozzle, in
order. `--extruder-nozzle-diameter` gives each nozzle's diameter (the
printer's own when left out) and `--ams-nozzle-idx` the nozzle the AMS feeds
(none when left out). `"Auto For Quality"` is Bambu Studio's Quality Mode:
it is taken on a printer whose extruders differ in type (the X2D) and
refused on any other. `--estimate-mode` slices with `Auto For Flush` and a
full rack of Standard nozzles; another mode with it is refused.

`slicer_cli-snapmaker`: `--nozzle-volume-type` sets each nozzle to
`standard` or `high_flow`, as the desktop's nozzle selector does. When the
nozzles are all one type every filament follows it. When they mix, the
desktop asks which nozzle type each filament uses: `--filament-volume-type`
is that answer, one value per filament; without it the file's values stand
and a `MixedNozzleFlowTypes` warning says so. As in the desktop's dialog, a
filament the plate uses that cannot print with a high-flow nozzle is refused
(return code -2) and one that is not recommended gets a
`HighFlowNotRecommended` warning; the lists are the engine's own
(`filament_allow_list.json`).

`result.json` reports what the slice used: `sliced_plates[].filament_maps`
(the extruder of each filament, the plate's `Metadata/slice_info.config`
`filament_maps`), `filament_nozzle_map` on a printer with a nozzle rack (the
rack nozzle of each filament, 0-based, as the G-code states it) and
`filament_map_mode`. Read the slice's choice there, not from the project's
`filament_map`: in an automatic mode `project_settings.config` keeps the map
it was saved with while the slice used another.

Mixed nozzle diameters (`slicer_cli`, Bambu Studio 2.9.2): `filament_diameter_map`
names the nozzle diameter each filament prints with, one entry per filament
(`--filament-diameter-map "0.4;0.2"`). Without the flag every loaded
filament takes the printer's diameter, as the official command line fills
it. The project's `multi_nozzle_diameter_mode` turns the checks on (or
`--multi-nozzle-diameter-mode=1`, which wins over the project's); on a
printer that offers no multi-diameter mode the mode is turned off and the
project slices in single-diameter mode, as the desktop app opens it there
(`config_normalized` / `MultiNozzleDiameterModeOff`). With the mode on, the
map needs one entry per filament of the run
(the project's or the named presets', plus any slot `--load-filaments`
adds); each file `--load-filaments` loads is also checked, in the slot it
fills, against the diameters its preset supports (`compatible_printers`),
while the project's own filaments are checked for the entry count only.
The entry count is checked when the run merges settings (`--load-settings`,
`--load-filaments`, `--filament-colour`, `--uptodate`); a project or a
named-preset run sliced with only a map skips it. A map of one diameter,
and a plate that prints with one diameter, are taken (Bambu Studio 2.9.1
refused both with -108; 2.9.2 dropped the refusal). With the mode off, the project's map is set to
the printer's diameter and nothing is checked (a map given on the command
line still applies, as every setting flag does). `--downward-check` fails a printer that mounts fewer nozzles than
the diameters the project uses (`warning` / `PrinterNozzleCountTooSmall`).

These older shortcuts set one setting each and keep working:

| Flag | Value | Sets | Works in |
|-|-|-|-|
| `--infill` | percent | `sparse_infill_density` | all binaries |
| `--perimeters` | N | `wall_loops` | all binaries |
| `--nozzle` | mm | `nozzle_diameter` | all binaries |
| `--temp` | °C | `nozzle_temperature` | all binaries |
| `--bed-temp` | °C | `bed_temperature` | all binaries |

### Pellet printers (experimental)

`slicer_cli-orcaslicer` has settings for printers that melt pellets. **This support is experimental: no
part has been printed with it yet.** Look through the G-code, and watch the first print from the start.

The settings act only when the printer profile sets `pellet_modded_printer`, as the Piocreat G5 Ultra
profiles in the package do. On any other printer they change nothing. Each is off by default:

| Flags | What they do |
|-|-|
| `--pellet-flow-coefficient` | How much is extruded; the desktop's own conversion to a filament diameter |
| `--pellet-ers-*` | Flow ramps before and after travels |
| `--volume-based-cooling`, `--cooling-time-per-cross-section` | Layer time from the thickest line |
| `--multi-zone*` | Temperatures of the heating zones |
| `--use-extruder-rotation-volume`, `--use-active-pellet-feeding` and their values | Commands for the screw and the feeder |
| `--single-path-mode`, `--single-path-wall-ribs` | Infill as one path, walls joined by ribs |
| `--pellet-adaptive-layer-height` and `--adaptive-layer-*` | Thinner layers where the part leans |

The flow ramps before and after a travel are made on every kind of line except ironing, as in GingerSlicer:
a screw keeps its pressure. So a bridge starts and ends slower than its set speed, and infill ramps too when
`--extrusion-rate-smoothing-external-perimeter-only` is on. That flag limits only the smoothing between lines.

### Slicing and plates

| Flag | Value | What it does | Works in |
|-|-|-|-|
| `--slice` | 0 or N | Slice every plate (0) or plate N; writes `plate_N.gcode` and `result.json` | all binaries |
| `--outputdir` | folder | Where `--slice` writes (default: the current folder) | all binaries |
| `--skip-objects` | "3,5,10" | Leave out the objects with these ids: the id `--engine-info` lists for each placed object (the plate instance's `identify_id` in the 3MF; the loader gives the object that id). An id the file has on no plate is ignored, as the official command line ignores it, and a `warning` / `SkipObjectsUnknownIds` event names the file's ids; an id on another plate than the one sliced is left alone. A plain model file gives its objects no ids | all binaries |
| `--mtcpp` | count | Refuse a plate with more triangles (-59) | all binaries |
| `--mstpp` | time | Refuse a plate that takes longer to slice (-58). Bambu Studio counts seconds, OrcaSlicer milliseconds | all binaries |
| `--no-check` | | Skip some validity checks: a layer height over the printer's limit becomes a warning, and the G-code conflict check, the support-needed warning and the stop on empty-layer or overlap warnings are skipped. The bed refusals stay, as in the official CLI: an object over the bed's edge (-52) and a plate with nothing fully inside (-50) | all binaries |
| `--strict` | | End the run when the slice gives a warning the engine otherwise only notes, for example an object that needs support while support is off: return code -100 with `--slice`, exit 1 on the default call. The plate's G-code is already written at that point and stays, as with the official command line. `result.json` lists these warnings (`warnings`). Not together with `--no-check` (-2) | slicer_cli-orcaslicer only (OrcaSlicer engine) |
| `--allow-mix-temp` | `=0` or `=1` | Allow filaments with very different temperatures on one plate. `slicer_cli` accepts it and does nothing with it: Bambu Studio 2.9.1 dropped the plate-level temperature-mix check, so there is nothing to lift; the `slicer_cli` run says so once with a `warning` / `AllowMixTempIgnored` event. `slicer_cli-snapmaker` applies it to its own pre-slice temperature check | all binaries |
| `--normative-check` | `=0` or `=1` | Refuse a project with post-processing scripts (-19). On by default with `--slice` | all binaries |
| `--enable-timelapse` | | Arrange as for a smooth timelapse (keeps room for the prime tower) | all binaries |
| `--load-slicedata` | folder | Slice each plate from the slicing data saved in `<folder>/<plate>`; a plate without usable data is sliced normally | all binaries |
| `--export-slicedata` | folder | Save each plate's slicing data in `<folder>/<plate>` | all binaries |
| `--downward-check` | | List the other printers the plates also fit on, in `result.json` | slicer_cli and slicer_cli-orcaslicer |
| `--downward-settings` | "m1.json;m2.json" | The printers (system machine files) for `--downward-check` | slicer_cli and slicer_cli-orcaslicer |
| `--progress` | | Progress events (on with `--slice`) | all binaries |
| `--load-assemble-list` | file.json | Build the plates from a JSON list of STL and OBJ parts, then slice every plate (needs `--slice`) | all binaries |
| `--pipe` | name | Linux only: write the official progress lines into the named pipe (a FIFO the caller made and reads) | all binaries |

`--load-slicedata` is refused with `--repetitions`; slicer_cli-orcaslicer also
refuses it together with `--export-slicedata`, as OrcaSlicer's command line
does. OrcaSlicer's loader cannot read the data its own exporter writes (see
[Known upstream behaviour](#known-upstream-behaviour)), so slicer_cli-orcaslicer
slices every plate normally and reports `SliceDataNotLoaded`. The official
command lines honour `--export-slicedata` and `--load-slicedata` only when
they come before `--slice` on the command line; slicer-cli takes them in any
order. `--downward-check` needs a project 3MF. Without `--downward-settings` it
uses the printer's list in `resources/profiles/BBL/cli_config.json`, whose
machine files (the `machine_full` folder) the open-source apps do not ship;
each missing file is reported and left out.

### Transforms

Transforms run in the order given, before the objects are placed.

| Flag | Value | What it does | Works in |
|-|-|-|-|
| `--scale` | factor | Scale every object | all binaries |
| `--rotate` | degrees | Rotate every object around Z | all binaries |
| `--rotate-x` | degrees | Rotate every object around X | all binaries |
| `--rotate-y` | degrees | Rotate every object around Y | all binaries |
| `--orient` | 0 or 1 | Turn each object to its best printing face (event `OrientationsWeighed`: what the engine weighed, see below) | all binaries |
| `--assemble` | | Merge the model files into one object | all binaries |
| `--convert-unit` | | Convert a model saved in meters or inches to mm | all binaries |
| `--ensure-on-bed` | | Lift an object that is partly below the bed | all binaries |
| `--ground-largest-face` | | Lay each object on the largest face of its convex hull. `--orient 1` runs after all transforms and replaces this | slicer_cli-orcaslicer only (OrcaSlicer engine) |
| `--ground-face-normal` | "NX,NY,NZ" | Lay each object on the hull face whose outward normal is closest to this direction (`1,0,0` stands it on its +X side) | slicer_cli-orcaslicer only (OrcaSlicer engine) |
| `--ground-face-point` | "X,Y,Z" | Lay each object on the hull face that holds this point (object coordinates); the run ends (-2) when no object has such a face | slicer_cli-orcaslicer only (OrcaSlicer engine) |
| `--repair` | | Repair each model's mesh as the app's Fix Model does: close holes, turn faces outward, remove self-intersections (events `MeshRepaired`, `MeshRepairFailed`) | slicer_cli-orcaslicer only (OrcaSlicer engine) |
| `--repetitions` | count | Print the plate's objects this many times in all (count - 1 copies), as many as fit; needs `--slice N` | all binaries |
| `--arrange` | 0, 1 or other | 0: keep the positions (a model file keeps its own coordinates); 1: arrange the plate (needs `--slice`); other or not given: with `--slice`, model files with more than one object are arranged | all binaries |
| `--allow-rotations` | | Let the arrange turn objects (off by default) | all binaries |
| `--align-to-y-axis` | | Let the arrange turn each object so its long side runs along Y. Not given: on for bed-slinger (i3) printers, off for the others, as in the app | slicer_cli-orcaslicer only (OrcaSlicer engine) |
| `--allow-multicolor-oneplate` | | Let the arrange put several colours on one plate (on by default) | all binaries |
| `--avoid-extrusion-cali-region` | | Keep the arrange off the extrusion calibration area | all binaries |
| `--simplify` | `extra-high`, `high`, `medium`, `low` or `extra-low` | Reduce every part's triangles like the desktop Simplify tool, at that detail level (`medium` is the tool's default) | all binaries |
| `--simplify-ratio` | percent | Simplify: remove this share of each part's triangles, the tool's decimate ratio; above 0 and below 100 | all binaries |
| `--simplify-triangles` | count | Simplify: reduce each part to about this many triangles; a part already at or under it is left as it is | all binaries |
| `--simplify-objects` | "3,5" | Simplify only these objects, by the ids `--engine-info` lists (what `--skip-objects` takes); an id the file has on no plate is refused naming the file's ids (-2); default: every object. A plain model file has no ids | all binaries |
| `--replace-filament` | "5:2" | Print everything of filament 5 with filament 2, on every plate: objects, parts, painted colour, height ranges, their wall and infill filaments and the process's, and filament changes by height, as Bambu Studio's replace-filament does. The filament list stays as it is, so no other filament changes its number; support filaments stay. Several: "5:2,6:3" or repeat the flag. A number nothing prints with changes nothing (`warning` event `ReplaceFilamentNotUsed`); a replacement says so (`FilamentReplaced`). A project's filament that does not exist after the colon is refused (-2, `ReplaceFilamentNotDefined`). It is not a toolhead map: what it moves prints with the other filament's settings. It is how a plate with more filaments than the printer has toolheads is made to fit. A filament after the colon that the run does not have is refused the same way for a model file. | all binaries |
| `--simplify-keep-paint` | | Simplify: carry painted colours, supports, seams and fuzzy skin onto the reduced mesh, as the desktop's "preserve painting" / "keep painting" setting does. Off, the paint is cleared, as the desktop clears it | `slicer_cli`, `slicer_cli-orcaslicer` |

`--simplify`, `--simplify-ratio` and `--simplify-triangles` are the desktop
Simplify dialog's two controls, headless: the detail level bounds the error
each collapse may add (extra-high 0.001, high 0.01, medium 0.1, low 0.5,
extra-low 1.0), the ratio and the count bound how many triangles stay. Give
one of the three; the other simplify flags need one of them. The reduction
is the engine's own quadric edge collapse, run on each model part (modifiers
and negative parts are not touched) after the transforms above and before
the objects are placed, so the placement, the bed check, `--mtcpp`, the
exports and the slice all see the reduced meshes. Each part reports a
`mesh_simplified` event with its triangle count before and after; a part the
collapse leaves at its count is left untouched, paint included, and says so.
`--simplify-keep-paint` is refused by `slicer_cli-snapmaker`: its engine has
no way to carry paint onto a changed mesh, and its desktop clears the paint.
The refusal names the binaries that keep it: `slicer_cli-orcaslicer` for a
file an Orca printer can take, `slicer_cli` for a Bambu Studio project.

A single-part object that still has a million triangles or more after this
step gets the desktop's suggestion as a `warning` / `LargeMesh` event; the
run goes on.

`--orient 1` is the desktop's Auto Orient: the engine scores a set of
orientations of each object and turns the object to the one it scores lowest.
What it weighed is one `orientation` event per object:

```
[[SLICER_EVENT]] {"best":{"area_laf":73.6,"area_projected":0.0,"bottom":585.0,"bottom_hull":1245.0,"contour":96.7,"orientation":[0.0,-1.0,0.0],"overhang":80.7,"unprintability":0.1},"candidates":[{"area_laf":0.0,"area_projected":0.0,"bottom":3262.5,"bottom_hull":2800.0,"contour":228.5,"orientation":[0.0,0.0,1.0],"overhang":625.0,"unprintability":0.1}, ...],"event":"orientation","message":"--orient: the engine weighed 34 orientations of 'bracket.stl'","object":"bracket.stl","tag":"OrientationsWeighed"}
```

`candidates` is every orientation the engine weighed, in the engine's order,
and `best` is its pick. `orientation` is the direction of the object, as it
stood before the turn, that points up (+Z) in that orientation. The other
seven are the numbers the engine scores an orientation by:

| Field | What the engine measures |
|-|-|
| `overhang` | Area of the faces that need support: within 30 degrees of straight down, or within the process's `support_threshold_angle` on `slicer_cli` when the run has a process |
| `bottom` | Faces within the first layer's height (0.2 mm) of the lowest point: half their area, plus the whole area of those within half that height |
| `bottom_hull` | Area of the convex hull's faces within the first layer's height of the lowest point |
| `contour` | Four times the square root of `bottom` |
| `area_laf` | Area of the faces a little off level (about 3 to 14 degrees), above the first layer |
| `area_projected` | 0: no engine at these pins computes it |
| `unprintability` | The score from the six above; the engine picks the lowest |

The numbers are the ones the engine writes in its own log lines for the
orientations, read from those lines: directions to four decimals (six for
`best`), the rest to one. An object that already stands as well as the lowest
score stays as it stands: `best` then has `[0,0,1]` beside the numbers of the
lowest candidate. The engine writes the lines at log level info, so a run with
`--debug` below 3 has no `orientation` event; the object is turned the same.

### Exports and reports

| Flag | Value | What it does | Works in |
|-|-|-|-|
| `--export-3mf` | file | With `--slice`: the sliced project, written into `--outputdir`; a name that would overwrite one of the run's own input files (`../project.3mf` onto the input project itself, or a file a model's loader reads beside it, such as the `.mtl` an OBJ's `mtllib` names), or a file the run writes (`result.json`, `plate_N.gcode`, the `--export-settings` file, an `--export-stl`/`--export-stls` object STL, anything under `--export-slicedata`), is refused (-2), as is a name that differs from one of the run's own outputs only by letter case. An input is overwritten only when the name is that file, so `../PART.STL` beside an input `part.stl` writes where the file system tells the two apart (Linux). The same check runs, with or without `--export-3mf`, between any two files a run writes (`result.json`, the plates' G-code, `-o`, `--export-settings`, `--export-stl`/`--export-stls`, `--export-slicedata`) and between each of them and the run's inputs, before anything is sliced | all binaries |
| `--min-save` | `=0` or `=1` | Write the 3MF without the model geometry | all binaries |
| `--metadata-name` | "n1;n2" | Metadata names for the 3MF (pair with `--metadata-value`) | all binaries |
| `--metadata-value` | "v1;v2" | Metadata values for the 3MF | all binaries |
| `--makerlab-name` | name | MakerLab name in the 3MF | all binaries |
| `--makerlab-version` | version | MakerLab version in the 3MF | all binaries |
| `--export-statistics` | | With `--slice`: each plate's statistics as `plate_N.statistics.json` next to its G-code (in `--outputdir`, or the current folder without it), and inside the 3MF of `--export-3mf`. The name is checked like every other output of the run (time, filament and feature totals, also per layer and per object) | slicer_cli-orcaslicer only (OrcaSlicer engine) |
| `--skip-useless-pick` | `=0` or `=1` | Leave pick pictures out of the 3MF | slicer_cli only (Bambu Studio engine) |
| `--export-settings` | file | Write the project's settings as JSON (not a plate's own) and stop; with `--slice` the slice goes on | all binaries |
| `--export-stl` | | Write the objects as one STL and stop | all binaries |
| `--export-stls` | folder | Write each object as its own STL and stop | all binaries |
| `--info` | | Print each object's size, volume and facets, and stop | all binaries |
| `--engine-info` | file | What a file is (printer, plates, the app that made it), which of the package's programs fit it and which to use (`recommended`), as JSON. For a project 3MF, its placed objects (`objects`: the id `--skip-objects` and `--simplify-objects` take, the file's object id, instance, plate and name). For every file, what the official `--info` prints about each object (`models`: `size_x/y/z` and the box's corners in the file's own units, `number_of_facets`, `manifold`, `open_edges`, `repaired` counts, `number_of_parts` (separate bodies), `volume`, and `looks_like`: `meters` or `inches` when the object is very small for millimeters) | all binaries |
| `--gcode-timing` | `ORIGINAL OPTIMIZED` | Import two existing G-code files with this binary's native processor and print their normal-mode estimates as one JSON document. It never slices or rewrites either input, and it cannot be combined with any slicing, output, or probe flag. Orca and Snapmaker also require the printer vendor context described below | all binaries |
| `--list-presets` | | This engine's system presets, and the `--user-presets` ones, as JSON | all binaries |
| `--presets-catalog` | | This engine's whole preset catalog as one JSON document, with the presets loaded once: every printer, process and filament preset with its metadata, and for each printer what `--list-presets --printer NAME` reports for it (see [Preset catalog](#preset-catalog)). Refused with `--printer`, `--list-presets`, `--user-presets` or `--slice` | all binaries |
| `--list-settings` | | This engine's settings table as JSON: every key with its type and edit mode (`simple`/`advanced`/`develop`, plus `expert` on the OrcaSlicer build), and where the engine has them, its label, tooltip, category, default, bounds (`min`/`max`), unit, the preset that holds it (`scope`: `process`, `filament` or `printer`; left out for a setting in none of them) and, for enums, the values it takes. A field the engine has no value for is left out | all binaries |
| `--list-flags` | | This program's flags as JSON: every flag with what it does, what value it takes, whether this binary takes it and which binaries of the package do; the official flags with their keys, types and defaults. Print settings are not in it (`--list-settings`) | all binaries |
| `--printer` | name | With `--list-presets`: only this printer's presets, with its defaults and plate type | all binaries |

For Orca and Snapmaker, pass the original printer preset's BBL-vendor Boolean explicitly:

```sh
slicer_cli-orcaslicer --gcode-timing original.gcode optimized.gcode --printer-vendor-bbl false
slicer_cli-snapmaker --gcode-timing original.gcode optimized.gcode --printer-vendor-bbl false
```

Use `true` only when the original selected printer preset belongs to the `BBL`
vendor; otherwise use `false`. This is the same context the Snapmaker and Orca
desktops pass to their native G-code importers. It selects printer semantics
and the comment dialect, including pause and color-change timing boundaries; it is not inferred from the engine
name. Omitting it returns `PRINTER_CONTEXT_REQUIRED` with a nonzero exit code.
Bambu uses the two-path form without this option. Orca can further refine this
initial context from its embedded `printer_model`, as its desktop importer does,
and it does so for each file on its own: a pair whose optimized file lost its
embedded configuration is timed in two different printer contexts, and a
non-BBL context counts 260 s for each `G29` where a BBL context counts none.

The document names the engine the way `result.json` and `--engine-info` do
(`bambustudio`, `orcaslicer`, `snapmaker`) and carries the pinned engine
commit as `engine_revision`. A refusal is the same one-line JSON document with
an `error_code` instead of the two times. `CONFLICTING_ARGUMENTS` (any other
flag, or the pair not given first) and `PRINTER_CONTEXT_REQUIRED` exit 64.
`INPUT_UNREADABLE` (a missing, empty or non-regular input), `UNAVAILABLE`
(the environment) and `TIMING_UNAVAILABLE` (the importer gave no estimate)
exit 1. These codes are this mode's own; the slicing return codes below do
not apply to it.

### Preset catalog

`--presets-catalog` prints one JSON document (compact, one line) that holds
what `--list-presets` and one `--list-presets --printer NAME` call per printer
report, from a single load of the presets:

```sh
slicer_cli-orcaslicer --presets-catalog > catalog-orca.json
```

- `catalog_version` (1 for this format; raised only when a field changes
  meaning or is removed), `engine`, `engine_version`.
- `processes` and `filaments`: every process and filament preset, once:
  `name`, `vendor` (its vendor folder), `file` (relative to this engine's
  profiles tree, forward slashes), `inherits` (the parent its own file
  names), `setting_id`, `description`; filaments also `filament_id`.
- `printers`: every printer `--list-presets` lists, in its order, with the
  same fields plus `printer_model`, `printer_variant`, `nozzle_diameter`
  (per extruder, mm) and what `--list-presets --printer` reports for it:
  `default_process`, `default_filaments`, `defaults_replaced`,
  `default_bed_type`, and `processes` and `filaments` as places (from 0) in
  the arrays above, in the order `--list-presets --printer` lists them.

Each printer is listed from the state a fresh `--list-presets --printer` run
starts in, and the arrays keep the engine's preset order, so the same program
and profiles give the same bytes. The catalog lists the system presets only;
`--user-presets` goes with `--list-presets`. A failure is
`{"catalog_version", "engine", "error"}` with exit code -1.

Every release carries `presets-catalog.json.zst` (with its `.sha256`, and its
hash in `engine-manifest.json` as `presetsCatalog`): the three programs'
catalogs from the Linux x86_64 package, zstd-compressed, made by
[`scripts/presets-catalog.py`](../scripts/presets-catalog.py). It names, for
each program, the folder of the package its preset files are in
(`profiles_dir`, relative to the package's `slicer-cli/` folder, the same on
every platform), so a preset's own JSON is read from the package rather than
repeated in the catalog.

### Output schemas

The JSON documents a caller reads have JSON Schemas (draft 2020-12) in
[`schemas/`](../schemas). Every release package carries the same files in its
own `schemas/` folder, so a caller checks against the build it runs:

| Document | Schema |
|-|-|
| `--engine-info` | `engine-info.schema.json` |
| `--gcode-timing ORIGINAL OPTIMIZED` | `gcode-timing.schema.json` |
| `result.json` in `--outputdir` | `result.schema.json` |
| `--list-presets` | `list-presets.schema.json` |
| `--presets-catalog`, and the release asset `presets-catalog.json.zst` | `presets-catalog.schema.json` |
| `--list-settings` | `list-settings.schema.json` |
| `--list-flags` | `list-flags.schema.json` |
| An event line's JSON (`[[SLICER_EVENT]] {...}`) | `event.schema.json` |

The `run-config.*.schema.json` files there are no output: they are what
`slicer_cli-rust --config` reads ("Run files" below).

A change to one of these documents changes its schema in the same commit. The
tests check every document they make against its schema, so the two cannot
drift apart. A field the schema does not list is a test failure, so a new field
is always a schema change that callers can see. The one exception is the event
lines: `event.schema.json` states the progress event in full and lists every
event kind, but the other events may carry fields it does not list, so a caller
reads only the fields it knows.

`--list-flags` is the same contract for the flags: a caller that drives the
binary (a worker, an agent) reads which flags this build takes, what each one
does and takes, and which binaries of the package take it, from the binary it
runs. A flag a release adds is a new entry, so a caller can check its own
flag list against the release it pins instead of reading this document.

```sh
# The flags this build refuses, and why.
slicer_cli-orcaslicer --list-flags | python3 -c '
import json, sys
for f in json.load(sys.stdin)["flags"]:
    if not f["supported"]:
        print(f["flag"], "|", f["refusal"])'
```

`--list-settings` is how an agent driving this binary finds a setting without
reading the engine's source: the keys, their meaning and their valid values are
all in the engine's own settings table, so it is printed rather than guessed.

```sh
# The setting behind "infill", and what it takes: key, label, type, min/max.
slicer_cli --list-settings | python3 -c '
import json, sys
for s in json.load(sys.stdin)["settings"]:
    if "infill" in s["key"]:
        print(s["key"], s["type"], s.get("min"), s.get("max"), s.get("default"), "|", s.get("label"))'
# sparse_infill_density percent 0 100 20% | Sparse infill density

# The values an enum takes, with their labels.
slicer_cli --list-settings | python3 -c '
import json, sys
for s in json.load(sys.stdin)["settings"]:
    if s["key"] == "sparse_infill_pattern":
        print([v["value"] for v in s["enum"]])'
```

#### Plate pictures

A sliced project carries the pictures the official command line draws for
it, drawn with that engine's own renderer (its `GLCanvas3D` thumbnail code,
copied without the app into `src/plate_pictures/<engine>/`): for each sliced
plate `Metadata/plate_N.png` (with `plate_N_small.png`),
`plate_no_light_N.png`, `top_N.png` and `pick_N.png`, 512 x 512, from each
engine's own view (Bambu Studio's `Iso_3`, OrcaSlicer's and Snapmaker Orca's
`Iso`; top and pick from above). `--skip-useless-pick` leaves the top and pick
pictures out of a plate with one object or more than 64, as Bambu Studio's
does. A plate draws only what it lacks: a project keeps the pictures it came
with where they still show the plate (`export_note` event
`PlatePicturesKept`), and loses them after an arrange, a transform, a
filament colour change or a move to another printer, and on every plate a
`--slice N` export does not hold; a sliced plate then gets new ones
(`PlatePicturesDrawn`, with the plates, the OpenGL renderer and the seconds it
took). On the Bambu Studio build a printer that is not a Bambu Lab one also
gets the G-code thumbnails its `thumbnail_size` asks for, as Bambu Studio's
command line writes them; Bambu Lab printers, OrcaSlicer and Snapmaker Orca
write none, as theirs do.

The pictures need OpenGL 3.0 or newer (framebuffer objects). On macOS and
Windows that is the system's (a hidden window, as the official command lines
make it). On macOS `slicer_cli-snapmaker` draws in the legacy OpenGL 2.1
context Snapmaker Orca's own app draws in: its shaders do not compile in the
macOS core profile its command line asks for. On Linux
the program opens `libEGL.so.1` when it draws and asks Mesa's surfaceless
platform for a context, so it needs no display and no GPU (llvmpipe draws on
the CPU). Install libEGL with Mesa's EGL and DRI drivers (Debian and Ubuntu:
`libegl1 libegl-mesa0 libgl1-mesa-dri`; Fedora: `mesa-libEGL
mesa-dri-drivers`). The program starts and slices without them. When OpenGL
cannot start, nothing is drawn, the export says why (`PlatePicturesNotDrawn`
with `reason`; `GcodeThumbnailNotDrawn` for the G-code), and the plates
without a picture are listed. `--no-plate-pictures` turns the drawing off.

Both picture events, `NoPlatePictures` and `result.json` list the plates of
the written 3MF left without their main picture (`thumbnail_file`, the one the
apps show) in `plates_without_pictures`: a plate the run did not slice, and
every plate when OpenGL did not start or drawing was off. `result.json` lists
the plates it drew in `plates_with_drawn_pictures`. A caller can still put its
own picture where all three engines read it: a PNG at `Metadata/plate_N.png`
in the 3MF, named in that plate's entry of `Metadata/model_settings.config` by
`<metadata key="thumbnail_file" value="Metadata/plate_N.png"/>`.

### Flags that are refused

| Flag | Works in | Why |
|-|-|-|
| `--export-png`, `--camera-view` | slicer_cli only (Bambu Studio engine) | slicer-cli draws the plate pictures into the sliced project only (`--export-3mf`) |
| `--inspect-mesh`, `--inspect-paint` | slicer_cli-orcaslicer only (OrcaSlicer engine) | OrcaSlicer 2.5 makes these reports with app code that slicer-cli does not build |
| `--export-settings -` | slicer_cli-orcaslicer only (OrcaSlicer engine) | OrcaSlicer 2.5 writes the settings to stdout for `-`; this binary's stdout carries its event lines, so give a file name |
| `--pipe` on macOS and Windows | all binaries | the official pipe exists on Linux only; progress goes to stdout as events on every system (`--progress`) |

Names that both official command lines only mention in comments (such as
`--cut`, `--export-obj`, `--center`) are refused as not being flags of either.
A flag only one engine's command line has (the OrcaSlicer 2.5 flags above, or
`--estimate-mode`, `--switch-process`, `--old-to-new-filament-map` and
`--import-positions` of Bambu Studio) is refused by the other binaries with the
name of the binary that runs it.

### Other flags

| Flag | Value | What it does | Works in |
|-|-|-|-|
| `-h`, `--help` | | The flags of this program | all binaries |
| `-v`, `--verbose` | | The engine's log on stdout | all binaries |
| `--debug` | 0-5 | The engine's log level | all binaries |
| `--single-instance` | | Accepted and ignored | all binaries |
| `--calib-mode` | mode | A calibration print: `temp_tower`, `retraction_tower`, `pressure_advance_line`, `pressure_advance_tower` | all binaries |
| `--calib-mode` | `pressure_advance_pattern` | The pressure advance pattern calibration print (slicer_cli-orcaslicer refuses it: the OrcaSlicer engine's pattern calibration differs) | slicer_cli only (Bambu Studio engine) |
| `--calib-start`, `--calib-end`, `--calib-step` | number | The calibration range | all binaries |
| `--calib-extruder-id` | N | The extruder to calibrate (default 0) | all binaries |
| `--calib-no-numbers` | | No number labels (`pressure_advance_line`) | all binaries |
| `--input` | file | The input file (layout modes, or the model file) | all binaries |
| `--layout` | file | Arrange objects from an older JSON form, no slicing; refused with `--slice` | all binaries |
| `--layout-plan` | | Arrange objects from a versioned JSON request (stdin or `--input`), no slicing; refused with `--slice` | all binaries |
| `--no-normalize-legacy-gcode` | | Keep unbound legacy placeholders in custom G-code as they are | all binaries |

Both `--layout` and `--layout-plan` check each model against the engine's
supported file extensions. Use `slicer_cli` for glTF, GLB and FBX.

### `--layout-plan` request, schemaVersion 3

The request and answer types are in `src/layout_plan.hpp`. `layout capabilities --json`
reports the schema versions a binary takes. Version 3 adds, all binaries:

- `"beds": "all"`: every bed the arrange fills is a placement. A model's `bed_idx`
  is 0, 1, 2… (bed k becomes plate k+1), and its `x_mm`/`y_mm` are on that bed.
  Only a model that fits on no bed, or that is past 36 beds, has `bed_idx` -1;
  that answer exits 4 with `UNFITTABLE`, as before. The default, `"first"`, is
  the single-bed answer of versions 1 and 2. Every version 3 answer gives
  `beds_used`, the number of beds its placements use.
- `"primeTower": {"x_mm", "y_mm", "width_mm", "depth_mm", "brim_mm"}`: the tower
  rectangle in bed millimetres, where it prints, with `brim_mm` optional. It is
  a fixed item on every bed, as Bambu Studio's and OrcaSlicer's Arrange keep a
  tower on every plate. A tower that, with its brim, is not inside the
  printer's `printable_area` is refused.
- Kept clear on every bed: the machine profile's `bed_exclude_area` boxes, the
  wrapping-detection area when `enable_wrapping_detection` is on, and, on a
  printer that scans its first layer (`scan_first_layer`), the front
  calibration strip from (18, 0) to (240, 15) mm (OrcaSlicer: Bambu Lab
  printers only), as the desktop's Arrange keeps them. A locked model that
  stands on the tower or one of these areas is `UNFITTABLE`.

Give the printer's own rectangular `printable_area`. A bed with a notch cut out
for the tower makes the arrange use its irregular-bed path, which places objects
worse; the tower belongs in `primeTower`. A version 1 or 2 request that holds
`beds` or `primeTower` is refused, and its answers are unchanged.

## Outputs

### G-code

On `slicer_cli`, the header line `total filament volume [cm^3]` is in cm³.
Bambu Studio writes mm³ under that label (1000 times the volume); OrcaSlicer
and Snapmaker Orca state cm³ in their own line (`filament used [cm3]`).

The default call writes the file named by `-o`. `--slice` writes
`plate_N.gcode` for each plate into `--outputdir`. With `--export-3mf` the
sliced project goes there too, holding the G-code of each sliced plate and a
`plate_N.json` with each object's position. It holds the model as it was
sliced: transforms, the arrange, `--repetitions` copies and skipped objects
(written as not printable). With `--slice N` it holds only plate N's objects,
as the official command line loads only that plate. After a printer change,
only plate N's prime tower position moves to the new bed; the other plates'
entries stay as given.

`--export-settings`, the exported project's settings and `result.json` all
state the project's settings, including the towers an arrange placed. Each
G-code header states its plate's own settings. On the Bambu build these can
also turn the prime tower off when every filament is the same, and fill the
per-filament lists to the filament count. So those keys may differ between the
header and the project.

### result.json

`--slice` always writes `result.json` into `--outputdir`, also when the run
fails. Its fields follow the official command lines' result file:

A run of `slicer_cli cube.stl --slice 1 --printer-preset "Bambu Lab A1 mini 0.4 nozzle" --outputdir out`
(the feature times are shortened here):

```json
{
    "engine": "bambustudio",
    "error_string": "Success.",
    "export_time": 0,
    "filament_presets": ["Bambu PLA Basic @BBL A1M"],
    "layer_height": 0.20000000298023224,
    "plate_index": 1,
    "prepare_time": 1,
    "printer_preset": "Bambu Lab A1 mini 0.4 nozzle",
    "process_preset": "0.20mm Standard @BBL A1M",
    "return_code": 0,
    "sliced_plates": [
        {
            "feature_type_times": {
                "Outer wall": 133.3519744873047,
                "Sparse infill": 253.5850372314453,
                "Travel": 185.76556396484375
            },
            "filament_change_times": 0,
            "filaments": [
                {
                    "filament_id": "GFA00",
                    "id": 1,
                    "main_used_g": 3.7003644055772265,
                    "total_used_g": 3.7003644055772265
                }
            ],
            "gcode_file": "out/plate_1.gcode",
            "id": 1,
            "main_predication": 746.7215576171875,
            "objects": [
                {
                    "bbox": {"depth": 20.0, "height": 20.0, "width": 20.0, "x": 80.0, "y": 80.0, "z": 0.0},
                    "id": 18,
                    "name": "cube.stl",
                    "triangle_count": 12
                }
            ],
            "prepare_predication": 358.5657958984375,
            "sliced_time": 58,
            "sliced_time_with_cache": 0,
            "total_predication": 1133.287353515625,
            "triangle_count": 12,
            "settings_replaced_by_presets": [],
            "settings_replaced_values": [],
            "unknown_settings": [],
            "warning_message": "",
            "warnings": []
        }
    ],
    "settings_replaced_by_presets": [],
    "settings_replaced_values": [],
    "sparse_infill_density": 15.0,
    "unknown_settings": [],
    "wall_loops": 2
}
```

| Field | Meaning |
|-|-|
| `return_code` | 0, or the return code of the failure (see below) |
| `error_string` | The official sentence for the code, then what failed |
| `error_reason` | Only when a plate failed and more is known: the engine's own reason (which the official command lines print to stderr only), then what the load noted that can cause it (a model that looks saved in meters or inches, a `--machine`/`--process`/`--filament` file that could not be read) |
| `plate_index` | The `--slice` value |
| `prepare_time`, `export_time` | Milliseconds |
| `engine` | `bambustudio` or `orcaslicer` |
| `printer_preset`, `process_preset`, `filament_presets` | Optional catalog-validated names of the printer, process, and filament presets a model-file run with `--printer-preset` used. A process or filament not named is the printer's default, and every name is the preset's current one (an old name from its `renamed_from` is reported as the current name). They are captured before raw `--machine`/`--process`/`--filament` settings files can supply arbitrary ids, once the model reaches per-plate slicing; they are absent for 3MF projects, settings-file-only runs, project printer switches, and failures before that capture point. |
| `layer_height`, `wall_loops`, `sparse_infill_density` | The first sliced plate's values |
| `unknown_settings` | Settings in the file this engine does not have, by name. A name is never empty |
| `strict_mode` | `slicer_cli-orcaslicer`: whether `--strict` was given |
| `warnings` | `slicer_cli-orcaslicer`: one entry per warning with a fixed `class`: `config_value_substituted` (`file`, `key`, `old_value`, `new_value`: a value the engine did not know and replaced) and `slicing_warning_non_critical` (`plate_id`, `text`). The list is there with and without `--strict` |
| `settings_replaced_by_presets` | Settings the project file states and that printed with the preset's value instead: the file does not list them as changed by its maker (`different_settings_to_system`), and the desktop app drops such a value the same way. Only settings the app shows (a labelled setting outside its developer mode), not set by a flag, whose printed value differs from the file's; a per-nozzle-variant list is compared after the print narrows it to the plate's own variants, the file's value by the file's own variant lists, so a list the print only shortened is not named, nor one to which the new printer's preset only adds a value for another nozzle variant. Also on each sliced plate. The `ProjectRebasedOnSystemPresets` event's `replaced_settings` is the load's own list, before that narrowing, and can name more. A caller that edits a project file lists its edits there, gives them as setting flags, or slices with `--project-settings-as-saved` |
| `settings_replaced_values` | The settings of `settings_replaced_by_presets` with both values: a list of `{"key": "enable_arc_fitting", "file_value": "0", "used_value": "1"}`, the project file's value and the one that printed, both written as in the G-code's settings. `used_value` is null when the plate failed before its settings were final. Also on each sliced plate; the run's list has one entry for each value when plates printed a setting with different ones |
| `plates_without_pictures` | Only when a project 3MF was exported: its plates that have no picture, by number (see "Plate pictures" above for why and how to add one) |
| `plates_with_drawn_pictures` | Only when a project 3MF was exported: the plates whose main picture this run drew, by number |
| `sliced_plates[]` | One entry per sliced plate |
| `sliced_plates[].id` | The plate number |
| `sliced_plates[].sliced_time` | Milliseconds |
| `sliced_plates[].triangle_count` | Triangles on the plate |
| `sliced_plates[].total_predication`, `main_predication`, `prepare_predication` | Estimated time, seconds. `total_predication` is the whole job as the engine estimates it. `prepare_predication` is the start routine inside it (heating, homing, bed probing: the engine's estimate of the printer's start G-code, which is long on some printers; the G-code header calls it the first layer's printing time on the OrcaSlicer engines). `main_predication` is the total without the start routine and, on slicer_cli, without the prime tower and flush times, as the official result states it. Compare printers on `main_predication` |
| `sliced_plates[].filament_change_times` | Filament changes |
| `sliced_plates[].feature_type_times` | Seconds per feature (walls, infill, ...), on every engine. `Travel` is also inside the features it happens in, so the entries add up to more than the print time by that much. OrcaSlicer from 2.5 keeps no such table; the entries are its preview's sums of each move's time by feature |
| `sliced_plates[].warnings[]` | Every slicing warning of the plate: `message`, `level`, `tag`. The engine's "needs support" warning (`SlicingNeedSupportOn`) also states where, its `message` unchanged: `first_layer`, `last_layer`, `z_from`, `z_to` of the regions without support, and `unsupported_regions`, the same in words (the `warning` event `UnsupportedRegions` carries the same). `ExcessivePurgeWaste` is this command line's own: purging takes 30% or more of the plate's filament or of its print time. It carries `waste_g`, `waste_share`, `flush_time_s`, `flush_time_share` and `filament_changes`. `SupportCoverageNotChecked` too (slicer_cli-orcaslicer and slicer_cli-snapmaker): a plate with overhangs under tree supports, which those engines do not check for overhangs the supports missed, where Bambu Studio does and warns with `SlicingSupportIncomplete` |
| `sliced_plates[].objects[]` | `id`, `name`, `triangle_count`, `bbox` (`x`, `y`, `z`, `width`, `depth`, `height`). The box is on the plate's own bed, in mm from the bed's origin, on every plate. (The official result file states it in the project's scene, where plate 2 and later sit at their place in the plate grid.) |
| `sliced_plates[].filaments[]` | `id`, `filament_id`, `total_used_g`, `main_used_g`; on a printer with more than one nozzle also `extruder`, the nozzle the filament printed with (1 = left, 2 = right) |
| `sliced_plates[].filament_maps` | Printers with more than one nozzle (slicer_cli and slicer_cli-orcaslicer): the nozzle each of the project's filaments printed with, in filament order (1 = left, 2 = right), the plate's `slice_info.config` `filament_maps`. Set by `--filament-map`, else by the engine's own grouping |
| `sliced_plates[].filament_nozzle_map` | Printers with a nozzle rack (slicer_cli): the rack nozzle each of the project's filaments printed with, in filament order, 0-based, as the G-code's `filament_nozzle_map` states it |
| `sliced_plates[].filament_map_mode` | With `filament_maps` or `filament_nozzle_map`: the mode that chose it (`Manual` with `--filament-map`, `Auto For Flush` by default) |
| `sliced_plates[].warning_message` | The last slicing warning |
| `sliced_plates[].gcode_file` | The plate's G-code file |
| `downward_compatible_machine` | With `--downward-check`: the printers every plate fits |
| `upward_compatible_machine` | slicer_cli, after a settings merge: the newer printers the project suits |
| `upward_compatibility_taint` | slicer_cli with `--downward-check`: `PrintSequenceByObject` when a plate prints by object; `MultiNozzleDiameters` when the project's filaments select more than one nozzle diameter (the upward printers were then judged on their nozzle count) |

The preset-name fields and the last three compatibility fields are optional.

### Event lines

While it runs, slicer-cli writes one line per event on stdout:

```
[[SLICER_EVENT]] {"event":"<kind>","tag":"<what happened>","message":"<for people>", ...}
```

From the same run:

```
[[SLICER_EVENT]] {"curr_bed_type":"Textured PEI Plate","curr_bed_type_reason":"the printer model's default plate","defaults_replaced":[],"event":"presets_resolved","filaments":["Bambu PLA Basic @BBL A1M"],"message":"Settings built from BambuStudio system presets with every parent applied","printer":"Bambu Lab A1 mini 0.4 nozzle","process":"0.20mm Standard @BBL A1M","tag":"NamedPresetsResolved"}
[[SLICER_EVENT]] {"event":"model_loaded","message":"Loaded 1 object(s) from cube.stl","objects":1,"path":"cube.stl","tag":"ModelFileLoaded"}
[[SLICER_EVENT]] {"event":"progress","message":"All done, Success","percent":100,"plate_count":1,"plate_id":1,"plate_index":1,"plate_percent":100,"tag":"SliceProgress"}
```

The `event` kinds:

| Kind | When |
|-|-|
| `progress` | Progress of the run (`--progress`, on with `--slice`) |
| `presets_resolved`, `preset_resolution_failed`, `preset_error`, `preset_warning` | Named presets and system preset files: `ProjectPrinterSwitch` when `--printer-preset` moves a project 3MF, `ProcessSwitched` / `ProcessKept` when the new printer takes another process or keeps the project's. `--user-presets`: `UserPresetsLoaded` (`presets`: name, type, inherits, source of each), `UserPresetNameClash` (a system preset has the name and is used), `UserPresetDuplicate` (an earlier input gave the name: `kept`), `UserPresetRefused` (the refusal); `PresetParentUnknown` refuses a settings file whose parent is known nowhere |
| `model_loaded`, `model_warning`, `load_error`, `mesh_repaired` | Reading the model files |
| `orientation` | `--orient 1`: `OrientationsWeighed` per object, with every orientation the engine weighed (`candidates`) and its pick (`best`), each with its direction and the engine's seven numbers for it |
| `mesh_simplified` | `--simplify`: `MeshSimplified` per reduced part (`triangles_before`, `triangles_after`), `SimplifySkipped` for a part left as it is: already at or under the asked count, or nothing to collapse at the asked detail level. A `warning` / `LargeMesh` is the desktop's suggestion for a single-part object of a million triangles or more |
| `config_normalized`, `config_substituted`, `config_unknown_keys`, `config_value_rejected`, `config_load_failed`, `config_refused`, `override_rejected` | Reading and merging settings |
| `engine_mismatch` | A file made for the other engine |
| `arranged` | Placement, arrange and `--repetitions` |
| `plate_error`, `input_error`, `output_error` | A plate or a file that cannot be used |
| `validation_error`, `validation_warning` | The engine's checks before slicing |
| `slicing_error`, `slice_warning`, `warning`, `timelapse_warning`, `filament_map_limited` | Slicing. A `slice_warning` is one of the engine's G-code warnings: `tag` and `message` are the engine's key, `sentence` the sentence the desktop app shows for it. The bed temperature warning names the bed's temperature and each filament that softens at or under it. The traditional-timelapse warning is a `tip` on a run that did not ask for timelapse (`--enable-timelapse`); the engine raises it for every plate. A `slicing_error` of kind `SlicingErrors` words the engine's errors one line per object, and a failed slice (-100) carries that reason in `error_string` |
| `toolpath_conflict`, `toolpath_outside_bed`, `clearance_violation`, `filament_unprintable`, `gcode_check` | The checks on the finished G-code |
| `export`, `exported_3mf`, `export_note` | Files written by actions and exports |
| `engine_log` | Engine log lines (`--verbose`) |

The `tag` names the case within a kind; tools should read `event` and `tag`,
not the message.

### Return codes

The default call exits 0 when the G-code is written and 1 when it is not
(or when `--strict` ends the run on a warning).
`--slice` exits with the return code also written to `result.json`
(on Linux and macOS the shell shows it as 256 plus the code, for example 254
for -2):

| Code | Meaning |
|-|-|
| 0 | Success |
| -1 | Failed setting up the environment |
| -2 | Invalid parameters (an unknown flag, a value a flag does not take) |
| -3 | Input file not found |
| -5 | Settings file cannot be parsed |
| -6 | Model file cannot be parsed; `slicer_cli`: a project whose filament_extruder_variant / filament_self_index lengths do not match its filaments, or an unreadable `--import-positions` file |
| -8 | Unsupported instruction |
| -11 | STL export failed |
| -13 | 3MF export failed |
| -15, -16, -17 | The printer or process does not suit the project (settings merge) |
| -18 | Invalid values in the 3MF; `slicer_cli`: a filament colour that is not #RRGGBB or #RRGGBBAA when every plate is sliced (Bambu Studio 2.9.2) |
| -19 | The project names post-processing scripts |
| -21 | Arrange failed |
| -24 | The 3MF is from a newer app version |
| -25 | Bambu Studio: unsupported feature in the 3MF (the official code; no slicer-cli check gives it since Bambu Studio 2.9.1 slices a mixed filament). OrcaSlicer from 2.5: the statistics of `--export-statistics` could not be written |
| -50 | A plate is empty, an object is larger than the bed, or a prime tower with no room on the bed pushed the objects off it (`PrimeTowerDoesNotFit`: the tower's size and the settings that change it) |
| -51 | Invalid slicing settings |
| -52 | An object is partly outside the bed |
| -53, -54, -55 | Export or import of slicing data failed |
| -58 | Slicing took longer than `--mstpp` |
| -59 | More triangles than `--mtcpp` |
| -60 | Every object was skipped |
| -61 | Filaments do not suit the plate type |
| -62 | Filament temperatures too far apart |
| -63, -64 | Objects collide (by object, by layer) |
| -68 | A filament cannot print on the extruder its map names |
| -69 | A mixed filament is not valid: its components are different material types, or its slot has no filament of its own (`slicer_cli-orcaslicer`) |
| -100 | Slicing failed |
| -101 | G-code path conflicts. Between two objects, `--arrange 1` spaces the plate again. Between the prime tower and an object, `--wipe-tower-x` and `--wipe-tower-y` move the tower and `--arrange 1` places objects and tower again; the message names them |
| -102 | G-code in an area a multi-extruder printer cannot reach: each nozzle reaches only a part of the bed. `--arrange 1` places the plate's objects again; the message names it |
| -103 | A filament cannot print on the first layer of this plate type |
| -104 | G-code outside the printable area |
| -105 | G-code in the wrapping detection area |
| -108 | Not returned from Bambu Studio 2.9.2 on (it was: mixed nozzle diameters, a plate using one diameter or a map selecting fewer than two; upstream dropped the refusal) |

`result.json` gives the sentence for each code.

**What the messages say (issue #78).** The official sentences were written
for an upload service: they sent the caller to the desktop app "before
uploading", or blamed "the 3mf" for a value the command line gave. Each
message a caller reads now carries the engine's reason, names the setting
(and the flag) to change and the number it has, and gives no desktop advice.
The paths changed:

| Where | Code / event | Before | Now |
|-|-|-|-|
| `error_string` sentences (`cli_result_json.cpp`) | out of memory, process not compatible, invalid values, newer 3MF, -50, -51, -58, -59, -61 to -64, -100 to -105, file order, spiral vase, changed printer area, Bambu -25 and -108 | "Please verify the slicing of all plates in Bambu Studio / Orca Slicer / Snapmaker Orca before uploading", "try to upload again", "in the 3mf", "wait until MakerWorld supports them" | What failed, with the setting or flag: `curr_bed_type`, `print_sequence`, `spiral_mode`, `--mstpp`, `--mtcpp`, `--simplify`, `--allow-newer-file`, `printable_area` / `printable_height` / `bed_exclude_area`; -50 takes OrcaSlicer 2.5's words on every build |
| Engine exception text in `error_reason` and `error_string` (`cli_failure_reason.cpp`) | -100 | The engine's words only ("cut the bottom or enable supports") | Its words, then the setting: `enable_support = 1, --enable-support=1` for an empty first layer or floating regions; `--scale` / `--convert-unit` for "No object can be printed" or "No layers were detected"; `--wipe-tower-x`, `--wipe-tower-y`, `--enable-prime-tower=0` for a prime tower check |
| Critical slicing warning the run stops on, and `--strict` (`cli_plate_report.cpp`) | -100 | The warning's words in `error_string`; `error_reason` empty | The words go to `error_reason` too, after them what the load noted (`--convert-unit`), and the remedy: "empty layer between" names `enable_support` and thin parts |
| `--convert-unit` that changes nothing (`cli_run_steps.cpp`) | `model_warning` / `ConvertUnitNotApplied`, then -100 | The event only | The same sentence in the failure's `error_reason` and `error_string`: the engine's inch/meter test (volume under 8 mm3 / 0.008 mm3) and `--scale 25.4` / `--scale 1000` |
| Layer height over the nozzle (`cli_plate_print.cpp`) | -51 | "Layer height cannot exceed nozzle diameter" | Adds `layer_height is V mm and nozzle_diameter is D mm`, and `--layer-height` (or `initial_layer_print_height`, `--initial-layer-print-height`) |
| Any settings check that names a key (`cli_plate_print.cpp`) | -51 | The engine's sentence | Adds `(setting: KEY)` when the sentence does not name it (`StringObjectException::opt_key`) |
| Triangle limit (`cli_run_steps.cpp`) | -59 | Stopped at the first part over the limit: "raise --mtcpp above N, or split the plate" | The plate's whole count, `mtcpp (--mtcpp)`, and `--simplify` / `--simplify-triangles` |
| Post-processing scripts (`cli_run_steps.cpp`) | -19 | "or slice it in the desktop app" | `post_process = []`, or `--normative-check=0` |
| Slice warnings the desktop shows a sentence for (`cli_engine_events.cpp`) | `slicing_warning` | The desktop sentence | Adds the setting: `nozzle_type` / `required_nozzle_HRC`, `timelapse_type = 1`, `enable_prime_tower = 1 (--enable-prime-tower=1)` |
| Slice warnings with no desktop sentence | `slicing_warning` | The bare key (`bed_temperature_too_high_than_filament`) | The key in words, with the key kept |
| Snapmaker project schema newer than the engine (`cli_snapmaker.cpp`) | `NewerProjectSchema` | "Please update to the latest version and try again" | The file's schema number, the engine's, and that unknown settings are left out |
| Large mesh (`cli_simplify.cpp`) | `warning` / `LargeMesh` | The sentence | Adds `remedy_flags`: `--simplify`, `--simplify-ratio`, `--simplify-triangles` |
| Unknown preset name (`cli_named_presets.cpp`) | -5 | "See --list-presets." | Adds that a person's own preset is given with `--user-presets` |
| User preset or settings file whose parent is known nowhere (`cli_user_presets.cpp`, `cli_load_settings.cpp`) | -5, `UserPresetRefused` / `PresetParentUnknown` | Sliced with the parent's keys at the engine defaults, silently | Refused, naming the file, the preset, the missing parent, `inherits` and `--user-presets` |

## slicer_cli-rust

`slicer_cli-rust` runs the Rust port of the Bambu Studio engine. It is built
from this repository by cargo ([building.md](building.md), "The Rust engine"),
it is not in the packages, and its G-code does not match `slicer_cli`'s yet
([rust-engine/README.md](rust-engine/README.md) has the scores). "All binaries"
elsewhere in this document means the three packaged programs.

Its command line is read as the C++ program of the chosen engine reads it: every
flag of this document, with the same sentences for a wrong value, an unknown
flag or a flag of another engine. `slicer_cli-rust --engine NAME --list-flags`
and `--help` say which flags it carries out. A flag that nothing carries out yet
is refused by name before anything is loaded, with a sentence that points at the
C++ program (return code `-2`).

```sh
slicer_cli-rust [--engine NAME] [--config FILE] [-o FILE] [-v] MODEL
slicer_cli-rust --config run.json
```

Three things are its own:

| Flag | What it does |
|-|-|
| `--engine NAME` | Which engine to slice as, and whose flags are read: `bambu` (the default), `orca` or `snapmaker`. The port slices as Bambu Studio only so far: a slice with the other two is refused, with the name of the program to use |
| `--config FILE` | A settings bundle (JSON), as `slicer_cli --config` takes, or a run file, which sets the whole run (below) |
| `--config-schema` | Prints the JSON Schema of the run files of the chosen engine |

An STL needs a settings bundle, since presets are not loaded yet. Model files
are STL so far, or one 3MF with its settings inside.

### Run files

A run file is one JSON file that sets a whole run: the engine, the model files,
every flag and every print setting. `slicer_cli-rust --config run.json` needs
nothing else.

```json
{
  "$schema": "https://github.com/Helio-Additive/slicer-cli/blob/main/schemas/run-config.bambu.schema.json",
  "engine": "bambu",
  "inputs": ["parts/bracket.stl", "parts/cover.stl"],
  "options": {
    "config": "settings/x1c-pla.json",
    "slice": 1,
    "outputdir": "out",
    "allow_rotations": true
  },
  "settings": {
    "layer_height": 0.2,
    "sparse_infill_density": "15%",
    "nozzle_temperature": [220],
    "enable_support": true
  }
}
```

- **`$schema` makes it a run file.** It names the engine's schema, as a URL or
  as a path that ends in `run-config.<engine>.schema.json`. A file without it is
  a settings bundle, whatever else it holds. An editor that knows JSON Schema
  completes and checks the file from the same line.
- **`engine`** may be left out: it is the schema's engine.
- **`inputs`** are the model files, in the order of the command line.
- **`options`** are the flags that are no print settings, by their long names
  with underscores: the `key` of `--list-flags`, or the name of a flag of
  slicer-cli's own (`printer_preset`, `replace_filament`). A flag without a value
  is `true` or `false`, a number is a number, and a flag that may be repeated or
  takes a list is a list. Transforms (`rotate`, `scale`) run in the order they
  are written. The settings bundle of the run is `options.config`.
- **`settings`** are the print settings `--list-settings` names, with the values a
  settings bundle has: numbers and switches as such or as text, lists as lists.
  They count as the flags of the same names do, so they win over the project, the
  presets and `options.config`.
- **Relative paths in the file start at the folder of the file**, not at the
  current folder. Paths on the command line stay as they are. An output that
  the file does not name goes where it goes without a file: `output.gcode`, or
  `--outputdir`, in the current folder.
- **The command line wins** over the file, for the same flag or setting; the rest
  of the file stays. A list on the command line (`--filament-preset` twice, model
  files) replaces the file's list. An `--engine` on the command line picks whose
  flags the file is read with.
- **One run file, and it is the only `--config`.** A second `--config` beside it is
  refused, and so is a run file named in another one.

The file goes through the parser of the command line, so a value is refused with
the sentence it has there, and with its place in the file as a JSON pointer:

```
Error: --brim-width: 'wide' is not a value BambuStudio takes for this flag; it takes a number (run.json: /settings/brim_width)
Error: 'layer_hight' is not a print setting of the BambuStudio engine; the nearest is 'layer_height' (run.json: /settings/layer_hight)
```

The schemas are [`run-config.bambu.schema.json`](../schemas/run-config.bambu.schema.json),
[`run-config.orca.schema.json`](../schemas/run-config.orca.schema.json) and
[`run-config.snapmaker.schema.json`](../schemas/run-config.snapmaker.schema.json).
The program writes them from the table the parser reads, with the types, the
names, the bounds, the defaults and the help texts, and checks every value of a
run file against the same rules. What a schema cannot say is refused by the
program: a rule between values (a vase has one wall), and the bounds of a number
that is written as text. `pipe` works on Linux only, as the flag does.

## Known upstream behaviour

These OrcaSlicer behaviours come from the OrcaSlicer engine or the printer
profiles it ships at its pin, not from slicer-cli; slicer_cli-orcaslicer keeps
them as they are.

- **`--load-slicedata` returns -57 and the plate is sliced normally.**
  OrcaSlicer's `Print.cpp` writes each extrusion path's polyline as a
  `Polyline3` (`[[x, y, z]]`, line 6133; `ExtrusionEntity.hpp` 177) and reads it
  back as a 2D `Polyline` (line 6409), so the read stops with a JSON
  type error and the load returns -57 (lines 7174-7177; all at `f92a7c0`). The
  official OrcaSlicer v2.4.0-alpha gave the same -57. slicer_cli-orcaslicer
  then slices the plate normally and reports `SliceDataNotLoaded`. Bambu
  Studio's paths hold a plain `Polyline` (`ExtrusionEntity.hpp` 215), so
  slicer_cli round-trips.
- **`--arrange 1` cannot place a part on the Anycubic Kobra 3.** Its
  `bed_exclude_area` (all four nozzle sizes) lists the whole bed square and
  then an inner square; the engine makes one exclusion box from every 4 points
  (`PartPlate.cpp` 627-644 at `f92a7c0`), so the first box covers the whole
  bed. slicer_cli-orcaslicer stops at the arrange with -21; the official
  OrcaSlicer v2.4.0-alpha CLI left the part off the plate and ended with -50,
  "nothing to be sliced". Without `--arrange 1` the printer slices. Avoid it
  with `--bed-exclude-area 0x0`. The two other printers this note named for
  OrcaSlicer 2.4 (Construct 1, Folgertech i3 0.6) arrange and slice on 2.5.2.
- **Snapmaker Orca prints an object's infill in the object's own filament.**
  A project-level `sparse_infill_filament` does not reach an object that has
  its own filament: Snapmaker Orca 2.4.1 gives that filament to the object's
  walls and infill (`PrintObject.cpp` 3238-3247 at `bac6fd5`). Bambu Studio
  (3644 at v02.09.01.70) and OrcaSlicer 2.5 (4323 at `f92a7c0`) let the
  feature's own filament win, so the same project uses one more filament
  there.
- **The prime volume of a Bambu project is kept as the file has it.** The
  official Bambu Studio command line sets `filament_prime_volume` to 45 for
  every filament of a Bambu project it slices without `--load-filaments`
  (`BambuStudio.cpp` 7422-7431 at v02.09.01.70); the desktop app slices with
  the file's value, and so does slicer-cli. For the official command line's
  G-code, pass `--filament-prime-volume` with 45 for each filament.
- **Preset names change between OrcaSlicer releases.** From 2.4.2 to 2.5.2,
  789 filament names, 22 process names and one printer name no longer exist.
  The profiles state a successor for most (`renamed_from`), and a name with a
  successor still works: `--filament-preset "Prusa Generic PLA @MK4"` slices
  and reports `Generic PLA @Prusa MK4`. 41 filament names and one process
  name have no successor and are refused with the close names. Read the
  current names with `--list-presets --printer NAME`.
- **A printer's default filament may not be its own.** In OrcaSlicer's
  shipped profiles some printers name a default filament that does not list
  them as compatible. `--printer-preset` with no `--filament-preset` then
  takes the first compatible filament, the app's own rule for a newly picked
  printer (`PresetBundle::load_selections`), and says so
  (`presets_resolved`, `defaults_replaced`). At 2.5.2 the Creality K2 Plus
  0.4 gets `Generic ABS @K2 Plus-all` this way; at 2.4.2 it got a PLA. A read
  of the profile files finds this on 191 printer presets at 2.5.2 (172 at
  2.4.2). Name the filament with `--filament-preset`.
- **A Bambu Lab H2D with no filament named starts with one filament.**
  OrcaSlicer 2.5 gives a printer one filament when it is
  `single_extruder_multi_material`, else one per extruder
  (`PresetBundle::min_filament_count`, `PresetBundle.cpp` 5419-5424 at
  `f92a7c0`); 2.4.2 gave one per extruder. Give `--filament-preset` once per
  filament the plate uses.
- **OrcaSlicer 2.5 names filaments with ids of its own.** The filament
  presets OrcaSlicer ships, the Bambu Lab ones too, carry ids such as
  `OFoiVqVM` where 2.4 had Bambu's `GFA00`. A Bambu Lab printer knows only
  Bambu's ids, so the app and the official command line write those into the
  sliced file's `slice_info.config` for a Bambu Lab printer, from the engine's
  table `resources/printers/bambu_filament_ids.json`
  (`BBLPrinterAgent.cpp` 56-84, `OrcaSlicer.cpp` 7407-7447 at f92a7c0), and so
  does slicer_cli-orcaslicer. The project's settings (`filament_ids`),
  `--export-settings` and `result.json` keep OrcaSlicer's ids, and another
  maker's printer gets them unchanged.
- **The Snapmaker U1 refuses 42 of its 93 filaments on its default plate.**
  OrcaSlicer 2.5.2's U1 profile turns on plate types
  (`support_multi_bed_types`) and names "Textured PEI Plate" as the default
  (`fdm_U1.json`), and the app now reads that name
  (`Preset::get_default_bed_type`, `Preset.cpp` 1140-1171 at f92a7c0). 42
  filaments of the U1, "Snapmaker PLA @U1" among them, state no temperature
  for that plate, so the engine refuses the plate (-61) before it slices;
  2.4.2 sliced them. The refusal names the flag that slices:
  `--curr-bed-type "High Temp Plate"`.
- **A setting value the engine does not know.** OrcaSlicer 2.5's own command
  line replaces the value, says so on stderr and in `result.json`
  (`warnings`, class `config_value_substituted`), and slices on.
  slicer_cli-orcaslicer reports it the same way and then refuses the project
  (-18) as before; `--allow-substitution` slices it.
- **Filament files without colours on a model file.** OrcaSlicer 2.5's command
  line gives every filament loaded with `--load-filaments` the colour white
  and builds the flush volumes for them (`OrcaSlicer.cpp` 3874-3886 and
  3973-4047 at f92a7c0); 2.4 kept the option's default table for one filament
  and failed for two. slicer_cli-orcaslicer does the same as 2.5. Give
  `--filament-colour` for the real colours: the flush volumes follow them.
- **"Nozzle Manual" needs the nozzle rack from a project.** OrcaSlicer rebuilds
  its nozzle grouping from `--filament-map`, `--filament-volume-map`,
  `--filament-nozzle-map` and the rack the settings describe
  (`extruder_nozzle_stats`, `ToolOrdering.cpp` 1822-1838 at f92a7c0). Its
  command line has no flag for the rack, so it comes from a project the app
  saved after a device sync. Without it slicer_cli-orcaslicer refuses the run
  (-2) and says so; the official command line goes on and fails at export.
- **Mixed filaments.** A list flag takes its value with `=`:
  `--filament-is-mixed=0,0,1 --filament-mixed-components=";;1,2"`. A mixed
  filament whose components are different material types, or a mixed slot
  with no filament of its own, is refused (-69) as in the official command
  line.

In both engines on Windows, an STL or OBJ object is named from the text after
the last `\` of its path only (`DIR_SEPARATOR` in `Format/STL.cpp` lines 10-12
and 33-34, and in `Format/OBJ.cpp`, of both engines). A path written with `/`,
such as `parts/cube.stl`, names the object `parts/cube.stl`. `--export-stls`
then writes `<folder>/obj_1_parts/cube.stl` into a folder that does not exist,
and reports "Writing ... failed". Give the path with `\`, or run from the
model's folder.
