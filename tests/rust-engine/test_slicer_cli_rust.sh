#!/usr/bin/env bash
# slicer_cli-rust: the call it takes, the flags it refuses, its return codes,
# and one slice of each input kind.
#
# Usage:  tests/rust-engine/test_slicer_cli_rust.sh <slicer_cli-rust>
set -uo pipefail

BIN="${1:?usage: $0 <slicer_cli-rust>}"
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
DATA="$ROOT/crates/libslic3r/tests/data"
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
PASS=0; FAIL=0

ok()   { PASS=$((PASS + 1)); echo "PASS [$1]"; }
fail() { FAIL=$((FAIL + 1)); echo "FAIL [$1] $2"; }

# expect_exit NAME WANT -- command...
expect_exit() {
    local name="$1" want="$2"; shift 3
    "$@" >"$TMP/out" 2>"$TMP/err"; local got=$?
    if [ "$got" -eq "$want" ]; then ok "$name"; else fail "$name" "exit $got, want $want: $(head -c 300 "$TMP/err")"; fi
}

expect_exit help 0 -- "$BIN" --help
grep -q -- '--config FILE' "$TMP/out" && ok help-names-config || fail help-names-config "no --config in --help"

# A flag of slicer_cli that this program does not take: refused by name, with
# CLI_INVALID_PARAMS (-2, exit status 254), pointing at slicer_cli.
for pair in --export-settings=a.json --estimate-mode=1; do
    flag="${pair%%=*}"
    expect_exit "refuses$flag" 254 -- "$BIN" "$pair" --slice 1 --outputdir "$TMP/refused" "$DATA/painted_cube.3mf"
    if grep -q "^$flag is not a flag of slicer_cli-rust" "$TMP/err" && grep -q 'Use slicer_cli ' "$TMP/err"; then
        ok "sentence$flag"
    else
        fail "sentence$flag" "$(cat "$TMP/err")"
    fi
done
# A refused command line with --slice leaves result.json in --outputdir, as slicer_cli's does (cli_startup.cpp 180-191).
grep -q '"return_code": -2' "$TMP/refused/result.json" 2>/dev/null && ok refused-slice-result-json || fail refused-slice-result-json "no result.json of the refused --slice"

expect_exit timing-missing-input 1 -- "$BIN" --gcode-timing "$TMP/missing.gcode" "$TMP/missing.gcode"
grep -q '"error_code":"INPUT_UNREADABLE"' "$TMP/out" && test ! -s "$TMP/err" && ok timing-error-json || fail timing-error-json "$(cat "$TMP/out" "$TMP/err")"

# The refusal comes before anything loads: the model file here does not exist.
expect_exit refused-before-loading 254 -- "$BIN" "$TMP/no-such.stl" --export-settings "$TMP/settings.json"
# slicer_cli's loader refuses an STL that is not there (cli_load_slice_inputs.cpp 99-105): its sentence, exit 1.
expect_exit missing-model 1 -- "$BIN" "$TMP/no-such.stl"
grep -q '^Failed to load STL file$' "$TMP/err" && ok missing-model-sentence || fail missing-model-sentence "$(cat "$TMP/err")"
expect_exit missing-model-to-export 1 -- "$BIN" "$TMP/no-such.stl" --export-stl
expect_exit no-model 1 -- "$BIN" -o "$TMP/x.gcode"

# --engine: one of three; an engine the port does not slice as yet is refused with the C++ program to use.
expect_exit engine-unknown 254 -- "$BIN" --engine prusa "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
for pair in orca:slicer_cli-orcaslicer snapmaker:slicer_cli-snapmaker; do
    expect_exit "engine-${pair%%:*}-refused" 254 -- "$BIN" --engine "${pair%%:*}" --config "$DATA/cube_arachne_settings.json" -o "$TMP/engine.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
    grep -q "use ${pair#*:}\$" "$TMP/err" && ok "engine-${pair%%:*}-sentence" || fail "engine-${pair%%:*}-sentence" "$(cat "$TMP/err")"
done
expect_exit engine-bambu 0 -- "$BIN" --engine bambu --config "$DATA/cube_arachne_settings.json" -o "$TMP/engine.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"

# Without settings a model file is sliced on the defaults of the engine, as slicer_cli slices it.
expect_exit stl-without-settings 0 -- "$BIN" -o "$TMP/defaults.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
expect_exit no-model-file-refused 1 -- "$BIN" "$ROOT/README.md"

# A slice of each input kind.
check_gcode() {
    local name="$1" file="$2"
    if [ -s "$file" ] && grep -q '^; FEATURE: Outer wall' "$file" && grep -q '^G1 .*E' "$file"; then
        ok "$name"
    else
        fail "$name" "no usable G-code in $file"
    fi
}
# A 3MF with geometry only names no printer: refused as slicer_cli refuses it, exit status 1. The cube was saved by an
# app that does not name itself, and slicer_cli for Bambu Studio 02.09.02.65 says so (src/cli_startup.cpp 389-417,
# cli_model_load.cpp 208); with PIN_7AFF212_CLI=0 the sentence is the one of 02.09.01.70 (cli_startup.cpp 379-393 there).
expect_exit geometry-only-3mf-refused 1 -- "$BIN" -o "$TMP/3mf/geometry.gcode" "$DATA/painted_cube.3mf"
if [ "${PIN_7AFF212_CLI:-1}" = 0 ]; then
    geometry_only_sentence='holds geometry only, with no printer or print settings. Name the printer with --printer-preset'
else
    geometry_only_sentence='is a project saved by an app that does not name itself. This engine reads only its geometry, as Bambu Studio does: name the printer to slice it for with --printer-preset'
fi
if grep -q "$geometry_only_sentence" "$TMP/err" && [ ! -e "$TMP/3mf/geometry.gcode" ]; then
    ok geometry-only-3mf-sentence
else
    fail geometry-only-3mf-sentence "$(cat "$TMP/err")"
fi
# The same cube as a Bambu Studio project with its settings.
expect_exit slice-3mf 0 -- "$BIN" -o "$TMP/3mf/cube.gcode" "$DATA/painted_cube_tagged.3mf"
check_gcode slice-3mf-gcode "$TMP/3mf/cube.gcode"
expect_exit slice-stl 0 -- "$BIN" --config "$DATA/cube_arachne_settings.json" --output="$TMP/stl.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
check_gcode slice-stl-gcode "$TMP/stl.gcode"

# A job Print::validate() refuses is refused as slicer_cli refuses it
# (main.cpp:11466-11636): the validation_error event on stdout, "Validation
# error: <sentence>" and the tip on stderr, exit status 1. Here the layer height
# (0.5 mm) is over the nozzle diameter (0.4 mm).
sed 's/"layer_height": "0.2"/"layer_height": "0.5"/' "$DATA/cube_arachne_settings.json" > "$TMP/lh05.json"
expect_exit validation-refused 1 -- "$BIN" --config "$TMP/lh05.json" -o "$TMP/lh05.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
if grep -q '^Validation error: Layer height cannot exceed nozzle diameter$' "$TMP/err" \
    && grep -q '^  --machine, --filament, and --process options$' "$TMP/err" \
    && grep -qF '[[SLICER_EVENT]] {"event":"validation_error","message":"Layer height cannot exceed nozzle diameter","opt_key":"layer_height","tag":"STRING_EXCEPT_NOT_DEFINED"}' "$TMP/out"; then
    ok validation-sentence
else
    fail validation-sentence "$(cat "$TMP/out" "$TMP/err")"
fi

# Print::validate checks support_line_width only for an object with support or
# a raft (Print.cpp:1795-1798): slicer_cli slices this job, so does this program.
sed 's/"support_line_width": "[0-9.]*"/"support_line_width": "0.1"/' "$DATA/cube_arachne_settings.json" > "$TMP/slw01.json"
expect_exit support-width-unused 0 -- "$BIN" --config "$TMP/slw01.json" -o "$TMP/slw01.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"

# Print::validate checks every region's line widths, internal solid infill
# among them (Print.cpp:1796-1800): slicer_cli refuses an internal solid infill
# width of 0.1 mm under a 0.2 mm layer with this event and sentence.
sed 's/"internal_solid_infill_line_width": "[0-9.]*"/"internal_solid_infill_line_width": "0.1"/' "$DATA/cube_arachne_settings.json" > "$TMP/isw01.json"
expect_exit internal-solid-width-refused 1 -- "$BIN" --config "$TMP/isw01.json" -o "$TMP/isw01.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
if grep -q '^Validation error: Too small line width$' "$TMP/err" \
    && grep -qF '[[SLICER_EVENT]] {"event":"validation_error","message":"Too small line width","opt_key":"internal_solid_infill_line_width","tag":"STRING_EXCEPT_NOT_DEFINED"}' "$TMP/out"; then
    ok internal-solid-width-sentence
else
    fail internal-solid-width-sentence "$(cat "$TMP/out" "$TMP/err")"
fi

# A filament whose bed temperature for the plate type is 0 cannot print on that
# plate (Print.cpp:1805-1832): slicer_cli refuses the job with the plate, the
# filament and the type STRING_EXCEPT_FILAMENT_NOT_MATCH_BED_TYPE.
sed 's/"textured_plate_temp": \[[^]]*\]/"textured_plate_temp": ["0"]/' "$DATA/cube_arachne_settings.json" > "$TMP/tpt0.json"
expect_exit bed-type-refused 1 -- "$BIN" --config "$TMP/tpt0.json" -o "$TMP/tpt0.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
if grep -q '^Validation error: Plate 1: Textured PEI Plate does not support filament 1$' "$TMP/err" \
    && grep -qF '[[SLICER_EVENT]] {"event":"validation_error","message":"Plate 1: Textured PEI Plate does not support filament 1\n","params":["1","Textured PEI Plate","1"],"tag":"STRING_EXCEPT_FILAMENT_NOT_MATCH_BED_TYPE"}' "$TMP/out"; then
    ok bed-type-sentence
else
    fail bed-type-sentence "$(cat "$TMP/out" "$TMP/err")"
fi

# A validate() warning does not stop the slice; slicer_cli emits it as the
# validation event and "Validation warning: <sentence>" on stdout
# (main.cpp:11483-11494, 11528-11531). The precise outer wall warning
# (Print.cpp:1834-1840) leaves is_warning false, so its event is
# "validation_error".
sed '1s/^{/{ "precise_outer_wall": "1", "wall_sequence": "outer wall\/inner wall",/' "$DATA/cube_arachne_settings.json" > "$TMP/pow.json"
expect_exit precise-outer-wall-warned 0 -- "$BIN" --config "$TMP/pow.json" -o "$TMP/pow.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
if grep -q '^Validation warning: Precise outer wall will be ignored unless the order of walls is set to inner/outer$' "$TMP/out" \
    && grep -qF '[[SLICER_EVENT]] {"event":"validation_error","message":"Precise outer wall will be ignored unless the order of walls is set to inner/outer","opt_key":"precise_outer_wall","tag":"STRING_EXCEPT_NOT_DEFINED"}' "$TMP/out"; then
    ok precise-outer-wall-warning
else
    fail precise-outer-wall-warning "$(cat "$TMP/out")"
fi

# The bed check reads every filament the print uses, the support filament among
# them (Print::extruders, Print.cpp:523-576): two filaments, support printed
# with filament 2, whose Textured PEI Plate temperature is 0. slicer_cli refuses
# it naming filament 2.
python3 - "$DATA/cube_arachne_settings.json" "$TMP/sup2.json" <<'EOF'
import json, sys
d = json.load(open(sys.argv[1]))
for k, v in list(d.items()):
    if isinstance(v, list) and len(v) == 1 and (k.startswith('filament') or k.startswith('nozzle_temperature') or '_plate_temp' in k):
        d[k] = v * 2
d.update({'filament_colour': ['#FF0000', '#00FF00'], 'textured_plate_temp': ['55', '0'],
          'textured_plate_temp_initial_layer': ['55', '0'], 'enable_support': '1',
          'support_filament': '2', 'support_interface_filament': '2'})
json.dump(d, open(sys.argv[2], 'w'), indent=4)
EOF
expect_exit support-filament-bed-refused 1 -- "$BIN" --config "$TMP/sup2.json" -o "$TMP/sup2.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
if grep -qF '[[SLICER_EVENT]] {"event":"validation_error","message":"Plate 1: Textured PEI Plate does not support filament 2\n","params":["1","Textured PEI Plate","2"],"tag":"STRING_EXCEPT_FILAMENT_NOT_MATCH_BED_TYPE"}' "$TMP/out"; then
    ok support-filament-bed-sentence
else
    fail support-filament-bed-sentence "$(cat "$TMP/out" "$TMP/err")"
fi

# The settings' values are checked before anything slices (main.cpp:9438-9593,
# DynamicPrintConfig::validate(true), PrintConfig.cpp:10641-10916): spiral vase
# mode with two walls, 15% infill and five top layers is refused as slicer_cli
# refuses it, with the config_refused event, the sentence on stderr and exit 1.
sed 's/"spiral_mode": "0"/"spiral_mode": "1"/' "$DATA/cube_arachne_settings.json" > "$TMP/spiral.json"
expect_exit spiral-config-refused 1 -- "$BIN" --config "$TMP/spiral.json" -o "$TMP/spiral.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
spiral_sentence='BambuStudio cannot print this file as it is: sparse_infill_density: Invalid value when spiral vase mode is enabled: 15.000000; top_shell_layers: Invalid value when spiral vase mode is enabled: 5; wall_loops: Invalid value when spiral vase mode is enabled: 2. Give --sparse-infill-density, --top-shell-layers, --wall-loops a value in range to override it. --allow-substitution lets the engine use its own default for a value it does not know instead.'
if grep -qxF "Param values in 3mf/config error: $spiral_sentence" "$TMP/err" \
    && grep -qxF "[[SLICER_EVENT]] {\"event\":\"config_refused\",\"message\":\"$spiral_sentence\",\"settings\":{\"sparse_infill_density\":\"Invalid value when spiral vase mode is enabled: 15.000000\",\"top_shell_layers\":\"Invalid value when spiral vase mode is enabled: 5\",\"wall_loops\":\"Invalid value when spiral vase mode is enabled: 2\"},\"tag\":\"InvalidValues\",\"unknown_values\":[]}" "$TMP/out"; then
    ok spiral-config-sentence
else
    fail spiral-config-sentence "$(cat "$TMP/out" "$TMP/err")"
fi

# A value out of range that the desktop's own check finds the same way is the
# file's: slicer_cli warns (InvalidValuesNoted) and slices.
sed 's/"tree_support_wall_count": "-1"/"tree_support_wall_count": "-2"/' "$DATA/cube_arachne_settings.json" > "$TMP/tswc.json"
expect_exit out-of-range-noted 0 -- "$BIN" --config "$TMP/tswc.json" -o "$TMP/tswc.gcode" "$ROOT/tests/rust-engine/fixtures/Cube_25.6.stl"
noted_sentence="Invalid values found in the 3MF/config: tree_support_wall_count: -2 not in range [-1.000000,2.000000]. The run slices with them as they are, and the slice's own check of each object against its nozzle and plate still applies. Give --tree-support-wall-count a value in range to change it."
if grep -qxF "Warning: $noted_sentence" "$TMP/err" \
    && grep -qxF "[[SLICER_EVENT]] {\"event\":\"warning\",\"message\":\"$noted_sentence\",\"plate_id\":1,\"settings\":{\"tree_support_wall_count\":\"-2 not in range [-1.000000,2.000000]\"},\"tag\":\"InvalidValuesNoted\"}" "$TMP/out"; then
    ok out-of-range-noted-sentence
else
    fail out-of-range-noted-sentence "$(cat "$TMP/out" "$TMP/err")"
fi

# The same input gives the same bytes.
"$BIN" -o "$TMP/again.gcode" "$DATA/painted_cube_tagged.3mf" >/dev/null 2>&1
if cmp -s "$TMP/3mf/cube.gcode" "$TMP/again.gcode"; then ok deterministic; else fail deterministic "two runs differ"; fi

expect_exit scoped-geometry 0 -- python3 "$ROOT/tests/rust-engine/scoped_geometry.py" "$BIN"
expect_exit plate-filament-routing 0 -- python3 "$ROOT/tests/rust-engine/plate_filament_routing.py" "$BIN"
expect_exit switch-filament-end 0 -- python3 "$ROOT/tests/rust-engine/switch_filament_end.py" "$BIN"
expect_exit explicit-nozzle-mapping 0 -- python3 "$ROOT/tests/rust-engine/explicit_nozzle_mapping.py" "$BIN"
expect_exit printer-default-plate 0 -- python3 "$ROOT/tests/rust-engine/printer_default_plate.py" "$BIN"
expect_exit settings-nozzle-stats 0 -- python3 "$ROOT/tests/rust-engine/settings_nozzle_stats.py" "$BIN"
expect_exit object-layer-heights 0 -- python3 "$ROOT/tests/rust-engine/object_layer_heights.py" "$BIN"
# The pin's brim (LIVE_BRIM_PIN): every job that matches slicer_cli byte for byte. The one with supports is in since
# R1026 (the supports' brim, then the supports with one travel to their first path, GCode.cpp 7611); the one with
# two model files since R1050 (CLI_SEVERAL_MODEL_FILES_OUTPUT: placed as on load, not arranged).
expect_exit live-brim 0 -- python3 "$ROOT/tests/rust-engine/live_brim.py" "$BIN" --jobs auto-tall-box,auto-block,outer-only,outer-only-gap,inner-only-ring,outer-and-inner-ring,no-brim,outer-only-two-objects,project-outer-only,project-auto,outer-only-support
# R1048: the brim keeps out of the fake prime tower made before it (BRIM_FAKE_WIPE_TOWER, Brim.cpp 1096-1104).
expect_exit brim-fake-wipe-tower 0 -- python3 "$ROOT/tests/rust-engine/brim_fake_wipe_tower.py" "$BIN"
expect_exit foreign-3mf-defaults 0 -- python3 "$ROOT/tests/rust-engine/foreign_3mf_defaults.py" "$BIN"
expect_exit single-filament-prime-tower 0 -- python3 "$ROOT/tests/rust-engine/single_filament_prime_tower.py" "$BIN"
expect_exit threemf-object-frame 0 -- python3 "$ROOT/tests/rust-engine/threemf_object_frame.py" "$BIN"
expect_exit threemf-tree-support 0 -- python3 "$ROOT/tests/rust-engine/threemf_tree_support.py" "$BIN"
expect_exit aux-fan-fallback 0 -- python3 "$ROOT/tests/rust-engine/aux_fan_fallback.py" "$BIN"
expect_exit no-valid-nozzle 0 -- python3 "$ROOT/tests/rust-engine/no_valid_nozzle.py" "$BIN"
expect_exit published-nozzle-map 0 -- python3 "$ROOT/tests/rust-engine/published_nozzle_map.py" "$BIN"
expect_exit default-config-keys 0 -- python3 "$ROOT/tests/rust-engine/default_config_keys.py" "$BIN"
# A --config file that is missing or no JSON: said, and the model is sliced with the defaults.
if [ "${PIN_7AFF212_CLI:-1}" != 0 ]; then
expect_exit unread-config-file 0 -- python3 "$ROOT/tests/rust-engine/unread_config_file.py" "$BIN"
fi
expect_exit filament-overrides 0 -- python3 "$ROOT/tests/rust-engine/filament_overrides.py" "$BIN"
expect_exit plate-nozzle-diameter 0 -- python3 "$ROOT/tests/rust-engine/plate_nozzle_diameter.py" "$BIN"
expect_exit single-diameter-map 0 -- python3 "$ROOT/tests/rust-engine/single_diameter_map.py" "$BIN"
expect_exit filament-map-limited 0 -- python3 "$ROOT/tests/rust-engine/filament_map_limited.py" "$BIN"
expect_exit result-events 0 -- python3 "$ROOT/tests/rust-engine/result_events.py" "$BIN"
expect_exit production-3mf 0 -- python3 "$ROOT/tests/rust-engine/production_3mf.py" "$BIN"
# R1024: the first layer's wall order after an outer_only brim (OBJECT_CONFIG_BRIM_PIN), a cube painted with two
# of eight filaments (FLUSH_ORDER_FILAMENT_LISTS_PIN) and a tree support's toolpaths and lifts
# (TREE_SUPPORT_ORGANIC_PIN, SIMPLIFY_SUPPORT_PATH_PIN, REGISTER_SUPPORTS_FOR_LIFT_PIN, TREE_SUPPORT_WIPE_PATH_PIN,
# SUPPORT_COOLING_PARTICIPATION_PIN).
expect_exit first-layer-wall-order 0 -- python3 "$ROOT/tests/rust-engine/first_layer_wall_order.py" "$BIN"
expect_exit painted-cube-two-colours 0 -- python3 "$ROOT/tests/rust-engine/painted_cube_two_colours.py" "$BIN"
expect_exit tree-support-paths 0 -- python3 "$ROOT/tests/rust-engine/tree_support_paths.py" "$BIN"
# R1025: the unretract feedrate and the layer change of a job on the defaults (DERETRACT_SPEED_FALLBACK,
# LAYER_CHANGE_EMPTY_TEMPLATE_PIN). tree-support-paths above also covers normal(auto), the snug, slim and strong
# styles, the cooling of support-only layers and the lifts (NORMAL_SUPPORT_PIN, COOLING_FLUSH_AT_OBJECT_LAYER,
# LAYER_HEIGHT_G6, LIFT_TRAVEL_BBOX_DEFINED, LIFT_OVERHANGS_AT_LAYER_START).
expect_exit foreign-3mf-gcode-lines 0 -- python3 "$ROOT/tests/rust-engine/foreign_3mf_gcode_lines.py" "$BIN"
# A first layer shorter than the layer time is slowed down like any other (GCodeEditor.cpp 117).
expect_exit first-layer-slowdown 0 -- python3 "$ROOT/tests/rust-engine/first_layer_slowdown.py" "$BIN"
# The pin's skirt on a profile with wipe and lift (SKIRT_PIN): lowered and unretracted before it, wiped,
# retracted and lifted after it (Print.cpp 2869-3011, GCode.cpp 7611-7635).
expect_exit skirt-first-layer 0 -- python3 "$ROOT/tests/rust-engine/skirt_first_layer.py" "$BIN"
# A filament that does not retract at the layer change: XY first, then Z, after the timelapse block (GCode.cpp 4789-4790).
expect_exit layer-change-without-retraction 0 -- python3 "$ROOT/tests/rust-engine/layer_change_without_retraction.py" "$BIN"
# The time-lapse template's extruder ids through physical_extruder_map (GCode.cpp 4768-4769, ToolOrdering.cpp 1436-1470).
expect_exit timelapse-physical-extruder 0 -- python3 "$ROOT/tests/rust-engine/timelapse_physical_extruder.py" "$BIN"
# A prime tower without tool changes: the smooth time-lapse's tower, visited on every layer before the object (Print.cpp 3655-3669, GCode.cpp 5698-5726).
expect_exit tower-without-tool-change 0 -- python3 "$ROOT/tests/rust-engine/tower_without_tool_change.py" "$BIN"
expect_exit raft-own-layer-heights 0 -- python3 "$ROOT/tests/rust-engine/raft_own_layer_heights.py" "$BIN"
# An object on a raft: laid above the raft and numbered after its layers (PrintObjectSlice.cpp 37-60), raft and supports below it.
expect_exit raft-live-slice 0 -- python3 "$ROOT/tests/rust-engine/raft_live_slice.py" "$BIN"
# The tree styles' first layer: the concentric filler's loops step by a truncated min_spacing (FillConcentric.cpp 22),
# the export chains the support from m_last_pos twice (GCode.cpp 5908 / 6286); a cooldown loop stays out of the slowdown.
expect_exit tree-first-layer-paths 0 -- python3 "$ROOT/tests/rust-engine/tree_first_layer_paths.py" "$BIN"
# The pillar without supports per sparse infill pattern: the anchors of the internal bridge are the region's own filler's.
expect_exit tee-infill-patterns 0 -- python3 "$ROOT/tests/rust-engine/tee_infill_patterns.py" "$BIN"
# The skirt around two model files sliced together (Print.cpp 2893-2918: each object's points moved by its instance's shift).
expect_exit skirt-several-objects 0 -- python3 "$ROOT/tests/rust-engine/skirt_several_objects.py" "$BIN"
# Several model files with --slice 1: arranged, sliced together, labelled; slicer_cli's G-code byte for byte.
expect_exit several-model-files 0 -- python3 "$ROOT/tests/rust-engine/several_model_files.py" "$BIN"
# Two cubes with the sparse infill on filament 2 and a prime tower: extruder-outer, instance-inner (GCode.cpp 5698-6010).
expect_exit several-objects-tool-loop 0 -- python3 "$ROOT/tests/rust-engine/several_objects_tool_loop.py" "$BIN"
# Supports with the base on filament 1 and the interface on filament 2 (ToolOrdering.cpp 1112-1194, GCode.cpp 5895-5912).
expect_exit support-filament-passes 0 -- python3 "$ROOT/tests/rust-engine/support_filament_passes.py" "$BIN"
# An H2D tee without a prime tower: a change to the other nozzle flushes from what that nozzle holds (GCode.cpp 8754-8776).
expect_exit set-extruder-branches 0 -- python3 "$ROOT/tests/rust-engine/set_extruder_branches.py" "$BIN"
# Two tees with supports on two filaments, with and without the tower: each instance's supports in the support and
# interface passes, support layers of their own for both objects (ToolOrdering.cpp 305-347, GCode.cpp 5262-5300).
expect_exit several-objects-supports 0 -- python3 "$ROOT/tests/rust-engine/several_objects_supports.py" "$BIN"
# Two and three cubes printed by object: one object after the other, the move between them written straight to the
# file and the cooling buffer reset (GCode.cpp 3366-3477, 2503-2521).
expect_exit by-object-export 0 -- python3 "$ROOT/tests/rust-engine/by_object_export.py" "$BIN"

# Two model files with supports: the arrangement widens each item by its supports (ModelArrange.cpp 158-181) and the
# slice takes the tower position the arrangement clamped (main.cpp 4621-4636).
expect_exit arrange-support-brim-width 0 -- python3 "$ROOT/tests/rust-engine/arrange_support_brim_width.py" "$BIN"

# A 3MF project of several objects (model parts): one PrintObject per build item, slicer_cli's G-code byte for byte (#55).
expect_exit threemf-several-objects 0 -- python3 "$ROOT/tests/rust-engine/threemf_several_objects.py" "$BIN"

# An object of several regions (a modifier part): an island's walls of every region, then its infill of every region
# (GCode.cpp 5973-6000).
expect_exit island-walls-before-infill 0 -- python3 "$ROOT/tests/rust-engine/island_walls_before_infill.py" "$BIN"

# Two objects whose regions print on other filaments share the tool loop and the prime tower (ToolOrdering.cpp
# 939-1017, GCode.cpp 5479-5537); the project is taken with THREEMF_OBJECT_FILAMENT (faithful since R1045).
expect_exit several-objects-region-filaments 0 -- python3 "$ROOT/tests/rust-engine/several_objects_region_filaments.py" "$BIN"

# A prime tower turned by wipe_tower_rotation_angle: the results, the tower's G-code, the template's box and the travel
# around the box are turned as WipeTowerIntegration::append_tcr turns them (GCode.cpp 759-782, 997-998, 1206-1229).
expect_exit wipe-tower-rotation 0 -- python3 "$ROOT/tests/rust-engine/wipe_tower_rotation.py" "$BIN"

# A model file's prime tower is put inside the plate while the plate's scope holds no object yet: it is sized for two
# filaments and no height, and a tower that moved is reported (src/cli_load_slice_inputs.cpp 137-183, 1399-1418,
# src/cli_plate_scope.cpp 7-30).
expect_exit model-files-tower-scope 0 -- python3 "$ROOT/tests/rust-engine/model_files_tower_scope.py" "$BIN"

# An object with a modifier part: every volume is sliced in the object's own frame, `trafo_centered()` (PrintApply.cpp
# 151-152, PrintObject.cpp 88).
expect_exit plan-object-frame 0 -- python3 "$ROOT/tests/rust-engine/plan_object_frame.py" "$BIN"

# Two objects whose toolpaths meet (two cubes on rafts, 2 mm apart): Print::process finds the conflict as the pin does
# (Print.cpp 2803-2830, ConflictChecker.cpp 223-287); the slice mode's refusal (main.cpp 12177-12187) is kept OPEN.
expect_exit gcode-path-conflicts 0 -- python3 "$ROOT/tests/rust-engine/gcode_path_conflicts.py" "$BIN"
expect_exit step-events 0 -- python3 "$ROOT/tests/rust-engine/step_events.py" "$BIN"

# Several model files where each engine's own Arrange.cpp and libnest2d put them.
expect_exit model-files-arranged 0 -- python3 "$ROOT/tests/rust-engine/model_files_arranged.py" "$BIN"

# A Print without objects (a build whose only item is unprintable, with THREEMF_UNPRINTABLE_ITEMS=0 keeping the live
# object): no brim (Print.cpp 2753, has_brim() over no objects) and no skirt (Print.cpp 2928-2930).
expect_exit empty-print 0 -- python3 "$ROOT/tests/rust-engine/empty_print.py" "$BIN"

# A prime tower meeting an object at other layer heights: the conflict's height is the bottom Z of the first layer whose
# lines meet (Print.cpp 5855-5888, ConflictChecker.cpp 111-131, 248-262), as the toolpath_conflict event reports it.
expect_exit wipe-tower-conflict-heights 0 -- python3 "$ROOT/tests/rust-engine/wipe_tower_conflict_heights.py" "$BIN"

# Two painted objects printed by object: each object's own ToolOrdering from its painted regions (ByObjectPrintData.cpp
# 86-208, ToolOrdering.cpp 501-553), one extruder's pass after the other with the labels around each (GCode.cpp
# 5698-6010), and the processor's M73 E countdown of the tool changes (GCodeProcessor.cpp 601, 1119).
expect_exit by-object-painted 0 -- python3 "$ROOT/tests/rust-engine/by_object_painted.py" "$BIN"

# A print by object whose objects stand too close: Print::validate's sequential_print_clearance_valid (Print.cpp
# 1435-1440, 777-1122) refuses the plate as slicer_cli does.
expect_exit sequential-clearance 0 -- python3 "$ROOT/tests/rust-engine/sequential_clearance.py" "$BIN"

# `--no-check` as slicer_cli takes it: Print::set_no_check_flag skips the support necessity check and its status line
# (main.cpp 11888-11894, PrintObject.cpp 1335); the refusal of a value it does not take.
expect_exit no-check-flag 0 -- python3 "$ROOT/tests/rust-engine/no_check_flag.py" "$BIN"

# Three unpainted cubes of a 3MF with inline meshes, by object: one ModelObject per build item (bbs_3mf.cpp 4696-4735),
# refused by the sequential clearance check with slicer_cli's clearance_violation and validation_error events.
expect_exit threemf-inline-objects 0 -- python3 "$ROOT/tests/rust-engine/threemf_inline_objects.py" "$BIN"

# Three model files by object to -o, placed side by side without an arrangement: refused by the sequential clearance
# check (Print.cpp 1435-1440) with slicer_cli's clearance_violation and validation_error events; the check reads the
# volumes' convex hulls (Model.hpp 1257-1272), which the Model of several files now carries.
expect_exit several-files-clearance 0 -- python3 "$ROOT/tests/rust-engine/several_files_clearance.py" "$BIN"

# R1054 CLI_ARRANGE_FAILED_REFUSAL: twelve cubes by object with --slice 1 do not all land on the bed; the plate is
# refused as slicer_cli refuses it (main.cpp 4731-4759, 11339-11343): the plate_error event ArrangeFailed, the
# outcome's string on stderr and in result.json, exit status 235. R1055 CLI_OBJECT_LARGER_THAN_BED_REFUSAL: a cube
# with a box larger than the bed, wider and then taller, is refused before the arrangement (main.cpp 4481-4511):
# the plate_error event ObjectLargerThanBed, exit status 206.
expect_exit arrange-does-not-fit 0 -- python3 "$ROOT/tests/rust-engine/arrange_does_not_fit.py" "$BIN"

# R1055 CLI_ONE_MODEL_FILE_NOT_ARRANGED: one model file with --slice 1 is not arranged (main.cpp 11205-11209:
# only more than one printable instance is); no arranged event, and result.json's object entry carries the box of
# the placement on load, every digit as slicer_cli's.
expect_exit one-model-file-not-arranged 0 -- python3 "$ROOT/tests/rust-engine/one_model_file_not_arranged.py" "$BIN"

# The seam placer's visibility search radius in double (SeamPlacer.cpp 624, PI is libslic3r.h's double): the tee at
# layer height 0.12 with aligned seams, without and with a prime tower.
expect_exit seam-search-radius 0 -- python3 "$ROOT/tests/rust-engine/seam_search_radius.py" "$BIN"

# The start G-code's first-layer box from the instances' bounding boxes in doubles (GCode.cpp 1965-1984, Print.cpp
# 5836-5838): the tee with the prime tower at 130/118, its bed-mesh width as slicer_cli prints it.
expect_exit first-layer-print-box 0 -- python3 "$ROOT/tests/rust-engine/first_layer_print_box.py" "$BIN"

# The candidates' visibility only for aligned and nearest seams (SeamPlacer.cpp 1505-1519): a rear seam on the tee.
expect_exit seam-visibility-rear 0 -- python3 "$ROOT/tests/rust-engine/seam_visibility_rear.py" "$BIN"

# ipAlignedRectilinear keeps its filler class, the same line direction on every layer (FillRectilinear.hpp 36-44).
expect_exit fill-aligned-rectilinear 0 -- python3 "$ROOT/tests/rust-engine/fill_aligned_rectilinear.py" "$BIN"

# The anchors of a concentric and a line sparse infill are their own fillers' (Fill.cpp 869-978), as a floating shell reads them.
expect_exit fill-anchor-patterns 0 -- python3 "$ROOT/tests/rust-engine/fill_anchor_patterns.py" "$BIN"

# A plane path sparse infill (octagram spiral) laid by FillPlanePath (FillBase.cpp 99-113, FillPlanePath.cpp 69-157).
expect_exit fill-plane-path 0 -- python3 "$ROOT/tests/rust-engine/fill_plane_path.py" "$BIN"

# The regular travel acceleration before an unlift (GCodeWriter.cpp 851-860, 765-780): the tee with one wall.
expect_exit unlift-travel-acceleration 0 -- python3 "$ROOT/tests/rust-engine/unlift_travel_acceleration.py" "$BIN"

# The XY contour and hole size compensation of every layer (PrintObjectSlice.cpp 2272-2383, 2415-2447): the tee,
# the Benchy and a cube with a modifier part, with and without the Elephant foot.
expect_exit xy-contour-hole-compensation 0 -- python3 "$ROOT/tests/rust-engine/xy_contour_hole_compensation.py" "$BIN"

# Sparse infill combined over several layers (PrintObject.cpp 5724-5832, infill_combination): the tee and a cube with
# a modifier part.
expect_exit infill-combination 0 -- python3 "$ROOT/tests/rust-engine/infill_combination.py" "$BIN"

# The first layer's ironing does not touch the bed (GCode.hpp 716-718 path_touches_bed): its own speed and the
# default acceleration.
expect_exit first-layer-ironing 0 -- python3 "$ROOT/tests/rust-engine/first_layer_ironing.py" "$BIN"

# reduce_crossing_wall on the live travels (GCode.cpp 8198-8340 travel_to, AvoidCrossingPerimeters.cpp 1366-1448): the
# detours, the wipe the planner drops, the detour limit, the skirt's and the brim's external boundaries.
expect_exit avoid-crossing-perimeters 0 -- python3 "$ROOT/tests/rust-engine/avoid_crossing_perimeters.py" "$BIN"

# is_infill_first on the live export (GCode.cpp 5946-5998): off the first layer an island's infill before its walls,
# also with reduce_crossing_wall, supports, a skirt and a brim.
expect_exit infill-first 0 -- python3 "$ROOT/tests/rust-engine/infill_first.py" "$BIN"

# `--slice N --outputdir DIR` on a project of two plates, as saved and with today's presets: plate N alone, every plate
# from one load of the file with `--slice 0`, a plate beyond the count refused (cli_slice_run.cpp 388-470), and the
# warning of an object that needs supports with its layers (PrintObject.cpp 1335-1356, cli_plate_report.cpp 215-255);
# slicer_cli's G-code byte for byte and its result.json.
expect_exit project-slice-plates 0 -- python3 "$ROOT/tests/rust-engine/project_slice_plates.py" "$BIN"

# A project whose filament preset is saved in the file and shipped by no program: loaded over the presets, the
# run's configuration is the presets' (cli_load_project_archive.cpp 373) and the settings block has none of the bed
# temperatures the command line lays under a file's settings (cli_filament_config.cpp 281-290); slicer_cli's G-code
# byte for byte in both ways of loading.
expect_exit project-preset-saved-in-file 0 -- python3 "$ROOT/tests/rust-engine/project_preset_saved_in_file.py" "$BIN"
# A project's own filament colours and lists, and the settings the presets replaced narrowed to the variants printed.
expect_exit project-settings-of-file 0 -- python3 "$ROOT/tests/rust-engine/project_settings_of_file.py" "$BIN"
# Projects at the edge of what prints: a gap between two layers, the printer's silent mode, an object of three copies and
# one too flat to print; slicer_cli's G-code byte for byte, its events in their order and result.json's outcome.
expect_exit project-edge-cases 0 -- python3 "$ROOT/tests/rust-engine/project_edge_cases.py" "$BIN"
# A model file on a printer with two nozzles: each type of nozzle, and result.json's nozzle of each filament.
expect_exit nozzle-types-of-model-file 0 -- python3 "$ROOT/tests/rust-engine/nozzle_types_of_model_file.py" "$BIN"

# A model file through the port of the GCode class and through the first exporter (MODEL_FILES_GCODE_CLASS=0):
# supports with reduce_crossing_wall (a support layer has no slices, AvoidCrossingPerimeters.cpp 1111-1130), a raft
# (the fill's layer number leaves the raft out, Fill.cpp 701, 914) and a turned prime tower (the wipe path appended
# as a range, GCode.cpp 478-481, Polyline.hpp 89-96); slicer_cli's G-code byte for byte on both routes.
expect_exit model-files-gcode-class 0 -- python3 "$ROOT/tests/rust-engine/model_files_gcode_class.py" "$BIN"

# Projects of Snapmaker Orca through --engine snapmaker, which is not switched on yet (the test states
# UNFINISHED_ENGINE=1): several parts, settings the maker changed, two plates, a newer file and an unknown printer;
# slicer_cli-snapmaker's exit status, G-code byte for byte, error lines and events. For the engine of 2.4.3 alone.
if [ "${PIN_E8F1AA0:-1}" != 0 ] && [ "${PIN_4E2CEC3:-1}" != 0 ]; then
expect_exit snapmaker-projects 0 -- python3 "$ROOT/tests/rust-engine/snapmaker_projects.py" "$BIN"
fi

# Pellet printers of OrcaSlicer through --engine orca, which is not switched on yet either: the flow ramps, the heating zones,
# the cooling and the adaptive layers of libslic3r/orcaslicer-pellet.
expect_exit pellet-printers 0 -- python3 "$ROOT/tests/rust-engine/pellet_printers.py" "$BIN"
# The nozzle of each filament chosen layer by layer (--enable-filament-dynamic-map=1), on a printer with a rack of nozzles.
expect_exit nozzles-of-each-layer 0 -- python3 "$ROOT/tests/rust-engine/nozzles_of_each_layer.py" "$BIN"

# The print settings as flags: numbers, percentages, lists, names, yes-or-no settings, and what is refused; slicer_cli's
# exit status, G-code byte for byte, error lines and events. Recorded for the engine of 7aff212 alone.
if [ "${PIN_7AFF212_VERSION:-1}" != 0 ]; then
expect_exit setting-flags 0 -- python3 "$ROOT/tests/rust-engine/setting_flags.py" "$BIN"
# What a plate whose prime tower has no room says, on the three engines.
expect_exit prime-tower-misfit 0 -- python3 "$ROOT/tests/rust-engine/prime_tower_misfit.py" "$BIN"
# Where the settings of a run come from: presets by name, a person's own, settings files, a project moved to another printer,
# the filaments of the objects, percent line widths and the downward check, on the three engines.
expect_exit settings-files-and-presets 0 -- python3 "$ROOT/tests/rust-engine/settings_files_and_presets.py" "$BIN"
fi

# What the program lists, how it helps and what it refuses, for each engine, against its C++ program.
if [ "${PIN_7AFF212_VERSION:-1}" != 0 ]; then
expect_exit run-limits 0 -- python3 "$ROOT/tests/rust-engine/run_limits.py" "$BIN"
expect_exit command-line 0 -- python3 "$ROOT/tests/rust-engine/command_line.py" "$BIN"
fi
# What a run writes beside its G-code: the exported project member by member with its plate pictures, the object STL files, the
# slicing data and the statistics, for each engine, against its C++ program.
if [ "${PIN_7AFF212_VERSION:-1}" != 0 ]; then
expect_exit run-outputs 0 -- python3 "$ROOT/tests/rust-engine/run_outputs.py" "$BIN"
fi
if [ "${PIN_7AFF212_VERSION:-1}" != 0 ]; then
# The transforms, the arrangement, the assemble list, the calibrations and the layout commands, as the C++ programs do them.
expect_exit model-steps 0 -- python3 "$ROOT/tests/rust-engine/model_steps.py" "$BIN"
# Several objects at a time, copied, turned and arranged, that once gave other answers than the C++ programs.
expect_exit model-scenes 0 -- python3 "$ROOT/tests/rust-engine/model_scenes.py" "$BIN"
fi

# Small models with the settings that once gave other G-code than the C++ programs.
expect_exit model-settings 0 -- python3 "$ROOT/tests/rust-engine/model_settings.py" "$BIN"
# Run files (--config run.json): the same runs as the command line that says the same, and what is refused.
expect_exit run-config 0 -- python3 "$ROOT/tests/rust-engine/run_config.py" "$BIN"

echo "Results: $PASS passed, $FAIL failed"
[ "$FAIL" -eq 0 ]
