#!/usr/bin/env bash
# What a run reads from its input, and what it reports about it.
#
# On each packaged engine this test requires that:
#   - a 3MF whose settings file names no printer (OrcaSlicer saves its sample
#     models that way) is sliced with the presets the run names, in every
#     filament its parts use, and never on engine defaults;
#   - a Bambu Studio project, which states filament_notes as one value, loads
#     over its presets on OrcaSlicer and Snapmaker Orca like any other project;
#   - a model the run scales to a normal size is not called "very small", and
#     one it does not scale still is;
#   - the result gives the time of each feature on every engine.
# Usage: tests/test-project-inputs.sh /path/to/slicer_cli[.exe] [/path/to/slicer_cli-orcaslicer[.exe] [/path/to/slicer_cli-snapmaker[.exe]]]
set -euo pipefail

B="${1:?usage: $0 /path/to/slicer_cli [/path/to/slicer_cli-orcaslicer [/path/to/slicer_cli-snapmaker]]}"
O="${2:-}"
S="${3:-}"
abs() { echo "$(cd "$(dirname "$1")" && pwd -P)/$(basename "$1")"; }
B="$(abs "$B")"; [ -z "$O" ] || O="$(abs "$O")"; [ -z "$S" ] || S="$(abs "$S")"
WORKDIR="$(mktemp -d)"
# KEEP_WORKDIR=1 leaves the run's files in place, to read after a failure.
[ -n "${KEEP_WORKDIR:-}" ] && echo "work directory: $WORKDIR" || trap 'rm -rf "$WORKDIR"' EXIT
cd "$WORKDIR"

FAILS=0
fail() { echo "FAIL: $*"; FAILS=$((FAILS + 1)); [ "${E2E_CONTINUE:-0}" = "1" ] || exit 1; }
pass() { echo "PASS: $*"; }
run() {
    local name=$1; shift
    mkdir -p "$name"
    set +e
    "$@" --slice 1 --outputdir "$name/out" > "$name/stdout" 2> "$name/stderr"
    echo $? > "$name/rc"
    set -e
}
show() { tail -n 12 "$1/stderr"; grep '^\[\[SLICER_EVENT\]\]' "$1/stdout" | grep -v -e engine_log -e '"progress"' | tail -n 6 || true; }

# check NAME 'python expression over r (result.json), plate (its first plate), g (G-code settings), tags (event tags)'
cat > check.py <<'PYEOF'
import json, os, re, sys
name, expr = sys.argv[1], sys.argv[2]
r = {}
if os.path.exists(name + "/out/result.json"):
    r = json.load(open(name + "/out/result.json", encoding="utf-8"))
plate = (r.get("sliced_plates") or [{}])[0]
g = {}
path = name + "/out/plate_1.gcode"
if os.path.exists(path):
    for line in open(path, encoding="utf-8", errors="replace"):
        m = re.match(r"^; ([a-z0-9_]+) = (.*)$", line.rstrip("\r\n"))
        if m:
            g[m.group(1)] = m.group(2).strip()
tags = set()
prefix = "[[SLICER_EVENT]] "
for line in open(name + "/stdout", encoding="utf-8", errors="replace"):
    if line.startswith(prefix):
        e = json.loads(line[len(prefix):])
        tags.add(e.get("tag")); tags.add("event:" + str(e.get("event")))
rc = r.get("return_code")
used = sorted(f.get("id") for f in plate.get("filaments") or [])
times = plate.get("feature_type_times") or {}
if not eval(expr):
    print("  %s: not true: %s" % (name, expr))
    print("  rc=%r error=%r used=%r" % (rc, (r.get("error_string") or "")[:200], used))
    print("  tags=%s" % sorted(t for t in tags if t and not t.startswith("event:")))
    sys.exit(1)
PYEOF
check() { python3 check.py "$1" "$2" || { show "$1"; fail "$3"; }; }
with_presets='rc == 0 and "event:preset_resolution_failed" not in tags and g.get("printer_settings_id", "") not in ("", "\"\"")'

python3 - <<'PYEOF'
def box(path, s, h):
    v = [(x, y, z) for z in (0, h) for y in (0, s) for x in (0, s)]
    f = [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]
    with open(path, "w") as o:
        o.write("solid t\n")
        for a, b, c in f:
            o.write("facet normal 0 0 0\nouter loop\n")
            for i in (a, b, c): o.write("vertex %g %g %g\n" % v[i])
            o.write("endloop\nendfacet\n")
        o.write("endsolid t\n")
box("cube.stl", 20, 20)
box("meters.stl", 0.02, 0.02)   # the same cube, saved in meters
PYEOF

X1C="Bambu Lab X1 Carbon 0.4 nozzle"
X1C_FIL="Bambu PLA Basic @BBL X1C"
U1="Snapmaker U1 (0.4 nozzle)"
U1_FIL="Snapmaker PLA Basic @U1"

# --- the projects: two filaments, the sparse infill in filament 2 -----------
# Made by the BambuStudio engine, so filament_notes is one value, as Bambu
# Studio saves it.
run make "$B" cube.stl --printer-preset "$X1C" --filament-preset "$X1C_FIL" --filament-preset "$X1C_FIL" --export-3mf two.3mf
[ "$(cat make/rc)" = 0 ] || { show make; fail "the two-filament project was not made"; }
python3 - <<'PYEOF'
import copy, json, zipfile
notes = None
with zipfile.ZipFile("make/out/two.3mf") as zin, zipfile.ZipFile("project.3mf", "w", zipfile.ZIP_DEFLATED) as zp, \
     zipfile.ZipFile("no-settings.3mf", "w", zipfile.ZIP_DEFLATED) as zn:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/slice_info.config":
            continue
        project, bare = data, data
        if item.filename == "Metadata/project_settings.config":
            d = json.loads(data)
            notes = d.get("filament_notes")
            d.update({"sparse_infill_filament": "2", "filament_colour": ["#FF0000", "#0000FF"]})
            diff = list(d.get("different_settings_to_system") or [""])
            diff[0] = "sparse_infill_filament"
            d["different_settings_to_system"] = diff
            project = json.dumps(d, indent=4).encode("utf-8")
            # The settings file OrcaSlicer's sample models carry: an empty object.
            bare = b"{}"
        if item.filename == "Metadata/model_settings.config":
            # In the file with no settings, the object's part prints in filament 2.
            text = data.decode("utf-8")
            assert '<metadata key="extruder" value="1"/>' in text, "the made project has no extruder line to change"
            bare = text.replace('<metadata key="extruder" value="1"/>', '<metadata key="extruder" value="2"/>').encode("utf-8")
        # One entry record per archive: writing changes it.
        zp.writestr(copy.copy(item), project)
        zn.writestr(copy.copy(item), bare)
assert isinstance(notes, str), "the BambuStudio engine no longer saves filament_notes as one value: %r" % (notes,)
PYEOF

# --- 1. a 3MF whose settings file names no printer -------------------------
no_settings_case() {   # NAME BINARY PRINTER FILAMENT
    local e=$1 bin=$2 printer=$3 filament=$4
    run $e-nosettings "$bin" no-settings.3mf --printer-preset "$printer" --filament-preset "$filament" --filament-preset "$filament"
    check $e-nosettings "$with_presets" "$e: a 3MF with an empty settings file was not sliced with the named presets"
    check $e-nosettings 'used == [2] or used == [1, 2]' "$e: a 3MF with an empty settings file lost its part's filament"
    check $e-nosettings 'g.get("filament_settings_id", "").count("'"$filament"'") == 2' "$e: the two named filaments are not the run's filaments"
    pass "$e slices a 3MF with an empty settings file with the named presets"
}
no_settings_case bambu "$B" "$X1C" "$X1C_FIL"
[ -z "$O" ] || no_settings_case orca "$O" "$X1C" "$X1C_FIL"
[ -z "$S" ] || no_settings_case snapmaker "$S" "$U1" "$U1_FIL"

# --- 2. a Bambu Studio project on the other engines -------------------------
notes_case() {   # NAME BINARY FILAMENTS-USED
    local e=$1 bin=$2
    run $e-notes "$bin" project.3mf
    check $e-notes 'rc == 0 and "ProjectRebasedOnSystemPresets" in tags and "ProjectPresetRebaseSkipped" not in tags' \
        "$e: a Bambu Studio project did not load over its presets"
    check $e-notes '"FilamentSettingReadPerFilament" in tags' "$e: did not say filament_notes was read once per filament"
    check $e-notes "$3" "$e: a Bambu Studio project lost a filament"
    pass "$e loads a Bambu Studio project over its presets"
}
# The sparse infill is in filament 2. Snapmaker Orca 2.4.1 prints an object
# whose own filament is set in that filament throughout, as its desktop does,
# so only filament 1 is used there.
[ -z "$O" ] || notes_case orca "$O" 'used == [1, 2]'
[ -z "$S" ] || notes_case snapmaker "$S" '1 in used'


# --- 3. the unit warning looks at the size the run slices -------------------
units_case() {   # NAME BINARY PRINTER
    local e=$1 bin=$2 printer=$3
    run $e-scaled "$bin" meters.stl --printer-preset "$printer" --scale 1000
    check $e-scaled 'rc == 0 and "ModelUnitsLookWrong" not in tags' "$e: a model scaled to 20 mm was still called very small"
    run $e-unscaled "$bin" meters.stl --printer-preset "$printer"
    check $e-unscaled '"ModelUnitsLookWrong" in tags' "$e: a model in meters was not called very small"
    run $e-converted "$bin" meters.stl --printer-preset "$printer" --convert-unit
    check $e-converted 'rc == 0 and "ModelUnitsLookWrong" not in tags' "$e: --convert-unit did not slice the model in meters"
    pass "$e warns about units only for the size it slices"
}
units_case bambu "$B" "$X1C"
[ -z "$O" ] || units_case orca "$O" "$X1C"
[ -z "$S" ] || units_case snapmaker "$S" "$U1"

# --- 4. the time of each feature --------------------------------------------
times_case() {   # NAME BINARY PRINTER
    local e=$1 bin=$2 printer=$3
    run $e-times "$bin" cube.stl --printer-preset "$printer"
    check $e-times 'rc == 0 and {"Outer wall", "Inner wall", "Sparse infill"} <= set(times) and all(t > 0 for t in times.values())' \
        "$e: the result has no time for each feature"
    check $e-times 'max(times.values()) < plate["total_predication"]' "$e: one feature takes longer than the whole print"
    pass "$e gives the time of each feature"
}
times_case bambu "$B" "$X1C"
[ -z "$O" ] || times_case orca "$O" "$X1C"
[ -z "$S" ] || times_case snapmaker "$S" "$U1"

[ "$FAILS" = 0 ] || { echo "$FAILS check(s) failed"; exit 1; }
echo "PASS: project inputs"
