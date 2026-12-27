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
#   - the result gives the time of each feature on every engine;
#   - a plate with more filaments than the printer has toolheads is refused,
#     and a job with more filaments than toolheads says so;
#   - a plate that purges a third of its filament or time says so, with numbers;
#   - a G-code warning is a sentence with its values, never the bare key, and
#     the timelapse note is a tip on a run that did not ask for timelapse;
#   - the G-code header's bed temperature is the plate's in use;
#   - --engine-info states each object's size, triangles, bodies and whether
#     it is a closed solid, and the slice says when a file holds several bodies;
#   - triangles the load took out of an STL are counted, and a mesh with open
#     edges is not called closed, whatever its file type;
#   - a PrusaSlicer project keeps each part's filament, and a part in a
#     filament the run did not name gets that filament;
#   - colours on single triangles, which no command line imports, are named;
#   - the "needs support" warning states the layers and heights without support;
#   - the two Orca engines, which do not check that tree supports reach every
#     overhang, say so once on a plate that has overhangs to support;
#   - the result states the start routine's time on its own;
#   - OrcaSlicer's mixed-temperature refusal names the filaments and the flag;
#   - --convert-unit says when it converted nothing;
#   - an exported project keeps the plate pictures that still show its plates,
#     and gets the official command line's pictures where it has none (a
#     painted part's too);
#   - each plate's picture, and each plate's G-code thumbnail, shows that
#     plate's objects.
# Usage: tests/test-project-inputs.sh /path/to/slicer_cli[.exe] [/path/to/slicer_cli-orcaslicer[.exe] [/path/to/slicer_cli-snapmaker[.exe]]]
set -euo pipefail
# Python prints file and object names as UTF-8 on every system (Windows defaults to cp1252).
export PYTHONIOENCODING=utf-8 PYTHONUTF8=1

B="${1:?usage: $0 /path/to/slicer_cli [/path/to/slicer_cli-orcaslicer [/path/to/slicer_cli-snapmaker]]}"
O="${2:-}"
S="${3:-}"
abs() { echo "$(cd "$(dirname "$1")" && pwd -P)/$(basename "$1")"; }
FIXTURES="$(cd "$(dirname "$0")" && pwd -P)/fixtures"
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
        m = re.match(r"^; ([a-z0-9_]+) = (.*)$", line.rstrip("\r\n")) or re.match(r"^; (total filament [a-z]+ \[[a-z^0-9]+\]) : (.*)$", line.rstrip("\r\n"))
        if m:
            g[m.group(1)] = m.group(2).strip()
tags, msg, level, events = set(), {}, {}, []
prefix = "[[SLICER_EVENT]] "
for line in open(name + "/stdout", encoding="utf-8", errors="replace"):
    if line.startswith(prefix):
        e = json.loads(line[len(prefix):])
        events.append(e)
        tags.add(e.get("tag")); tags.add("event:" + str(e.get("event")))
        msg[e.get("tag")] = str(e.get("message") or ""); level[e.get("tag")] = e.get("level")
info = {}
if os.path.exists(name + "/info.json"):
    info = json.load(open(name + "/info.json", encoding="utf-8"))
models = info.get("models") or [{}]
warnings = plate.get("warnings") or []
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
info() {   # info NAME BINARY FILE: --engine-info of the file
    mkdir -p "$1"; : > "$1/stdout"; : > "$1/stderr"
    "$2" --engine-info "$3" > "$1/info.json" 2> "$1/stderr" || true
}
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
# Two cubes 10 mm apart in one file: two bodies, one object.
import io
def facets(s, h, ox):
    b = io.StringIO()
    v = [(x + ox, y, z) for z in (0, h) for y in (0, s) for x in (0, s)]
    for a, c, d in [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]:
        b.write("facet normal 0 0 0\nouter loop\n")
        for i in (a, c, d): b.write("vertex %g %g %g\n" % v[i])
        b.write("endloop\nendfacet\n")
    return b.getvalue()
open("bodies.stl", "w").write("solid t\n" + facets(20, 20, 0) + facets(20, 20, 30) + "endsolid t\n")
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
    # One filament named for a model whose part is in filament 2: the run gets
    # a second filament, a copy of the first with its own colour, as the apps
    # give a loaded model the filaments it uses (add_missing_filaments,
    # Plater.cpp 11697-11720 at 56a57d0; 9373-9392 at f92a7c0).
    run $e-nosettings-one "$bin" no-settings.3mf --printer-preset "$printer" --filament-preset "$filament"
    check $e-nosettings-one 'rc == 0 and "FilamentsAddedForModel" in tags and "PlateFilamentNotDefined" not in tags and (used == [2] or used == [1, 2])' \
        "$e: a part in a filament the run did not name was not given its filament"
    check $e-nosettings-one 'g.get("filament_settings_id", "").count("'"$filament"'") == 2 and len(set(g.get("filament_colour", "").split(";"))) == 2' \
        "$e: the added filament is not a copy of the named one with its own colour"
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
# The sparse infill is in filament 2 and the object's own filament is 1.
# BambuStudio and OrcaSlicer 2.5 print the infill in filament 2. Snapmaker
# Orca 2.4.1 gives an object's own filament to its walls and infill
# (PrintObject.cpp 3238-3247 at bac6fd5), so it uses filament 1 only.
[ -z "$O" ] || notes_case orca "$O" 'used == [1, 2]'
[ -z "$S" ] || notes_case snapmaker "$S" 'used == [1]'

# --replace-filament also reaches the model files given after a project.
appended_case() {   # NAME BINARY
    local e=$1 bin=$2
    run $e-appended "$bin" make/out/two.3mf cube.stl --replace-filament 1:2
    check $e-appended 'rc == 0 and used == [2] and "FilamentReplaced" in tags' \
        "$e: --replace-filament 1:2 left a model file given after the project in filament 1"
    pass "$e replaces the filament of a model file given after a project"
}
appended_case bambu "$B"
[ -z "$O" ] || appended_case orca "$O"
[ -z "$S" ] || appended_case snapmaker "$S"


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
    # Travel is also inside the features it happens in, so it is left out of the sum.
    check $e-times 'sum(t for k, t in times.items() if k != "Travel") <= plate["total_predication"] * 1.01' \
        "$e: the feature times add up to more than the print time"
    pass "$e gives the time of each feature"
}
times_case bambu "$B" "$X1C"
[ -z "$O" ] || times_case orca "$O" "$X1C"
[ -z "$S" ] || times_case snapmaker "$S" "$U1"

# --- 5. one filament per toolhead (the Snapmaker U1 has four) ---------------
toolheads_case() {   # BINARY
    local bin=$1 i u5=() u4=()
    for i in 1 2 3 4 5; do cp cube.stl c$i.stl; u5+=(--filament-preset "$U1_FIL"); done
    u4=("${u5[@]:0:8}")
    run u1-five "$bin" c1.stl c2.stl c3.stl c4.stl c5.stl --printer-preset "$U1" "${u5[@]}" --arrange 1 --export-3mf five.3mf
    [ "$(cat u1-five/rc)" = 0 ] || { show u1-five; fail "snapmaker: the five-object project was not made"; return; }
    python3 - <<'PYEOF'
import copy, re, zipfile
def write(name, filaments):
    it = iter(filaments)
    with zipfile.ZipFile("u1-five/out/five.3mf") as zin, zipfile.ZipFile(name, "w", zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename in ("Metadata/slice_info.config", "Metadata/plate_1.gcode", "Metadata/plate_1.gcode.md5"):
                continue
            if item.filename == "Metadata/model_settings.config":
                text, n = re.subn(r'key="extruder" value="\d+"', lambda m: 'key="extruder" value="%d"' % next(it), data.decode("utf-8"))
                assert n == 5, "the made project has %d extruder lines, not 5" % n
                data = text.encode("utf-8")
            zout.writestr(copy.copy(item), data)
write("five-used.3mf", [1, 2, 3, 4, 5])   # five filaments on the plate
write("four-used.3mf", [1, 2, 3, 4, 4])   # five in the job, four on the plate
write("high-used.3mf", [5, 5, 5, 5, 5])   # one on the plate, and it is filament 5
# Four filaments on the objects, and the process prints every wall in filament 5.
import json
with zipfile.ZipFile("four-used.3mf") as zin, zipfile.ZipFile("wall-five.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/project_settings.config":
            settings = json.loads(data)
            assert "wall_filament" in settings, "the made project states no wall_filament"
            settings["wall_filament"] = "5"
            # A setting the maker changed, so it stays over the presets.
            changed = settings.get("different_settings_to_system") or [""]
            changed[0] = ";".join(k for k in changed[0].split(";") + ["wall_filament"] if k)
            settings["different_settings_to_system"] = changed
            data = json.dumps(settings, indent=4).encode("utf-8")
        zout.writestr(copy.copy(item), data)
# Four filaments on the objects, and the sparse infill in filament 5 at 0%:
# no sparse infill prints, so filament 5 prints nothing.
with zipfile.ZipFile("four-used.3mf") as zin, zipfile.ZipFile("infill-five-empty.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/project_settings.config":
            settings = json.loads(data)
            settings.update({"sparse_infill_filament": "5", "sparse_infill_density": "0%"})
            changed = settings.get("different_settings_to_system") or [""]
            changed[0] = ";".join(k for k in changed[0].split(";") + ["sparse_infill_filament", "sparse_infill_density"] if k)
            settings["different_settings_to_system"] = changed
            data = json.dumps(settings, indent=4).encode("utf-8")
        zout.writestr(copy.copy(item), data)
PYEOF
    # A feature that prints nothing takes no toolhead.
    run u1-infill-five-empty "$bin" infill-five-empty.3mf
    check u1-infill-five-empty 'rc == 0 and used == [1, 2, 3, 4]' \
        "snapmaker: a sparse infill filament at 0% density was counted as a fifth toolhead"
    run u1-five-used "$bin" five-used.3mf
    check u1-five-used 'rc not in (0, None) and "MoreFilamentsThanToolheads" in tags and "4 toolheads" in r["error_string"]' \
        "snapmaker: a U1 plate with five filaments was not refused"
    [ ! -e u1-five-used/out/plate_1.gcode ] || fail "snapmaker: a refused U1 plate left a G-code"
    # The refusal names what the caller can change, and the change works: the
    # parts of filament 5 print with filament 2, and the other four keep theirs.
    check u1-five-used '"--replace-filament 5:1 " in r["error_string"] and len([e for e in events if e.get("tag") == "MoreFilamentsThanToolheads"][0]["filaments"]) == 5' \
        "snapmaker: the five-filament refusal does not name --replace-filament and the five filaments"
    # A filament the project does not have is refused with the numbers it has.
    run u1-five-to9 "$bin" five-used.3mf --replace-filament 5:9
    check u1-five-to9 'rc not in (0, None) and "ReplaceFilamentNotDefined" in tags and "from 1 to 5" in r["error_string"]' \
        "snapmaker: --replace-filament onto a filament the project lacks was not refused with the filaments it has"
    # A filament the supports still use keeps the plate at five, and the
    # refusal says which setting changes that.
    run u1-five-support "$bin" five-used.3mf --replace-filament 5:2 --enable-support=1 --support-filament 5
    check u1-five-support 'rc not in (0, None) and "--support-filament" in r["error_string"] and "--replace-filament 5:" not in r["error_string"]' \
        "snapmaker: a plate kept at five filaments by its support filament does not name --support-filament"
    # The process's wall filament is 5, and every object has a filament of its
    # own. Snapmaker Orca 2.4.1 gives an object's own filament to its walls
    # and infill (PrintObject.cpp 3238-3247 at bac6fd5), so filament 5 prints
    # nothing and the plate takes four toolheads.
    run u1-wall-five "$bin" wall-five.3mf
    check u1-wall-five 'rc == 0 and used == [1, 2, 3, 4]' "snapmaker: a process wall filament no object prints with was counted as a fifth toolhead"
    run u1-wall-five-replaced "$bin" wall-five.3mf --replace-filament 5:2
    check u1-wall-five-replaced 'rc == 0 and 5 not in used and "FilamentReplaced" in tags' \
        "snapmaker: --replace-filament 5:2 left the process's wall filament in filament 5"
    run u1-five-replaced "$bin" five-used.3mf --replace-filament 5:2
    check u1-five-replaced 'rc == 0 and used == [1, 2, 3, 4] and "FilamentReplaced" in tags' \
        "snapmaker: --replace-filament 5:2 did not put a five-filament U1 plate on four toolheads"
    run u1-four-used "$bin" four-used.3mf
    check u1-four-used 'rc == 0 and used == [1, 2, 3, 4] and "MoreFilamentsThanToolheads" in tags and "5 filaments" in msg["MoreFilamentsThanToolheads"]' \
        "snapmaker: a job with five filaments and four on the plate did not slice with a warning"
    # One filament on the plate, and it is filament 5: a valid file for a U1,
    # whose firmware maps a file's tools (it knows 32) to its 4 toolheads when
    # the print starts (print_task_config.py 8-9, 40 of Snapmaker/u1-klipper at
    # 7ac453b). The run slices and says which tool the filament is.
    run u1-high-used "$bin" high-used.3mf
    check u1-high-used 'rc == 0 and used == [5] and "ToolheadMapNeeded" in tags and [e for e in events if e.get("tag") == "ToolheadMapNeeded"][0]["tools"][0]["tool"] == "T4" and [w for w in warnings if w.get("tag") == "ToolheadMapNeeded"][0]["tools"][0]["filament"] == 5' \
        "snapmaker: a U1 plate in filament 5 did not slice with its tool named"
    run u1-four "$bin" cube.stl --printer-preset "$U1" "${u4[@]}" --export-3mf four.3mf
    check u1-four 'rc == 0 and "MoreFilamentsThanToolheads" not in tags' "snapmaker: four filaments on a U1 drew the toolhead warning"
    # A mixed filament: Snapmaker Orca prints filament 5, a mix of filaments 2
    # and 4, by taking turns between the two, so the plate calls their tools
    # only (MixedFilament.cpp 866-890 at bac6fd5). It is not a fifth toolhead.
    python3 - <<'PYEOF'
import copy, json, re, zipfile
with zipfile.ZipFile("u1-four/out/four.3mf") as zin, zipfile.ZipFile("mixed.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename in ("Metadata/slice_info.config", "Metadata/plate_1.gcode", "Metadata/plate_1.gcode.md5"):
            continue
        if item.filename == "Metadata/project_settings.config":
            d = json.loads(data)
            d["filament_colour"] = ["#FFFFFF", "#000000", "#FF0000", "#00B1B7"]
            d["mixed_filament_definitions"] = "2,4,1,1,50,0,g,w,m2,z0,xa0,xb0,d0,o0,u1"
            data = json.dumps(d, indent=4).encode("utf-8")
        if item.filename == "Metadata/model_settings.config":
            text, n = re.subn(r'key="extruder" value="\d+"', 'key="extruder" value="5"', data.decode("utf-8"))
            assert n == 1, "the made project has %d extruder lines, not 1" % n
            data = text.encode("utf-8")
        zout.writestr(copy.copy(item), data)
PYEOF
    run u1-mixed "$bin" mixed.3mf
    check u1-mixed 'rc == 0 and used == [2, 4] and "MoreFilamentsThanToolheads" not in tags and "PlateFilamentNotDefined" not in tags' \
        "snapmaker: a U1 plate in a mixed filament was not sliced with the two filaments it is made of"
    pass "snapmaker checks a plate's filaments against the toolheads"
}
[ -z "$S" ] || toolheads_case "$S"
# OrcaSlicer prints a mixed slot by taking turns between the filaments it is
# made of (FilamentMixer.cpp expand_mixed_filaments at f92a7c0), so slot 3, a
# mix of filaments 1 and 2, needs the two toolheads of a two-toolhead printer
# only (PartPlate.cpp 3399-3413).
if [ -n "$O" ]; then
    run orca-idex-mixed "$O" cube.stl --printer-preset "EXO42 IDRE (0.4 nozzle)" \
        --filament-preset "Generic PLA @System" --filament-preset "Generic PLA @System" --filament-preset "Generic PLA @System" \
        --filament-is-mixed=0,0,1 --filament-mixed-components=";;1,2" --filament-mixed-sublayer-ratios=";;0.5,0.5" \
        --load-filament-ids 3 --filament-colour "#FF0000;#0000FF;#800080"
    check orca-idex-mixed 'rc == 0 and used == [1, 2] and [e for e in events if e.get("tag") == "MoreFilamentsThanToolheads"][0]["filaments_used"] == [1, 2]' \
        "orca: a plate in a mixed slot of filaments 1 and 2 was refused on a two-toolhead printer"
    pass "orca counts a mixed slot as the filaments it is made of"
fi

# --- 6. purge waste ----------------------------------------------------------
# The two-filament project changes filament on every layer of a 20 mm cube.
run bambu-purge "$B" project.3mf
check bambu-purge 'rc == 0 and "ExcessivePurgeWaste" in tags' "bambu: a plate that purges most of its filament did not say so"
check bambu-purge 'any(w["tag"] == "ExcessivePurgeWaste" and w["waste_g"] > 0 and 0.3 <= max(w["waste_share"], w["flush_time_share"]) <= 1 and w["filament_changes"] > 0 for w in warnings)' \
    "bambu: the purge warning has no numbers in the result"
check bambu-times '"ExcessivePurgeWaste" not in tags' "bambu: a one-filament plate drew the purge warning"
pass "bambu warns about purge waste, with numbers"

# --- 7. G-code warnings are sentences ----------------------------------------
sentences='all(e["message"] == e["tag"] and e["sentence"] != e["tag"] and " " in e["sentence"] for e in events if e.get("event") == "slice_warning")'
A1="Bambu Lab A1 0.4 nozzle"
run bambu-a1 "$B" cube.stl --printer-preset "$A1"
check bambu-a1 "rc == 0 and $sentences" "bambu: a G-code warning is a bare key"
check bambu-a1 'level.get("not_support_traditional_timelapse") in (None, "tip")' \
    "bambu: the timelapse note is an error on a run that did not ask for timelapse"
# --- 8. the header's bed temperature is the plate's in use (BambuStudio) ----
check bambu-a1 'g.get("curr_bed_type") == "Textured PEI Plate" and g["bed_temperature_initial_layer"] == g["textured_plate_temp_initial_layer"] and g["bed_temperature"] == g["textured_plate_temp"]' \
    "bambu: the G-code header's bed temperature is not the plate's in use"
# The header's filament volume is in cm3: grams over density.
check bambu-a1 'abs(float(g["total filament volume [cm^3]"].split(",")[0]) - plate["filaments"][0]["total_used_g"] / float(g["filament_density"].split(",")[0])) < 0.05' \
    "bambu: the header's filament volume is not in cm3"
pass "bambu words its G-code warnings and states the bed temperature in use"
if [ -n "$S" ]; then
    check snapmaker-times "rc == 0 and $sentences" "snapmaker: a G-code warning is a bare key"
    check snapmaker-times '"bed_temperature_too_high_than_filament" not in tags or any("softens at" in e["sentence"] and "The bed reaches" in e["sentence"] for e in events if e.get("tag") == "bed_temperature_too_high_than_filament")' \
        "snapmaker: the bed temperature warning does not name the two temperatures"
    pass "snapmaker words its G-code warnings"
fi
[ -z "$O" ] || { check orca-times "rc == 0 and $sentences" "orca: a G-code warning is a bare key"; pass "orca words its G-code warnings"; }

# --- 9. what --engine-info says about a model -------------------------------
info_case() {   # NAME BINARY PRINTER
    local e=$1 bin=$2 printer=$3
    info $e-info-cube "$bin" cube.stl
    check $e-info-cube 'len(models) == 1 and abs(models[0]["size_x"] - 20) < 1e-6 and abs(models[0]["size_z"] - 20) < 1e-6 and models[0]["number_of_facets"] == 12 and models[0]["manifold"] and models[0]["number_of_parts"] == 1 and abs(models[0]["volume"] - 8000) < 1 and models[0]["looks_like"] is None' \
        "$e: --engine-info does not state a cube's size, triangles and bodies"
    info $e-info-meters "$bin" meters.stl
    check $e-info-meters 'models[0]["looks_like"] == "meters"' "$e: --engine-info does not say a model looks like meters"
    info $e-info-bodies "$bin" bodies.stl
    check $e-info-bodies 'models[0]["number_of_parts"] == 2 and models[0]["number_of_facets"] == 24' "$e: --engine-info does not count a file's bodies"
    info $e-info-project "$bin" project.3mf
    check $e-info-project 'len(models) == 1 and abs(models[0]["size_x"] - 20) < 1e-6' "$e: --engine-info states no model facts for a project"
    run $e-bodies "$bin" bodies.stl --printer-preset "$printer"
    check $e-bodies 'rc == 0 and "ModelHasSeveralBodies" in tags and "2 separate bodies" in msg["ModelHasSeveralBodies"]' \
        "$e: a file with two bodies was sliced as one object without a word"
    check $e-times '"ModelHasSeveralBodies" not in tags and "MeshRepaired" not in tags and "MeshNotClosed" not in tags' \
        "$e: a clean cube drew a mesh warning"
    pass "$e states a model's facts"
}
info_case bambu "$B" "$X1C"
[ -z "$O" ] || info_case orca "$O" "$X1C"
[ -z "$S" ] || info_case snapmaker "$S" "$U1"

# --- 9b. what the load took out of a mesh, and a mesh with holes -------------
# A cube with two triangles of no area: the engines read 14 and keep 12. A cube
# without its top: 10 triangles, 4 open edges, as an OBJ and as an STL.
python3 - <<'PYEOF'
v = [(x, y, z) for z in (0, 20) for y in (0, 20) for x in (0, 20)]
f = [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]
def stl(path, faces):
    with open(path, "w") as o:
        o.write("solid t\n")
        for t in faces:
            o.write("facet normal 0 0 0\nouter loop\n" + "".join("vertex %g %g %g\n" % v[i] for i in t) + "endloop\nendfacet\n")
        o.write("endsolid t\n")
stl("extra.stl", f + [(0, 0, 1), (6, 7, 7)])
holed = f[:2] + f[4:]
stl("holed.stl", holed)
with open("holed.obj", "w") as o:
    o.write("".join("v %g %g %g\n" % p for p in v) + "".join("f %d %d %d\n" % tuple(i + 1 for i in t) for t in holed))
PYEOF
mesh_case() {   # NAME BINARY PRINTER
    local e=$1 bin=$2 printer=$3 kind
    info $e-info-extra "$bin" extra.stl
    check $e-info-extra 'models[0]["number_of_facets"] == 12 and models[0]["repaired"].get("facets_removed") == 2' \
        "$e: --engine-info does not say the load removed two of a file's triangles"
    run $e-extra "$bin" extra.stl --printer-preset "$printer"
    check $e-extra 'rc == 0 and "facets_removed 2" in msg.get("MeshRepaired", "") and "12 triangles" in msg["MeshRepaired"]' \
        "$e: triangles the load removed were not reported"
    for kind in obj stl; do
        info $e-info-holed-$kind "$bin" holed.$kind
        check $e-info-holed-$kind 'models[0]["open_edges"] == 4 and models[0]["manifold"] is False' \
            "$e: --engine-info calls a mesh with open edges closed ($kind)"
    done
    check $e-info-cube 'models[0]["repaired"] == {}' "$e: --engine-info says a clean cube was repaired"
    pass "$e states what the load took out of a mesh, and that a mesh with holes is not closed"
}
mesh_case bambu "$B" "$X1C"
# Two cubes that share one edge: closed, but four triangles meet on that edge.
# Bambu Studio's engine counts it; the Orca engines do not.
python3 - <<'PYEOF'
f = [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]
points, faces = [], []
for at in (0, 20):
    own = []
    for p in [(x + at, y + at, z) for z in (0, 20) for y in (0, 20) for x in (0, 20)]:
        if p not in points: points.append(p)
        own.append(points.index(p) + 1)
    faces += [tuple(own[i] for i in t) for t in f]
with open("edge.obj", "w") as o:
    o.write("".join("v %g %g %g\n" % p for p in points) + "".join("f %d %d %d\n" % t for t in faces))
PYEOF
run bambu-edge "$B" edge.obj --printer-preset "$X1C" --export-3mf edge.3mf
check bambu-edge 'rc == 0 and "1 edge(s) shared by more than two triangles" in msg.get("MeshNotManifold", "") and "MeshNotClosed" not in tags' \
    "bambu: a closed mesh with a non-manifold edge was called open, or not reported"
pass "bambu says what is wrong with a closed non-manifold mesh"
# A project this command line saved holds no setting the engine does not know.
run bambu-saved "$B" bambu-edge/out/edge.3mf
check bambu-saved 'rc == 0 and r["unknown_settings"] == []' "bambu: a project saved by this command line reports unknown settings"
pass "bambu knows every setting of a project it saved"
[ -z "$O" ] || mesh_case orca "$O" "$X1C"
[ -z "$S" ] || mesh_case snapmaker "$S" "$U1"

# --- 10. a PrusaSlicer project keeps each part's filament -------------------
# Two cubes in one object, the second in filament 2, written the way
# PrusaSlicer writes a project: no relationships file for the model part, its
# name in the Application metadata, the parts in Metadata/Slic3r_PE_model.config.
python3 - <<'PYEOF'
import zipfile
def cube(s, ox):
    v = [(x + ox, y, z) for z in (0, s) for y in (0, s) for x in (0, s)]
    f = [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]
    return v, f
va, fa = cube(20, 0); vb, fb = cube(20, 30)
vertices = "".join('<vertex x="%g" y="%g" z="%g"/>' % p for p in va + vb)
triangles = "".join('<triangle v1="%d" v2="%d" v3="%d"/>' % t for t in fa) + \
            "".join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(i + 8 for i in t) for t in fb)
model = ('<?xml version="1.0" encoding="UTF-8"?>\n'
         '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
         'xmlns:slic3rpe="http://schemas.slic3r.org/3mf/2017/06">\n'
         '<metadata name="slic3rpe:Version3mf">1</metadata>\n'
         '<metadata name="Application">PrusaSlicer-2.7.4</metadata>\n'
         '<resources><object id="1" type="model"><mesh><vertices>' + vertices + '</vertices><triangles>' + triangles +
         '</triangles></mesh></object></resources>\n'
         '<build><item objectid="1" transform="1 0 0 0 1 0 0 0 1 100 100 0" printable="1"/></build>\n</model>\n')
def volume(first, last, name, extruder):
    return ('  <volume firstid="%d" lastid="%d">\n'
            '   <metadata type="volume" key="name" value="%s"/>\n'
            '   <metadata type="volume" key="volume_type" value="ModelPart"/>\n'
            '   <metadata type="volume" key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
            '   <metadata type="volume" key="extruder" value="%d"/>\n'
            '  </volume>\n') % (first, last, name, extruder)
config = ('<?xml version="1.0" encoding="UTF-8"?>\n<config>\n <object id="1" instances_count="1">\n'
          '  <metadata type="object" key="name" value="two"/>\n' + volume(0, 11, "left", 1) + volume(12, 23, "right", 2) +
          ' </object>\n</config>\n')
with zipfile.ZipFile("prusa.3mf", "w", zipfile.ZIP_DEFLATED) as z:
    z.writestr("[Content_Types].xml", '<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
               '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
               '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    z.writestr("_rels/.rels", '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
               '<Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    z.writestr("3D/3dmodel.model", model)
    z.writestr("Metadata/Slic3r_PE_model.config", config)
# The same file with both parts in filament 1 and the second cube painted in
# filament 2 (PrusaSlicer's multi-material painting: "8" is a whole triangle
# in state 2).
painted = model.replace('<triangle v1="', '<triangle slic3rpe:mmu_segmentation="8" v1="')
head, tail = painted.split("<triangles>")
first = tail.split("/>", 12)
tail = "/>".join(t.replace(' slic3rpe:mmu_segmentation="8"', "") for t in first[:12]) + "/>" + first[12]
with zipfile.ZipFile("prusa.3mf") as zin, zipfile.ZipFile("prusa-paint.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for name in zin.namelist():
        data = zin.read(name)
        if name == "3D/3dmodel.model":
            data = (head + "<triangles>" + tail).encode("utf-8")
        if name == "Metadata/Slic3r_PE_model.config":
            data = data.replace(b'key="extruder" value="2"', b'key="extruder" value="1"')
        zout.writestr(name, data)
# Five cubes, each in its own filament (section 10b).
points, faces, parts = [], "", ""
for i in range(5):
    v, f = cube(20, 30 * i)
    points += v
    faces += "".join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(k + 8 * i for k in t) for t in f)
    parts += volume(12 * i, 12 * i + 11, "cube%d" % (i + 1), i + 1)
five_model = model.replace(vertices, "".join('<vertex x="%g" y="%g" z="%g"/>' % q for q in points)).replace(triangles, faces)
five_config = config.replace(volume(0, 11, "left", 1) + volume(12, 23, "right", 2), parts)
with zipfile.ZipFile("prusa.3mf") as zin, zipfile.ZipFile("prusa-five.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for name in zin.namelist():
        data = zin.read(name)
        if name == "3D/3dmodel.model":
            data = five_model.encode("utf-8")
        if name == "Metadata/Slic3r_PE_model.config":
            data = five_config.encode("utf-8")
        zout.writestr(name, data)
PYEOF
prusa_case() {   # NAME BINARY PRINTER FILAMENT
    local e=$1 bin=$2 printer=$3 filament=$4
    run $e-prusa "$bin" prusa.3mf --printer-preset "$printer" --filament-preset "$filament" --filament-preset "$filament"
    check $e-prusa 'rc == 0 and "PrusaSlicerProjectRead" in tags and used == [1, 2]' \
        "$e: a PrusaSlicer project's second part did not print in its own filament"
    run $e-prusa-one "$bin" prusa.3mf --printer-preset "$printer" --filament-preset "$filament"
    check $e-prusa-one 'rc == 0 and "FilamentsAddedForModel" in tags and used == [1, 2]' \
        "$e: a PrusaSlicer project's second part was not given its filament"
    run $e-prusa-paint "$bin" prusa-paint.3mf --printer-preset "$printer" --filament-preset "$filament" --filament-preset "$filament"
    check $e-prusa-paint 'rc == 0 and "PrusaSlicerProjectRead" in tags and used == [1, 2]' \
        "$e: a PrusaSlicer project's paint did not print in its own filament"
    # --replace-filament follows paint; a number nothing uses changes nothing.
    run $e-paint-replaced "$bin" prusa-paint.3mf --printer-preset "$printer" --filament-preset "$filament" --filament-preset "$filament" --replace-filament 2:1
    check $e-paint-replaced 'rc == 0 and used == [1] and "FilamentReplaced" in tags' \
        "$e: --replace-filament 2:1 did not print the painted colour with filament 1"
    run $e-paint-unused "$bin" prusa-paint.3mf --printer-preset "$printer" --filament-preset "$filament" --filament-preset "$filament" --replace-filament 7:1
    check $e-paint-unused 'rc == 0 and used == [1, 2] and "ReplaceFilamentNotUsed" in tags' \
        "$e: --replace-filament of a filament nothing uses changed the slice or said nothing"
    # A model file's run has the filaments its parts use: one after the colon
    # that it lacks is refused, as a project's is.
    run $e-paint-undefined "$bin" prusa-paint.3mf --printer-preset "$printer" --filament-preset "$filament" --filament-preset "$filament" --replace-filament 7:3
    check $e-paint-undefined 'rc not in (0, None) and "ReplaceFilamentNotDefined" in tags and "from 1 to 2" in r["error_string"]' \
        "$e: --replace-filament onto a filament a model file's run lacks was not refused with the filaments it has"
    check $e-times '"PlateFilamentNotDefined" not in tags' "$e: a one-filament cube drew the missing-filament warning"
    pass "$e reads a PrusaSlicer project's filaments"
}
prusa_case bambu "$B" "$X1C" "$X1C_FIL"
[ -z "$O" ] || prusa_case orca "$O" "$X1C" "$X1C_FIL"
[ -z "$S" ] || prusa_case snapmaker "$S" "$U1" "$U1_FIL"

# --- 10b. a model with five filaments, sliced with none named ---------------
# The run gets the five filaments, and the prime tower they need is inside the
# plate: the place the printer's process gives it is set for fewer filaments,
# and the slice ended with "G-code outside of the printable area".
five_case() {   # NAME BINARY
    local e=$1 bin=$2
    run $e-five "$bin" prusa-five.3mf --printer-preset "$A1"
    check $e-five 'rc == 0 and used == [1, 2, 3, 4, 5] and "FilamentsAddedForModel" in tags and g.get("enable_prime_tower") == "1"' \
        "$e: a model with five filaments did not slice with its five filaments and a prime tower"
    run $e-five-replaced "$bin" prusa-five.3mf --printer-preset "$A1" --replace-filament 5:2
    check $e-five-replaced 'rc == 0 and used == [1, 2, 3, 4] and "FilamentReplaced" in tags' \
        "$e: --replace-filament 5:2 did not print the fifth filament's part with filament 2"
    pass "$e slices a model with five filaments with none named"
}
five_case bambu "$B"
[ -z "$O" ] || five_case orca "$O"

# --- 11. colours no command line imports are named ---------------------------
# A plain 3MF whose triangles carry colours of a colour group.
python3 - <<'PYEOF'
import zipfile
v = [(x, y, z) for z in (0, 20) for y in (0, 20) for x in (0, 20)]
f = [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]
vertices = "".join('<vertex x="%g" y="%g" z="%g"/>' % p for p in v)
triangles = "".join('<triangle v1="%d" v2="%d" v3="%d" pid="2" p1="%d"/>' % (t + (i % 2,)) for i, t in enumerate(f))
model = ('<?xml version="1.0" encoding="UTF-8"?>\n'
         '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
         'xmlns:m="http://schemas.microsoft.com/3dmanufacturing/material/2015/02">\n'
         '<resources><m:colorgroup id="2"><m:color color="#FF0000FF"/><m:color color="#0000FFFF"/></m:colorgroup>'
         '<object id="1" type="model"><mesh><vertices>' + vertices + '</vertices><triangles>' + triangles +
         '</triangles></mesh></object></resources>\n<build><item objectid="1"/></build>\n</model>\n')
with zipfile.ZipFile("colours.3mf", "w", zipfile.ZIP_DEFLATED) as z:
    z.writestr("[Content_Types].xml", '<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
               '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
               '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    z.writestr("_rels/.rels", '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
               '<Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    z.writestr("3D/3dmodel.model", model)
PYEOF
colours_case() {   # NAME BINARY PRINTER FILAMENT
    local e=$1 bin=$2 printer=$3 filament=$4
    run $e-colours "$bin" colours.3mf --printer-preset "$printer" --filament-preset "$filament" --filament-preset "$filament"
    check $e-colours 'rc == 0 and "ColoursNotImported" in tags' "$e: a 3MF with coloured triangles was sliced in one colour without a word"
    check $e-nosettings '"ColoursNotImported" not in tags' "$e: a 3MF without triangle colours drew the colour warning"
    pass "$e names the colours it does not import"
}
colours_case bambu "$B" "$X1C" "$X1C_FIL"
[ -z "$O" ] || colours_case orca "$O" "$X1C" "$X1C_FIL"
[ -z "$S" ] || colours_case snapmaker "$S" "$U1" "$U1_FIL"

# --- 11b. the "needs support" warning says where -----------------------------
# A column with an arm 30 mm out to one side at z 16 to 20, and no support.
python3 - <<'PYEOF'
def facets(x0, x1, y0, y1, z0, z1):
    v = [(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)]
    out = ""
    for a, b, c in [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]:
        out += "facet normal 0 0 0\nouter loop\n" + "".join("vertex %g %g %g\n" % v[i] for i in (a, b, c)) + "endloop\nendfacet\n"
    return out
open("arm.stl", "w").write("solid t\n" + facets(0, 10, 0, 10, 0, 20) + facets(5, 40, 0, 10, 16, 20) + "endsolid t\n")
PYEOF
arm_case() {   # NAME BINARY PRINTER
    local e=$1 bin=$2 printer=$3
    run $e-arm "$bin" arm.stl --printer-preset "$printer"
    check $e-arm 'rc == 0 and any(w["tag"] == "SlicingNeedSupportOn" and 15 < w.get("z_from", 0) < 17.5 and w["first_layer"] <= w["last_layer"] and "layers " in w["unsupported_regions"] and "layers " not in w["message"] for w in warnings)' \
        "$e: the needs-support warning does not say where the unsupported regions are"
    check $e-arm '"UnsupportedRegions" in tags' "$e: no event names the unsupported layers"
    pass "$e says where a model needs support"
}
# With tree supports Bambu Studio checks that they reached the overhangs and
# warns when not. The Orca engines have no such check: the run says so, once,
# and only on a plate with overhangs to support.
coverage_case() {   # NAME BINARY PRINTER
    local e=$1 bin=$2 printer=$3
    run $e-arm-tree "$bin" arm.stl --printer-preset "$printer" --enable-support=1 --support-type "tree(auto)"
    check $e-arm-tree 'rc == 0 and sum(e.get("tag") == "SupportCoverageNotChecked" for e in events) == 1 and sum(w["tag"] == "SupportCoverageNotChecked" and "does not check" in w["message"] and "arm.stl" in w["message"] for w in warnings) == 1' \
        "$e: a plate with tree supports does not say the engine did not check them"
    run $e-cube-tree "$bin" cube.stl --printer-preset "$printer" --enable-support=1 --support-type "tree(auto)"
    check $e-cube-tree 'rc == 0 and "SupportCoverageNotChecked" not in tags' "$e: a plate with nothing to support drew the note"
    check $e-arm '"SupportCoverageNotChecked" not in tags' "$e: a plate without supports drew the note"
    pass "$e says that it does not check its tree supports"
}
arm_case bambu "$B" "$X1C"
[ -z "$O" ] || arm_case orca "$O" "$X1C"
[ -z "$S" ] || arm_case snapmaker "$S" "$U1"
[ -z "$O" ] || coverage_case orca "$O" "$X1C"
[ -z "$S" ] || coverage_case snapmaker "$S" "$U1"
run bambu-arm-tree "$B" arm.stl --printer-preset "$X1C" --enable-support=1 --support-type "tree(auto)"
check bambu-arm-tree 'rc == 0 and "SupportCoverageNotChecked" not in tags' "bambu: the engine that checks its supports said it does not"

# --- 12. the start routine has its own time ---------------------------------
start_case() {   # NAME BINARY PRINTER
    local e=$1 bin=$2
    check $e-times 'plate["prepare_predication"] > 0 and plate["main_predication"] <= plate["total_predication"] - plate["prepare_predication"] + 1' \
        "$e: the result does not state the start routine's time"
}
start_case bambu "$B"
[ -z "$O" ] || start_case orca "$O"
[ -z "$S" ] || start_case snapmaker "$S"
if [ -n "$O" ]; then
    # OrcaSlicer 2.4 estimated 26 minutes for the Prusa MK4S's start routine.
    run orca-mk4s "$O" cube.stl --printer-preset "Prusa MK4S 0.4 nozzle"
    check orca-mk4s 'rc == 0 and 0 < plate["prepare_predication"] < 600' "orca: the Prusa MK4S's start routine is estimated at ten minutes or more"
fi
pass "the start routine has its own time"

# --- 13. OrcaSlicer's mixed-temperature refusal says what to do --------------
# PLA and PETG, one part each (the PrusaSlicer file's two cubes), on a printer
# with one nozzle.
if [ -n "$O" ]; then
    run orca-mix "$O" prusa.3mf --printer-preset "$X1C" --filament-preset "$X1C_FIL" --filament-preset "Bambu PETG Basic @BBL X1C" --curr-bed-type "Textured PEI Plate"
    check orca-mix 'rc == -62 and "--allow-mix-temp" in r["error_string"] and "Preferences" not in r["error_string"] and "prints at" in r["error_string"] and "range of" in r["error_string"]' \
        "orca: the mixed-temperature refusal does not name the filaments and --allow-mix-temp"
    run orca-mix-allowed "$O" prusa.3mf --printer-preset "$X1C" --filament-preset "$X1C_FIL" --filament-preset "Bambu PETG Basic @BBL X1C" --curr-bed-type "Textured PEI Plate" --allow-mix-temp
    check orca-mix-allowed 'rc == 0 and used == [1, 2]' "orca: --allow-mix-temp did not slice PLA with PETG"
    pass "orca's mixed-temperature refusal names the filaments and the flag"
fi

# --- 14. --convert-unit that converts nothing says so ------------------------
convert_case() {   # NAME BINARY PRINTER
    local e=$1 bin=$2 printer=$3
    run $e-convert-none "$bin" cube.stl --printer-preset "$printer" --convert-unit
    check $e-convert-none 'rc == 0 and "ConvertUnitNotApplied" in tags and "--scale 25.4" in msg["ConvertUnitNotApplied"]' \
        "$e: --convert-unit changed nothing and did not say so"
    check $e-converted '"ConvertUnitNotApplied" not in tags' "$e: a converted model drew the nothing-converted notice"
    pass "$e says when --convert-unit converts nothing"
}
convert_case bambu "$B" "$X1C"
[ -z "$O" ] || convert_case orca "$O" "$X1C"
[ -z "$S" ] || convert_case snapmaker "$S" "$U1"

# --- 15. an exported project keeps its plate pictures only while they show it -
# A picture that no longer shows its plate is dropped; a sliced plate without
# one gets the pictures the official command line draws, unless OpenGL cannot
# start here (PlatePicturesNotDrawn says why) or --no-plate-pictures is given.
# pictures.py 3MF NAME...: each named PNG's width, height and the share of its
# pixels that are drawn (alpha > 0), as "name:w:h:share"; "name:missing" when
# the 3MF lacks it. A PNG of 8-bit RGBA, as the engines write them.
cat > pictures.py <<'PYEOF'
import struct, sys, zipfile, zlib
def rgba(data):
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    pos, idat, w, h = 8, b"", 0, 0
    while pos < len(data):
        n, kind = struct.unpack(">I4s", data[pos:pos + 8]); body = data[pos + 8:pos + 8 + n]; pos += 12 + n
        if kind == b"IHDR":
            w, h, depth, ctype = struct.unpack(">IIBB", body[:10]); assert (depth, ctype) == (8, 6), (depth, ctype)
        elif kind == b"IDAT":
            idat += body
    raw, stride, prev, out = zlib.decompress(idat), w * 4, bytearray(w * 4), []
    for y in range(h):
        f, line = raw[y * (stride + 1)], bytearray(raw[y * (stride + 1) + 1:(y + 1) * (stride + 1)])
        for x in range(stride):
            a = line[x - 4] if x >= 4 else 0; b = prev[x]; c = prev[x - 4] if x >= 4 else 0
            p = a + b - c; pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
            line[x] = (line[x] + (0, a, b, (a + b) // 2, a if pa <= pb and pa <= pc else b if pb <= pc else c)[f]) & 255
        out.append(bytes(line)); prev = line
    return w, h, out
if __name__ == "__main__":
    z = zipfile.ZipFile(sys.argv[1])
    for name in sys.argv[2:]:
        if name not in z.namelist():
            print(name + ":missing"); continue
        w, h, rows = rgba(z.read(name))
        drawn = sum(1 for row in rows for i in range(3, len(row), 4) if row[i])
        print("%s:%d:%d:%.3f" % (name, w, h, drawn / float(w * h)))
PYEOF
# picture_files NAME: the run's 3MF picture report, one line per file.
picture_files() {
    python3 pictures.py "$1/out/p.3mf" Metadata/plate_1.png Metadata/plate_1_small.png Metadata/plate_no_light_1.png \
        Metadata/top_1.png Metadata/pick_1.png > "$1/pictures.txt" 2>&1 || true
}
# drawn_ok NAME: the run drew plate 1's pictures: 512 x 512 and not blank,
# named in the plate's settings. Or OpenGL did not start and the run said why.
drawn_ok() {
    picture_files "$1"
    python3 - "$1" <<'PYEOF'
import json, sys, zipfile
name = sys.argv[1]
events = [json.loads(l[len("[[SLICER_EVENT]] "):]) for l in open(name + "/stdout", encoding="utf-8", errors="replace") if l.startswith("[[SLICER_EVENT]] ")]
tags = {e.get("tag") for e in events}
r = json.load(open(name + "/out/result.json", encoding="utf-8"))
if "PlatePicturesNotDrawn" in tags:
    e = [x for x in events if x.get("tag") == "PlatePicturesNotDrawn"][0]
    assert e["reason"] and "--no-plate-pictures" in e["reason"] and r["plates_without_pictures"] == [1], e
    print("  %s: no OpenGL here: %s" % (name, e["reason"][:160]))
    sys.exit(0)
assert "PlatePicturesDrawn" in tags and r["plates_with_drawn_pictures"] == [1] and r["plates_without_pictures"] == [], (sorted(t for t in tags if t), r.get("plates_without_pictures"))
lines = dict(l.strip().split(":", 1) for l in open(name + "/pictures.txt"))
for f in ("Metadata/plate_1.png", "Metadata/plate_no_light_1.png"):
    w, h, share = lines[f].split(":")
    assert (w, h) == ("512", "512") and float(share) > 0.01, (f, lines[f])
w, h, share = lines["Metadata/plate_1_small.png"].split(":")
assert (w, h) == ("128", "128"), lines["Metadata/plate_1_small.png"]
config = zipfile.ZipFile(name + "/out/p.3mf").read("Metadata/model_settings.config").decode()
assert 'key="thumbnail_file" value="Metadata/plate_1.png"' in config, config[:400]
PYEOF
}
pictures_case() {   # NAME BINARY PRINTER FILAMENT
    local e=$1 bin=$2 printer=$3 filament=$4
    run $e-pictures-kept "$bin" "$FIXTURES/calib_base.3mf" --export-3mf p.3mf
    check $e-pictures-kept 'rc == 0 and "PlatePicturesKept" in tags and "PlatePicturesDrawn" not in tags and [x for x in events if x.get("tag") == "PlatePicturesKept"][0]["plates_without_pictures"] == [] and r["plates_without_pictures"] == []' \
        "$e: an unchanged project's export did not keep its plate pictures"
    # The kept picture is the input's, byte for byte.
    python3 -c '
import sys, zipfile
a = zipfile.ZipFile(sys.argv[1]).read("Metadata/plate_1.png"); b = zipfile.ZipFile(sys.argv[2]).read("Metadata/plate_1.png")
sys.exit(0 if a == b else 1)' "$FIXTURES/calib_base.3mf" $e-pictures-kept/out/p.3mf || fail "$e: a kept plate picture is not the input's"
    run $e-pictures-same "$bin" "$FIXTURES/calib_base.3mf" --scale 1 --rotate 0 --arrange 0 --export-3mf p.3mf
    check $e-pictures-same 'rc == 0 and "PlatePicturesKept" in tags' \
        "$e: --scale 1 --rotate 0, which change nothing, dropped the plate pictures"
    run $e-pictures-turned "$bin" "$FIXTURES/calib_base.3mf" --rotate 45 --arrange 0 --export-3mf p.3mf
    check $e-pictures-turned 'rc == 0 and "PlatePicturesKept" not in tags' \
        "$e: a turned project's export kept plate pictures of the model as it stood"
    drawn_ok $e-pictures-turned || fail "$e: a turned project's plate was not drawn again"
    python3 -c '
import sys, zipfile
a = zipfile.ZipFile(sys.argv[1]).read("Metadata/plate_1.png"); n = zipfile.ZipFile(sys.argv[2]).namelist()
b = zipfile.ZipFile(sys.argv[2]).read("Metadata/plate_1.png") if "Metadata/plate_1.png" in n else b""
sys.exit(0 if a != b else 1)' "$FIXTURES/calib_base.3mf" $e-pictures-turned/out/p.3mf || fail "$e: a turned project's export shipped the input's picture"
    # Only the top and pick pictures, no main one: the main one is drawn.
    python3 - "$FIXTURES/calib_base.3mf" top-only.3mf <<'PYEOF'
import copy, re, sys, zipfile
with zipfile.ZipFile(sys.argv[1]) as zin, zipfile.ZipFile(sys.argv[2], "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/model_settings.config":
            text, n = re.subn(r'\s*<metadata key="thumbnail_file" value="[^"]*"/>', "", data.decode("utf-8"))
            assert n == 1, n
            data = text.encode("utf-8")
        zout.writestr(copy.copy(item), data)
PYEOF
    run $e-pictures-top "$bin" top-only.3mf --export-3mf p.3mf
    check $e-pictures-top 'rc == 0 and "PlatePicturesKept" not in tags' \
        "$e: a plate with only its top picture was reported as keeping its pictures"
    drawn_ok $e-pictures-top || fail "$e: a plate with no main picture did not get one"
    # A thumbnail_file whose PNG the 3MF does not hold: the writer drops it.
    # A second, empty plate: the writer writes it too, with no picture.
    python3 - "$FIXTURES/calib_base.3mf" no-png.3mf two-plates.3mf <<'PYEOF'
import copy, sys, zipfile
with zipfile.ZipFile(sys.argv[1]) as zin, \
     zipfile.ZipFile(sys.argv[2], "w", zipfile.ZIP_DEFLATED) as nopng, \
     zipfile.ZipFile(sys.argv[3], "w", zipfile.ZIP_DEFLATED) as two:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename != "Metadata/plate_1.png":
            nopng.writestr(copy.copy(item), data)
        if item.filename == "Metadata/model_settings.config":
            text = data.decode("utf-8")
            assert text.count("</plate>") == 1
            text = text.replace("</plate>", '</plate>\n  <plate>\n    <metadata key="plater_id" value="2"/>\n'
                                '    <metadata key="plater_name" value=""/>\n    <metadata key="locked" value="false"/>\n  </plate>')
            data = text.encode("utf-8")
        two.writestr(copy.copy(item), data)
PYEOF
    run $e-pictures-nopng "$bin" no-png.3mf --export-3mf p.3mf
    check $e-pictures-nopng 'rc == 0 and "PlatePicturesKept" not in tags' \
        "$e: a plate whose picture file is missing from the 3MF was reported as keeping its picture"
    drawn_ok $e-pictures-nopng || fail "$e: a plate whose picture file was missing did not get one"
    run $e-pictures-plate1 "$bin" two-plates.3mf --export-3mf p.3mf
    check $e-pictures-plate1 'rc == 0 and "PlatePicturesKept" in tags and r["plates_without_pictures"] == [2] and "slices" in msg["PlatePicturesKept"]' \
        "$e: a --slice 1 export did not list the other plate it writes without a picture"
    run $e-pictures-stl "$bin" cube.stl --printer-preset "$printer" --export-3mf p.3mf
    check $e-pictures-stl 'rc == 0 and "NoPlatePictures" not in tags or "PlatePicturesNotDrawn" in tags' \
        "$e: an STL's export said it has no picture although OpenGL started"
    drawn_ok $e-pictures-stl || fail "$e: an STL's export has no plate pictures"
    # A painted part whose paint uses one state of the many the engine keeps:
    # the states no facet uses are skipped, the picture is still drawn.
    run $e-pictures-paint "$bin" prusa-paint.3mf --printer-preset "$printer" --filament-preset "$filament" --filament-preset "$filament" --export-3mf p.3mf
    check $e-pictures-paint 'rc == 0 and used == [1, 2]' "$e: a painted project did not slice with its paint"
    drawn_ok $e-pictures-paint || fail "$e: a painted project's export has no plate pictures"
    # --no-plate-pictures: nothing drawn, and the run says how to add one.
    run $e-pictures-off "$bin" cube.stl --printer-preset "$printer" --export-3mf p.3mf --no-plate-pictures
    check $e-pictures-off 'rc == 0 and "PlatePicturesDrawn" not in tags and r["plates_without_pictures"] == [1] and "plates_with_drawn_pictures" in r and r["plates_with_drawn_pictures"] == [] and "--no-plate-pictures" in msg["NoPlatePictures"] and "Metadata/plate_N.png" in msg["NoPlatePictures"] and "thumbnail_file" in msg["NoPlatePictures"]' \
        "$e: --no-plate-pictures drew a picture, or did not say how to add one"
    pass "$e keeps plate pictures that show the plate and draws the others"
}
pictures_case bambu "$B" "$X1C" "$X1C_FIL"
[ -z "$O" ] || pictures_case orca "$O" "$X1C" "$X1C_FIL"
[ -z "$S" ] || pictures_case snapmaker "$S" "$U1" "$U1_FIL"

# --- 16. each plate's picture shows that plate's objects -------------------
# Two plates from an assemble list: a 15 x 15 x 80 mm tower on plate 1, an
# 80 x 80 x 4 mm slab on plate 2. In the plate pictures, and in the G-code
# thumbnails BambuStudio's command line draws for a printer that is not a
# Bambu Lab one (BambuStudio.cpp 7738-7746 at 56a57d0), plate 1's drawn part
# is taller than wide and plate 2's wider than tall. A plate past the first
# once got its G-code thumbnail from plate 1's area, so it showed the tower.
# shape.py FILE [NAME]: the drawn part of FILE's picture as "w:h:share:aspect"
# (aspect = drawn width / drawn height); FILE is a G-code (its largest
# thumbnail) or a 3MF (its picture NAME). "none": no picture; "blank": empty.
cat > shape.py <<'PYEOF'
import base64, re, sys, zipfile
from pictures import rgba
def png():
    if len(sys.argv) > 2:
        z = zipfile.ZipFile(sys.argv[1])
        return z.read(sys.argv[2]) if sys.argv[2] in z.namelist() else None
    text = open(sys.argv[1], encoding="utf-8", errors="replace").read()
    blocks = re.findall(r"^; thumbnail begin \d+x\d+ \d+\n(.*?)^; thumbnail end", text, re.M | re.S)
    data = [base64.b64decode("".join(l[2:].strip() for l in b.splitlines())) for b in blocks]
    return max(data, key=len) if data else None
data = png()
if data is None:
    print("none"); sys.exit(0)
w, h, rows = rgba(data)
pts = [(i // 4, y) for y, row in enumerate(rows) for i in range(3, len(row), 4) if row[i]]
if not pts:
    print("blank"); sys.exit(0)
xs, ys = [p[0] for p in pts], [p[1] for p in pts]
print("%d:%d:%.3f:%.2f" % (w, h, len(pts) / float(w * h), (max(xs) - min(xs) + 1) / float(max(ys) - min(ys) + 1)))
PYEOF
python3 - <<'PYEOF'
import json
def box(path, sx, sy, h):
    v = [(x, y, z) for z in (0, h) for y in (0, sy) for x in (0, sx)]
    f = [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]
    with open(path, "w") as o:
        o.write("solid t\n")
        for a, b, c in f:
            o.write("facet normal 0 0 0\nouter loop\n")
            for i in (a, b, c): o.write("vertex %g %g %g\n" % v[i])
            o.write("endloop\nendfacet\n")
        o.write("endsolid t\n")
box("tower.stl", 15, 15, 80)
box("slab.stl", 80, 80, 4)
json.dump({"plates": [
    {"plate_name": "tower", "need_arrange": True, "objects": [{"path": "tower.stl", "count": 1, "filaments": [1]}]},
    {"plate_name": "slab", "need_arrange": True, "objects": [{"path": "slab.stl", "count": 1, "filaments": [1]}]}]},
    open("tower-slab.json", "w"))
PYEOF
# The Creality K1C, a printer of another maker, for the BambuStudio build:
# its OrcaSlicer presets in the package, flattened over their parents. The
# filament's start and end G-code are OrcaSlicer's syntax, so they are left
# out. The package's resources: beside the binary or one level up.
RES="$(cd "$(dirname "$B")" && pwd -P)/resources"
[ -d "$RES/profiles-orca" ] || RES="$(cd "$(dirname "$B")/.." && pwd -P)/resources"
python3 - "$RES/profiles-orca/Creality" <<'PYEOF'
import json, os, sys
vendor = sys.argv[1]
def flat(kind, fname, out, drop=()):
    by_name = {}
    for root, _, files in os.walk(os.path.join(vendor, kind)):
        for f in files:
            if f.endswith(".json"):
                d = json.load(open(os.path.join(root, f), encoding="utf-8")); by_name[d.get("name", f[:-5])] = d
    def resolve(d):
        r = resolve(by_name[d["inherits"]]) if d.get("inherits") else {}
        r.update(d); r.pop("inherits", None); return r
    d = resolve(json.load(open(os.path.join(vendor, kind, fname), encoding="utf-8")))
    for k in drop: d.pop(k, None)
    d.update({"type": kind, "from": "system", "instantiation": "true"})
    json.dump(d, open(out, "w", encoding="utf-8"), indent=1)
flat("machine", "Creality K1C 0.4 nozzle.json", "k1c-machine.json")
flat("process", "0.20mm Standard @Creality K1C 0.4 nozzle.json", "k1c-process.json")
flat("filament", "CR-PLA @K1C-all.json", "k1c-filament.json", ("filament_start_gcode", "filament_end_gcode"))
PYEOF
# shape_ok NAME WHAT FILE [PICTURE]: plate 1's picture tall, plate 2's wide.
# FILE and PICTURE hold "N" for the plate number.
shape_ok() {
    local name=$1 what=$2 file=$3 pic=${4:-} s1 s2
    s1=$(python3 shape.py "$name/out/${file//N/1}" ${pic:+"${pic//N/1}"})
    s2=$(python3 shape.py "$name/out/${file//N/2}" ${pic:+"${pic//N/2}"})
    python3 - "$s1" "$s2" <<'PYEOF' || fail "$name: $what: plate 1 is \"$s1\" (a tower: aspect below 0.8), plate 2 is \"$s2\" (a slab: aspect above 1.1)"
import sys
a = [s.split(":") for s in sys.argv[1:3]]
assert all(len(x) == 4 for x in a) and float(a[0][3]) < 0.8 and float(a[1][3]) > 1.1, a
PYEOF
}
plate_shapes_case() {   # ENGINE BINARY PRINTER-ARGS...
    local e=$1 bin=$2 before=$FAILS; shift 2
    run $e-shapes "$bin" --load-assemble-list tower-slab.json "$@" --export-3mf p.3mf
    check $e-shapes 'rc == 0' "$e: the two-plate assemble list did not slice"
    if grep -q '"tag":"PlatePicturesNotDrawn"' $e-shapes/stdout; then
        echo "  $e-shapes: no OpenGL here, the pictures are not checked"; return
    fi
    shape_ok $e-shapes "the 3MF plate pictures" p.3mf Metadata/plate_N.png
    if [ $e = bambu ]; then
        check $e-shapes '"GcodeThumbnailNotDrawn" not in tags' "$e: OpenGL drew the plate pictures but not the G-code thumbnails"
        shape_ok $e-shapes "the G-code thumbnails" plate_N.gcode
    fi
    [ "$FAILS" != "$before" ] || pass "$e: each plate's picture shows that plate's objects"
}
plate_shapes_case bambu "$B" --load-settings "k1c-machine.json;k1c-process.json" --load-filaments k1c-filament.json
[ -z "$O" ] || plate_shapes_case orca "$O" --printer-preset "$X1C"
[ -z "$S" ] || plate_shapes_case snapmaker "$S" --printer-preset "$U1"

[ "$FAILS" = 0 ] || { echo "$FAILS check(s) failed"; exit 1; }
echo "PASS: project inputs"
