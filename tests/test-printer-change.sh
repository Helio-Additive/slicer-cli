#!/usr/bin/env bash
# A project sliced for another printer.
#
# The run names the printer to slice for (--printer-preset), with or without a
# process and filaments. This test builds its projects from the repo's fixture
# and a generated cube, and requires on each packaged engine that:
#   - the process settings the project's maker changed stay, over the process
#     the new printer takes and over a process the run names; a setting the
#     run gives as a flag still wins; the result says what stayed;
#   - a setting the maker changed to the value the project's own preset has
#     today, which the new printer's process changes, is reported as not kept;
#   - a value for which the new printer's preset only adds another nozzle
#     variant's value is not reported as replaced;
#   - the result states the file's and the printed value of each replaced setting;
#   - a prime tower too big for the bed is named in the refusal, with its size
#     and the settings that change it, not an object that fits;
#   - a project saved for a printer the engine does not have is sliced for the
#     printer the run names, and is still refused when the run names none;
#   - the objects and the prime tower move onto the new bed when the run names
#     the printer, a process and the filaments, and the tower is inside it;
#   - two colours of one filament preset are two filaments: the prime tower
#     stays on; one colour in every slot turns it off, as the official does;
#   - a maker's "prime tower off" does not carry to a printer with another
#     number of extruders;
#   - a prime tower the --import-positions file turns on prints on the plate,
#     and --slice 1 with it slices plate 1 alone;
#   - --old-to-new-filament-map remaps the filaments to the colours given;
#   - a per-variant list that the print only narrowed to the plate's own
#     variants is not reported as replaced by the presets;
#   - another app's project is sliced by the BambuStudio engine for the
#     printer the run names, with its objects' filaments, and the run names
#     what of the project it does not keep; one with mixed filaments, given
#     alone, keeps its filaments' colours and materials and its mixes;
#   - an OrcaSlicer project on the Snapmaker Orca engine and a Snapmaker Orca
#     project on the OrcaSlicer engine are sliced for the printer the run names;
#   - no run slices on engine defaults (no preset_resolution_failed event, a
#     printer name in the G-code).
# Usage: tests/test-printer-change.sh /path/to/slicer_cli[.exe] [/path/to/slicer_cli-orcaslicer[.exe] [/path/to/slicer_cli-snapmaker[.exe]]]
set -euo pipefail
# Python prints file and object names as UTF-8 on every system (Windows defaults to cp1252).
export PYTHONIOENCODING=utf-8 PYTHONUTF8=1

B="${1:?usage: $0 /path/to/slicer_cli [/path/to/slicer_cli-orcaslicer [/path/to/slicer_cli-snapmaker]]}"
O="${2:-}"
S="${3:-}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
abs() { echo "$(cd "$(dirname "$1")" && pwd -P)/$(basename "$1")"; }
B="$(abs "$B")"; [ -z "$O" ] || O="$(abs "$O")"; [ -z "$S" ] || S="$(abs "$S")"
WORKDIR="$(mktemp -d)"
# KEEP_WORKDIR=1 leaves the run's files in place, to read after a failure.
[ -n "${KEEP_WORKDIR:-}" ] && echo "work directory: $WORKDIR" || trap 'rm -rf "$WORKDIR"' EXIT
cp "$SCRIPT_DIR/fixtures/calib_base.3mf" "$WORKDIR/base.3mf"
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

# check NAME 'python expression over r (result.json), g (G-code settings), tags (event tags), ev (events by tag)'
cat > check.py <<'PYEOF'
import json, os, re, sys
name, expr = sys.argv[1], sys.argv[2]
r = {}
if os.path.exists(name + "/out/result.json"):
    r = json.load(open(name + "/out/result.json", encoding="utf-8"))
g = {}
path = name + "/out/plate_1.gcode"
if os.path.exists(path):
    for line in open(path, encoding="utf-8", errors="replace"):
        m = re.match(r"^; ([a-z0-9_]+) = (.*)$", line.rstrip("\r\n"))
        if m:
            g[m.group(1)] = m.group(2).strip()
ev = {}
prefix = "[[SLICER_EVENT]] "
for line in open(name + "/stdout", encoding="utf-8", errors="replace"):
    if line.startswith(prefix):
        e = json.loads(line[len(prefix):])
        ev.setdefault(e.get("tag"), []).append(e)
        ev.setdefault("event:" + str(e.get("event")), []).append(e)
tags = set(ev)
rc = r.get("return_code")
def used():   # the filaments the plate used
    plates = r.get("sliced_plates") or [{}]
    return sorted(f.get("id") for f in plates[0].get("filaments") or [])
if not eval(expr):
    print("  %s: not true: %s" % (name, expr))
    print("  rc=%r error=%r" % (rc, (r.get("error_string") or "")[:200]))
    print("  tags=%s" % sorted(t for t in tags if t and not t.startswith("event:")))
    keys = re.findall(r'g\.get\("([a-z0-9_]+)"\)|g\["([a-z0-9_]+)"\]', expr)
    print("  gcode=%s" % {a or b: g.get(a or b) for a, b in keys})
    sys.exit(1)
PYEOF
check() { python3 check.py "$1" "$2" || { show "$1"; fail "$3"; }; }
# The flush volumes the official command line works out for the same
# filaments and colours (calculate_filament_flush_matrix, from
# --filament-colour), to compare a run's own with: NAME RUN [COUNT]. COUNT
# physical filaments of RUN's G-code are given again, on a cube.
flush_reference() {
    local name=$1 from=$2 count=${3:-0}
    local args
    args=$(python3 - "$from/out/plate_1.gcode" "$count" <<'PYEOF'
import re, shlex, sys
g = {}
for line in open(sys.argv[1], encoding="utf-8", errors="replace"):
    m = re.match(r"; ([a-z0-9_]+) = (.*)", line)
    if m: g[m.group(1)] = m.group(2).strip()
names = [n.strip('"') for n in g["filament_settings_id"].split(";")]
colours = g["filament_colour"].split(";")
n = int(sys.argv[2]) or len(names)
out = []
for name in names[:n]: out += ["--filament-preset", name]
out += ["--filament-colour", ";".join(colours[:n]), "--load-filament-ids", str(n)]
print(" ".join(shlex.quote(a) for a in out))
PYEOF
)
    eval "run $name \"\$B\" cube.stl --printer-preset \"\$A1M\" $args"
}
# flush_matrix RUN: the G-code's flush_volumes_matrix as a list of rows.
cat > flush.py <<'PYEOF'
import math, re, sys
def matrix(run):
    for line in open(run + "/out/plate_1.gcode", encoding="utf-8", errors="replace"):
        m = re.match(r"; flush_volumes_matrix = (.*)", line)
        if m:
            v = [float(x) for x in m.group(1).split(",")]
            n = int(math.isqrt(len(v)))
            return [v[i * n:(i + 1) * n] for i in range(n)]
    return []
run, ref = sys.argv[1], sys.argv[2]
a, b = matrix(run), matrix(ref)
k = len(b)
sub = [row[:k] for row in a[:k]]
print("flush %s=%s %s=%s" % (run, a, ref, b))
sys.exit(0 if k >= 2 and sub == b and any(x > 0 for row in b for x in row) else 1)
PYEOF

# Every slice that names a printer: sliced with presets, not on engine defaults.
with_presets='rc == 0 and "event:preset_resolution_failed" not in tags and g.get("printer_settings_id", "") not in ("", "\"\"")'

# --- the projects ---------------------------------------------------------
python3 - <<'PYEOF'
import json, zipfile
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
# The fixture (a Bambu Studio project for an X1 Carbon) with three settings
# its maker changed, listed the way the app lists them when it saves.
with zipfile.ZipFile("base.3mf") as zin, zipfile.ZipFile("maker.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/slice_info.config":
            continue
        if item.filename == "Metadata/project_settings.config":
            d = json.loads(data)
            d.update({"enable_support": "1", "wall_loops": "4", "sparse_infill_density": "33%", "support_angle": "10"})
            diff = list(d.get("different_settings_to_system") or [""])
            keys = [k for k in diff[0].split(";") if k]
            diff[0] = ";".join(keys + [k for k in ("enable_support", "wall_loops", "sparse_infill_density", "support_angle") if k not in keys])
            d["different_settings_to_system"] = diff
            data = json.dumps(d, indent=4).encode("utf-8")
        zout.writestr(item, data)
PYEOF
kept='g.get("enable_support") == "1" and g.get("wall_loops") == "4" and g.get("sparse_infill_density") == "33%"'
kept_event='"MakerSettingsKept" in tags and {"enable_support", "wall_loops", "sparse_infill_density"} <= set(ev["MakerSettingsKept"][0]["kept"])'

A1M="Bambu Lab A1 mini 0.4 nozzle"
U1="Snapmaker U1 (0.4 nozzle)"

# --- 1. the maker's settings stay ----------------------------------------
maker_case() {   # NAME BINARY PRINTER PROCESS FILAMENT
    local e=$1 bin=$2 printer=$3 process=$4 filament=$5
    run $e-asis "$bin" maker.3mf
    check $e-asis "rc == 0 and $kept" "$e: the project as saved lost its maker's settings"
    run $e-printer "$bin" maker.3mf --printer-preset "$printer"
    check $e-printer "$with_presets and g.get(\"printer_settings_id\").strip('\"') == \"$printer\"" "$e: the printer change did not slice for $printer"
    check $e-printer "$kept" "$e: a printer change lost the maker's settings"
    check $e-printer "$kept_event" "$e: a printer change did not say which maker's settings stayed"
    run $e-named "$bin" maker.3mf --printer-preset "$printer" --process-preset "$process" --filament-preset "$filament"
    check $e-named "$with_presets and $kept" "$e: a named process lost the maker's settings"
    check $e-named "$kept_event" "$e: a named process did not say which maker's settings stayed"
    # A setting the run gives wins over the maker's; the others stay.
    run $e-flag "$bin" maker.3mf --printer-preset "$printer" --process-preset "$process" --filament-preset "$filament" --wall-loops 2
    check $e-flag "$with_presets and g.get(\"wall_loops\") == \"2\" and g.get(\"enable_support\") == \"1\" and g.get(\"sparse_infill_density\") == \"33%\"" \
        "$e: --wall-loops did not win over the maker's value, or the other settings were lost"
    # A process file the caller wrote: the setting it states wins over the
    # maker's; the maker's others stay.
    printf '{"type": "process", "name": "Caller walls %s", "from": "User", "inherits": "%s", "wall_loops": "3"}' "$e" "$process" > $e-walls.json
    local walls; walls="$(abs $e-walls.json)"
    case "$(uname -s)" in MINGW*|MSYS*|CYGWIN*) walls="$(cygpath -w "$walls")";; esac
    run $e-file "$bin" maker.3mf --printer-preset "$printer" --load-settings "$walls" --filament-preset "$filament"
    check $e-file "rc == 0 and g.get(\"wall_loops\") == \"3\" and g.get(\"enable_support\") == \"1\" and g.get(\"sparse_infill_density\") == \"33%\"" \
        "$e: a process file's own wall_loops did not win over the maker's value, or the other settings were lost"
    # The same under a setting's old name: support_material_angle is read as
    # support_angle, and the caller's value wins over the maker's.
    printf '{"type": "process", "name": "Caller angle %s", "from": "User", "inherits": "%s", "support_material_angle": "45"}' "$e" "$process" > $e-angle.json
    local angle; angle="$(abs $e-angle.json)"
    case "$(uname -s)" in MINGW*|MSYS*|CYGWIN*) angle="$(cygpath -w "$angle")";; esac
    run $e-oldname "$bin" maker.3mf --printer-preset "$printer" --load-settings "$angle" --filament-preset "$filament"
    check $e-oldname "rc == 0 and g.get(\"support_angle\") == \"45\" and g.get(\"wall_loops\") == \"4\"" \
        "$e: a process file's support_material_angle (support_angle) did not win over the maker's value"
    pass "$e keeps the maker's settings on a printer change"
}
maker_case bambu "$B" "$A1M" "0.20mm Standard @BBL A1M" "Bambu PLA Basic @BBL A1M"
[ -z "$O" ] || maker_case orca "$O" "$A1M" "0.20mm Standard @BBL A1M" "Bambu PLA Basic @BBL A1M"
[ -z "$S" ] || maker_case snapmaker "$S" "$U1" "0.20mm Standard @Snapmaker U1 (0.4 nozzle)" "Snapmaker PLA Basic @U1"

# A setting the maker changed to a value the project's own preset has too today:
# the load takes it off the changed list, as the app does, so it is not carried
# to the new printer's process. The run says so when that process changes it.
dropped_case() {   # NAME BINARY PRINTER KEY SAVED NOW
    local e=$1 bin=$2 printer=$3 key=$4 saved=$5 now=$6
    python3 - "$e-preset-value.3mf" "$key" "$saved" <<'PYEOF'
import json, sys, zipfile
dst, key, saved = sys.argv[1:]
with zipfile.ZipFile("maker.3mf") as zin, zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/project_settings.config":
            d = json.loads(data)
            d[key] = saved
            d["different_settings_to_system"][0] += ";" + key
            data = json.dumps(d, indent=4).encode("utf-8")
        zout.writestr(item, data)
PYEOF
    run $e-dropped "$bin" $e-preset-value.3mf --printer-preset "$printer"
    check $e-dropped "$with_presets and g.get(\"$key\") == \"$now\" and $kept" "$e: the new printer's process does not set $key to $now"
    check $e-dropped "ev[\"MakerSettingsKept\"][0][\"not_kept_values\"].get(\"$key\") == {\"maker\": \"$saved\", \"now\": \"$now\"} and \"$key\" in r[\"settings_replaced_by_presets\"]" \
        "$e: a maker's setting the printer change replaced ($key) was not reported"
    # result.json states both values, for the run and for the plate, of every
    # setting it names as replaced; the used one is the G-code's.
    check $e-dropped "all({\"key\": \"$key\", \"file_value\": \"$saved\", \"used_value\": \"$now\"} in x[\"settings_replaced_values\"] and [v[\"key\"] for v in x[\"settings_replaced_values\"]] == x[\"settings_replaced_by_presets\"] and all(v[\"file_value\"] is not None and v[\"used_value\"] not in (None, v[\"file_value\"]) for v in x[\"settings_replaced_values\"]) for x in (r, r[\"sliced_plates\"][0]))" \
        "$e: the result does not state the old and the new value of a replaced setting"
    # On the project's own printer nothing replaced it.
    run $e-same "$bin" $e-preset-value.3mf
    check $e-same "rc == 0 and g.get(\"$key\") == \"$saved\" and \"$key\" not in r[\"settings_replaced_by_presets\"]" \
        "$e: a maker's setting that printed was reported as replaced ($key)"
    pass "$e reports a maker's setting the load took off the changed list"
}
# A filament value for which the new printer's preset only adds a value for
# another nozzle variant (21 becomes 21,29) printed as the file states it and is
# not reported; one whose own variant prints with another value is.
variant_case() {   # NAME BINARY
    local e=$1 bin=$2
    # A project saved for the X1 Carbon by this command line states the standard
    # nozzle's values only; the fixture states both nozzles' values.
    run $e-variant-one "$bin" cube.stl --printer-preset "Bambu Lab X1 Carbon 0.4 nozzle" --export-3mf one.3mf
    python3 - "$e" <<'PYEOF'
import json, sys, zipfile
e = sys.argv[1]
one = e + "-variant-one/out/one.3mf"
key = "filament_max_volumetric_speed"
for src, name, stated, value in ((one, "same", 1, None), (one, "other", 1, ["17"]), ("maker.3mf", "second", 2, ["21", "17"])):
    with zipfile.ZipFile(src) as zin, zipfile.ZipFile("%s-variant-%s.3mf" % (e, name), "w", zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename == "Metadata/project_settings.config":
                d = json.loads(data)
                assert len(d[key]) == stated, d[key]
                d[key] = value or d[key]
                data = json.dumps(d, indent=4).encode("utf-8")
            zout.writestr(item, data)
PYEOF
    run $e-variant-same "$bin" $e-variant-same.3mf --printer-preset "$A1M"
    check $e-variant-same 'rc == 0 and g.get("filament_max_volumetric_speed", "").count(",") == 1 and "filament_max_volumetric_speed" not in r["settings_replaced_by_presets"] and "filament_retraction_length" not in r["settings_replaced_by_presets"]' \
        "$e: a value the new printer's preset only adds a nozzle variant to was reported as replaced"
    local stated='[v["file_value"] for v in r["settings_replaced_values"] if v["key"] == "filament_max_volumetric_speed"]'
    run $e-variant-other "$bin" $e-variant-other.3mf --printer-preset "$A1M"
    check $e-variant-other "rc == 0 and $stated == [\"17\"]" "$e: a replaced value was not reported beside an added nozzle variant"
    run $e-variant-second "$bin" $e-variant-second.3mf --printer-preset "$A1M"
    check $e-variant-second "rc == 0 and $stated == [\"21,17\"]" "$e: a value replaced in one of two nozzle variants was not reported"
    pass "$e reports a filament value the preset replaced, not one it adds a nozzle variant to"
}
variant_case bambu "$B"
dropped_case bambu "$B" "$A1M" elefant_foot_compensation 0.15 0
[ -z "$O" ] || dropped_case orca "$O" "$A1M" elefant_foot_compensation 0.15 0
[ -z "$S" ] || dropped_case snapmaker "$S" "$U1" enable_arc_fitting 1 0

# --- 2. a two-colour project on a big bed, with the tower far right --------
# Made by the BambuStudio engine for an H2D (350 mm wide, two nozzles): the
# cube's sparse infill prints in filament 2, so both filaments are used.
H2D="Bambu Lab H2D 0.4 nozzle"
run h2d-make "$B" cube.stl --printer-preset "$H2D" --filament-preset "Bambu PLA Basic @BBL H2D" \
    --filament-preset "Bambu PLA Basic @BBL H2D" --export-3mf h2d.3mf
[ "$(cat h2d-make/rc)" = 0 ] || { show h2d-make; fail "the two-filament H2D project was not made"; }
python3 - <<'PYEOF'
import json, zipfile
def variant(dst, colours, tower, listed, tower_at=("300", "250")):
    with zipfile.ZipFile("h2d-make/out/h2d.3mf") as zin, zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename == "Metadata/slice_info.config":
                continue
            if item.filename == "Metadata/project_settings.config":
                d = json.loads(data)
                d.update({"sparse_infill_filament": "2", "enable_prime_tower": tower,
                          "wipe_tower_x": [tower_at[0]], "wipe_tower_y": [tower_at[1]], "filament_colour": colours})
                diff = list(d.get("different_settings_to_system") or [""])
                diff[0] = ";".join(listed)
                d["different_settings_to_system"] = diff
                data = json.dumps(d, indent=4).encode("utf-8")
            zout.writestr(item, data)
variant("two-colours.3mf", ["#FF0000", "#0000FF"], "1", ["sparse_infill_filament"])
variant("tower-left.3mf", ["#FF0000", "#0000FF"], "1", ["sparse_infill_filament"], ("15", "250"))
variant("one-colour.3mf", ["#FF0000", "#FF0000"], "1", ["sparse_infill_filament"])
variant("tower-off.3mf", ["#FF0000", "#0000FF"], "0", ["sparse_infill_filament", "enable_prime_tower"])
PYEOF
P1S="Bambu Lab P1S 0.4 nozzle"
P1S_FIL="Bambu PLA Basic @BBL P1S 0.4 nozzle"
to_p1s=(--printer-preset "$P1S" --process-preset "0.20mm Standard @BBL X1C" --filament-preset "$P1S_FIL" --filament-preset "$P1S_FIL")
tower_inside='float(g["wipe_tower_x"].split(",")[0]) + float(g.get("prime_tower_width", "35")) <= 256 and float(g["wipe_tower_y"].split(",")[0]) <= 256'

run colours "$B" two-colours.3mf "${to_p1s[@]}"
check colours "$with_presets" "two colours of one preset: the slice for the P1S failed"
check colours 'g.get("enable_prime_tower") == "1" and "PrimeTowerOffOneFilament" not in tags' \
    "two colours of one filament preset turned the prime tower off"
check colours 'used() == [1, 2]' "two colours of one preset: both filaments were not used"
check colours "$tower_inside" "the prime tower was left outside the P1S bed"
pass "two colours of one preset keep the prime tower, inside the new bed"

# A square frame, 240 mm outside and 220 mm inside, 4 mm high.
python3 - <<'PYEOF'
ring = [(0, 0), (240, 0), (240, 240), (0, 240)], [(10, 10), (230, 10), (230, 230), (10, 230)]
faces = []
def quad(a, b, c, d): faces.extend([(a, b, c), (a, c, d)])
for i in range(4):
    j = (i + 1) % 4
    (o1, o2), (i1, i2) = [(r[i], r[j]) for r in ring]
    quad(o1 + (0,), o2 + (0,), o2 + (4,), o1 + (4,))
    quad(i2 + (0,), i1 + (0,), i1 + (4,), i2 + (4,))
    quad(o1 + (4,), o2 + (4,), i2 + (4,), i1 + (4,))
    quad(o2 + (0,), o1 + (0,), i1 + (0,), i2 + (0,))
with open("frame.stl", "w") as f:
    f.write("solid f\n")
    for t in faces:
        f.write("facet normal 0 0 0\nouter loop\n" + "".join("vertex %g %g %g\n" % p for p in t) + "endloop\nendfacet\n")
    f.write("endsolid f\n")
PYEOF
# A prime tower wider than the bed: the move onto the bed centres the cube and
# the tower together, which pushes the cube off it. The cube is not the cause.
tower_case() {   # NAME BINARY ARGS...
    local e=$1 bin=$2; shift 2
    run $e-bigtower "$bin" two-colours.3mf "$@" --prime-tower-width 400
    check $e-bigtower 'rc not in (0, None) and "PrimeTowerDoesNotFit" in tags and "The prime tower takes 4" in r["error_string"]' \
        "$e: a prime tower wider than the bed is not what the refusal names"
    check $e-bigtower 'all(w in r["error_string"] for w in ("prime_tower_width", "enable_prime_tower", "the bed is ")) and "cube" not in r["error_string"] and "nothing to slice" not in r["error_string"]' \
        "$e: the refusal of a prime tower wider than the bed does not name its settings, or blames an object"
    # The same tower beside a cube that stays on the bed. Snapmaker Orca checks
    # no toolpath against the bed: the run says it. The others fail on the
    # tower's own moves, and no other place would help.
    if [ $e = snapmaker ]; then
        run $e-bigtower-on "$bin" cube.stl cube.stl --load-filament-ids 1,2 "$@" --prime-tower-width 400
        check $e-bigtower-on 'rc == 0 and "The prime tower takes 4" in ev["PrimeTowerDoesNotFit"][0]["message"] and any(w["tag"] == "PrimeTowerDoesNotFit" for w in r["sliced_plates"][0]["warnings"])' \
            "$e: a prime tower wider than the bed was sliced without a word"
        # A tower wider than the bed that fits across it, turned.
        run $e-turned "$bin" cube.stl cube.stl --load-filament-ids 1,2 "$@" --prime-tower-width 300 --wipe-tower-rotation-angle 45
        check $e-turned 'r is not None and "PrimeTowerDoesNotFit" not in tags and "The prime tower takes" not in r["error_string"]' \
            "$e: a prime tower that fits across the bed was called too big"
        # A tower with its place inside a hollow object fits.
        run $e-frame "$bin" frame.stl "$@" --sparse-infill-filament 2 --wipe-tower-x 110 --wipe-tower-y 110
        check $e-frame 'rc == 0 and used() == [1, 2] and g.get("enable_prime_tower") == "1" and "PrimeTowerDoesNotFit" not in tags' \
            "$e: a prime tower that fits inside an object was called too big"
        pass "$e names a prime tower too big for the bed"
        return
    fi
    run $e-bigtower-on "$bin" tower-left.3mf "$@" --prime-tower-width 400
    check $e-bigtower-on 'rc not in (0, None) and "The prime tower takes 4" in r["error_string"] and "prime_tower_width" in r["error_string"] and "--wipe-tower-x" not in r["error_string"]' \
        "$e: a prime tower wider than the bed was to be moved, not made smaller"
    pass "$e names a prime tower too big for the bed"
}
tower_case bambu "$B" "${to_p1s[@]}" --prime-tower-rib-wall=0
[ -z "$O" ] || tower_case orca "$O" "${to_p1s[@]}" --wipe-tower-wall-type rectangle
[ -z "$S" ] || tower_case snapmaker "$S" --printer-preset "$U1" --process-preset "0.20mm Standard @Snapmaker U1 (0.4 nozzle)" \
    --filament-preset "Snapmaker PLA Basic @U1" --filament-preset "Snapmaker PLA Basic @U1" --wipe-tower-wall-type rectangle

run onecolour "$B" one-colour.3mf "${to_p1s[@]}"
check onecolour "$with_presets and g.get(\"enable_prime_tower\") == \"0\" and \"PrimeTowerOffOneFilament\" in tags" \
    "one colour in every slot did not turn the prime tower off"
pass "one colour in every slot turns the prime tower off"

# The maker turned the tower off on a two-nozzle printer; the P1S has one.
run toweroff "$B" tower-off.3mf --printer-preset "$P1S"
check toweroff "$with_presets and g.get(\"enable_prime_tower\") == \"1\"" \
    "a maker's prime tower off carried from a two-nozzle printer to a one-nozzle printer"
check toweroff '"enable_prime_tower" in ev["MakerSettingsKept"][0]["not_kept"] and "enable_prime_tower" in r["settings_replaced_by_presets"]' \
    "the prime tower setting that did not stay was not reported"
check toweroff "$tower_inside" "the prime tower was left outside the P1S bed after the printer change"
pass "the prime tower follows the new printer across a change of extruder count"

# --import-positions turns the prime tower on for the run, as the official
# sets it in the print config every plate is sliced with: with --slice 0 the
# plate is sliced in its own call after the positions are read, and the
# tower stays on there.
printf '%s' '{"type": "bbs_arrange_config", "plates": [{"plate_index": 0, "objects": [], "prime_tower": {"enabled": true}}]}' > tower-on.json
mkdir -p tower-import
set +e
"$B" tower-off.3mf --import-positions tower-on.json --slice 0 --outputdir tower-import/out > tower-import/stdout 2> tower-import/stderr
echo $? > tower-import/rc
set -e
check tower-import 'rc == 0 and g.get("enable_prime_tower") == "1" and "PositionsImported" in tags' \
    "the prime tower the positions file turned on was off when the plate was sliced"
# The tower's place the file gives is the project's: --export-settings
# writes it.
printf '%s' '{"type": "bbs_arrange_config", "plates": [{"plate_index": 0, "objects": [], "prime_tower": {"position_x": 123.5, "position_y": 98.25}}]}' > tower-place.json
run tower-place "$B" tower-off.3mf --import-positions tower-place.json --export-settings tower-place-settings.json
check tower-place 'rc == 0 and [float(json.load(open("tower-place-settings.json"))[k][0]) for k in ("wipe_tower_x", "wipe_tower_y")] == [123.5, 98.25]' \
    "the prime tower's place from the positions file was not in the exported settings"
pass "--import-positions turns the prime tower on for every plate it slices"

# --import-positions with --slice 1 on a two-plate project slices plate 1
# only, as the official slices only the plate it names.
python3 - <<'PYEOF'
import zipfile
with zipfile.ZipFile("base.3mf") as zin, zipfile.ZipFile("two-plates.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/model_settings.config":
            text = data.decode("utf-8")
            assert text.count("</plate>") == 1
            text = text.replace("</plate>", '</plate>\n  <plate>\n    <metadata key="plater_id" value="2"/>\n'
                                '    <metadata key="plater_name" value=""/>\n    <metadata key="locked" value="false"/>\n  </plate>')
            data = text.encode("utf-8")
        zout.writestr(item, data)
PYEOF
printf '%s' '{"type": "bbs_arrange_config", "plate_count": 2, "plates": []}' > two-plates-positions.json
run import-plate1 "$B" two-plates.3mf --import-positions two-plates-positions.json
check import-plate1 'rc == 0 and "PositionsImported" in tags and [p.get("id") for p in r.get("sliced_plates", [])] == [1]' \
    "--import-positions with --slice 1 did not slice plate 1 alone"
pass "--import-positions keeps the plate --slice names"

# --old-to-new-filament-map: the two filaments of the H2D project both go to
# one new filament, given by its colour, its mixed flag and its preset file.
run remap-set "$B" cube.stl --printer-preset "$H2D" --export-settings remap-all.json
python3 - <<'PYEOF'
import json
d = json.load(open("remap-all.json", encoding="utf-8"))
f = {k: (v[:1] if isinstance(v, list) else v) for k, v in d.items() if k.startswith("filament_") and k != "filament_settings_id"}
f.update({"type": "filament", "from": "system", "name": "Remap Filament", "filament_id": "GFL99"})
json.dump(f, open("remap-fil.json", "w"), indent=1)
PYEOF
run remap "$B" h2d-make/out/h2d.3mf --old-to-new-filament-map 1,1 --filament-colour "#FF0000" --filament-is-mixed=0 \
    --load-filaments remap-fil.json
check remap 'rc == 0 and "FilamentRemapRefused" not in tags and g.get("filament_colour") == "#FF0000"' \
    "--old-to-new-filament-map with its new colour was refused or did not print one filament"
pass "--old-to-new-filament-map takes the new colours the run gives"

# --- 2b. the old printer's nozzles and plate maps stay with the old printer --
# An H2C holds seven nozzles: one, and a rack of six. Its project sliced for
# the two-nozzle H2D takes the H2D's nozzles, as the app does (a project's
# nozzles count only on the printer model they were saved for,
# NozzleInventory.cpp 461-471 at 56a57d0). Kept, the engine planned the prime
# tower for seven nozzles on a printer with two, and the run aborted.
H2C="Bambu Lab H2C 0.4 nozzle"
run h2c-make "$B" cube.stl --printer-preset "$H2C" --filament-preset "Bambu PLA Basic @BBL H2C" \
    --filament-preset "Bambu PLA Basic @BBL H2C" --export-3mf h2c.3mf
[ "$(cat h2c-make/rc)" = 0 ] || { show h2c-make; fail "the H2C project was not made"; }
run h2c-h2d "$B" h2c-make/out/h2c.3mf --printer-preset "$H2D"
check h2c-h2d 'rc == 0 and g.get("extruder_nozzle_count") == "1,1"' \
    "an H2C project kept its seven nozzles on the two-nozzle H2D"
check h2c-h2d '"ProjectNozzlesFitToPrinter" in tags' "the change of nozzles was not reported"
pass "an H2C project takes the H2D's nozzles"

# A project the desktop saved keeps one value per nozzle variant (Standard and
# High Flow on each extruder), where this engine's H2C preset may hold more
# variants. The print keeps each extruder's own variant, so a list that only
# lost the other variants printed the file's value and is not reported as
# replaced. A value the presets did replace still is.
python3 - <<'PYEOF'
import json, zipfile
with zipfile.ZipFile("h2c-make/out/h2c.3mf") as zin, zipfile.ZipFile("h2c-variants.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/slice_info.config":
            continue
        if item.filename == "Metadata/project_settings.config":
            d = json.loads(data)
            std = d["outer_wall_speed"][0]
            d.update({"print_extruder_id": ["1", "1", "2", "2"],
                      "print_extruder_variant": ["Direct Drive Standard", "Direct Drive High Flow"] * 2,
                      "outer_wall_speed": [std, "321", std, "321"],
                      "gap_infill_speed": ["77", "150", "77", "150"]})
            data = json.dumps(d, indent=4).encode("utf-8")
        zout.writestr(item, data)
PYEOF
run h2c-variants "$B" h2c-variants.3mf
check h2c-variants 'rc == 0 and g.get("outer_wall_speed") == "200,200" and g.get("gap_infill_speed") != "77,77"' \
    "the H2C project with per-variant values did not print each extruder's Standard value"
check h2c-variants '"outer_wall_speed" not in r["settings_replaced_by_presets"]' \
    "a per-variant list that only lost its other variants was reported as replaced by the presets"
check h2c-variants '"gap_infill_speed" in r["settings_replaced_by_presets"]' \
    "a per-variant value the presets replaced was not reported"
pass "a per-variant list is compared with what printed after it is narrowed to the printed variants"

# A plate saved in Manual with both filaments on extruder 2, sliced for a
# printer with one extruder: every filament goes to extruder 1 and the plate's
# own map is dropped, as the app does (PartPlate::on_extruder_count_changed,
# PartPlate.cpp 4371-4384 at 56a57d0). Kept, the run aborted.
python3 - <<'PYEOF'
import copy, re, zipfile
def plate_key(text, key, value):
    pattern = re.compile(r'(<metadata key="%s" value=")[^"]*(")' % key)
    if pattern.search(text):
        return pattern.sub(lambda m: m.group(1) + value + m.group(2), text, count=1)
    return text.replace("<plate>", '<plate>\n    <metadata key="%s" value="%s"/>' % (key, value), 1)
with zipfile.ZipFile("h2d-make/out/h2d.3mf") as zin, zipfile.ZipFile("manual-plate.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/slice_info.config":
            continue
        if item.filename == "Metadata/model_settings.config":
            text = data.decode("utf-8")
            assert "<plate>" in text
            text = plate_key(plate_key(text, "filament_map_mode", "Manual"), "filament_maps", "2 2")
            data = text.encode("utf-8")
        zout.writestr(copy.copy(item), data)
PYEOF
run manual-plate "$B" manual-plate.3mf --printer-preset "$P1S"
check manual-plate 'rc == 0 and g.get("filament_map") == "1,1" and g.get("filament_map_mode") == "Auto For Flush"' \
    "a plate's filaments stayed on extruder 2 on a printer with one extruder"
# The same when the run also writes a project (the plate step then has the
# run's own settings at hand, which are the new printer's).
run manual-plate-export "$B" manual-plate.3mf --printer-preset "$P1S" --export-3mf manual-out.3mf
check manual-plate-export 'rc == 0 and g.get("filament_map") == "1,1" and g.get("filament_map_mode") == "Auto For Flush"' \
    "a plate's filaments stayed on extruder 2 on a printer with one extruder, in a run that exports a project"
pass "a plate's own filament map does not go to a printer with one extruder"

# --- 3. a project for a printer the engine does not have -------------------
# Snapmaker Orca ships no Bambu Lab H2D.
if [ -n "$S" ]; then
    run foreign "$S" two-colours.3mf --printer-preset "$U1"
    check foreign "$with_presets and g.get(\"printer_settings_id\").strip('\"') == \"$U1\"" \
        "an H2D project was not sliced for the U1 on Snapmaker Orca"
    check foreign '"ProjectPrinterNotInEngine" in tags and "PrinterModelNotInEngine" not in tags' \
        "the H2D project for the U1 did not say its own printer is not in this engine"
    check foreign 'g.get("sparse_infill_filament") == "2"' "the H2D project for the U1 lost the maker's setting"
    run foreign-asis "$S" two-colours.3mf
    check foreign-asis 'rc != 0 and "PrinterModelNotInEngine" in tags' \
        "an H2D project with no printer named was not refused on Snapmaker Orca"
    pass "snapmaker slices a project for a printer it does not have, for the printer the run names"
fi

# The other way round: a Snapmaker Orca project for the U1, sent to the
# BambuStudio engine for a Bambu Lab printer. Bambu Studio reads the settings
# of a Bambu Studio project only; of another app's project it takes the
# geometry, the colours and each object's own settings and filament, and slices
# with the presets selected, as this run does with the presets it names. What
# the project's settings held is named (ProjectSettingsNotRead). The object
# prints in filament 2, so the run has a second filament for it. With no
# printer named the run is refused and names the binary that reads the
# project.
if [ -n "$S" ]; then
    run u1-make "$S" cube.stl --printer-preset "$U1" --filament-preset "Snapmaker PLA Basic @U1" \
        --filament-preset "Snapmaker PLA Basic @U1" --load-filament-ids 2 --export-3mf u1.3mf
    [ "$(cat u1-make/rc)" = 0 ] || { show u1-make; fail "the U1 project was not made"; }
    run u1-on-bambu "$B" u1-make/out/u1.3mf --printer-preset "$A1M" --process-preset "0.20mm Standard @BBL A1M"
    check u1-on-bambu "$with_presets and g.get(\"printer_settings_id\").strip('\"') == \"$A1M\"" \
        "a Snapmaker Orca project was not sliced for the A1 mini on the BambuStudio engine"
    check u1-on-bambu '"ProjectSettingsNotRead" in tags and "PrinterModelNotInEngine" not in tags and ev["ProjectSettingsNotRead"][0]["printer_settings_id"] == "Snapmaker U1 (0.4 nozzle)"' \
        "the run did not name the U1 project's settings it does not keep"
    check u1-on-bambu 'used() == [2] and "FilamentsAddedForModel" in tags' \
        "the U1 project's object did not keep its filament 2 on the BambuStudio engine"
    # The filament the run added for the object: Bambu Studio works out its
    # flush volumes from its colour when it adds it (add_custom_filaments,
    # Plater.cpp 7416-7422 at 7aff212), the same numbers the official command
    # line gives those two filaments and colours.
    flush_reference u1-on-bambu-flush u1-on-bambu
    python3 flush.py u1-on-bambu u1-on-bambu-flush || fail "the added filament's flush volumes are not the ones its colour gives"
    run u1-on-bambu-default "$B" u1-make/out/u1.3mf --printer-preset "$A1M"
    check u1-on-bambu-default "$with_presets" "a Snapmaker Orca project with only a printer named was not sliced on the BambuStudio engine"
    run u1-on-bambu-asis "$B" u1-make/out/u1.3mf
    check u1-on-bambu-asis 'rc not in (0, None) and "slicer_cli-snapmaker" in r["error_string"] and "--printer-preset" in r["error_string"]' \
        "a Snapmaker Orca project with no printer named was not refused with the binary that reads it"
    # The app is read the same when the model is larger than a member is read
    # whole (64 MiB): here a 65 MiB comment after the meshes.
    python3 - <<'PYEOF'
import zipfile
with zipfile.ZipFile("u1-make/out/u1.3mf") as zin, zipfile.ZipFile("u1-big.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "3D/3dmodel.model":
            at = data.rindex(b"</model>")
            data = data[:at] + b"<!--" + b"x" * (65 * 1024 * 1024) + b"-->\n" + data[at:]
        zout.writestr(item, data)
PYEOF
    run u1-big-asis "$B" u1-big.3mf
    check u1-big-asis 'rc not in (0, None) and "slicer_cli-snapmaker" in r["error_string"]' \
        "a Snapmaker Orca project with a model over 64 MiB was taken for a Bambu Studio project"
    # A project with a mixed filament, given alone: as Bambu Studio 2.9.2
    # opens it, the run takes the project's two filaments in their colours
    # (filament 2 is PETG: a PETG preset of the A1 mini replaces the run's PLA
    # there) and makes the mix after them as filament 3, which the object
    # prints in. A project without one names no mix.
    python3 - <<'PYEOF'
import json, re, zipfile
with zipfile.ZipFile("u1-make/out/u1.3mf") as zin, zipfile.ZipFile("u1-mixed.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/project_settings.config":
            d = json.loads(data)
            assert len(d["filament_colour"]) == 2, d["filament_colour"]
            d["filament_colour"] = ["#ff0000", "#0000FF"]
            d["filament_type"] = ["PLA", "PETG"]
            d["mixed_filament_definitions"] = "1,2,1,1,50"
            data = json.dumps(d, indent=4).encode("utf-8")
        if item.filename == "Metadata/model_settings.config":
            data, n = re.subn(rb'(<metadata key="extruder" value=")2(")', rb"\g<1>3\g<2>", data)
            assert n >= 1, n
        zout.writestr(item, data)
PYEOF
    run u1-mixed "$B" u1-mixed.3mf --printer-preset "$A1M"
    check u1-mixed "$with_presets and \"MixedFilamentsTakenFromProject\" in tags and \"FilamentsAddedForModel\" not in tags" \
        "another app's project with a mixed filament did not take its filaments and mix"
    check u1-mixed 'g.get("filament_colour", "").split(";")[:2] == ["#FF0000", "#0000FF"] and len(g["filament_colour"].split(";")) == 3' \
        "the project's colours were not the run's two filaments, with the mix as a third"
    check u1-mixed 'g.get("filament_type", "").split(";") == ["PLA", "PETG", "PLA"]' \
        "the filaments did not take the project's materials, the mix its first component's"
    check u1-mixed 'g.get("filament_is_mixed", "").replace(";", ",") == "0,0,1" and g.get("filament_mixed_components", "").split(";")[2] == "1,2"' \
        "filament 3 was not the project's mix of filaments 1 and 2"
    check u1-mixed 'used() == [1, 2]' "the object did not print in the mix's two filaments"
    # The two physical filaments' flush volumes follow their new colours and
    # materials (Plater.cpp 9921-9930): the numbers the official command line
    # gives the same two filaments; the mix has none of its own.
    flush_reference u1-mixed-flush u1-mixed 2
    python3 flush.py u1-mixed u1-mixed-flush || fail "the project's filaments' flush volumes are not the ones their colours give"
    check u1-mixed '"1 mixed filament(s)" in ev["ProjectSettingsNotRead"][0]["message"] and "kept" in ev["ProjectSettingsNotRead"][0]["message"]' \
        "the run did not say it kept the project's mixed filament"
    # With another file in the run the project is not opened alone: no mix.
    run u1-mixed-two "$B" u1-mixed.3mf cube.stl --printer-preset "$A1M"
    check u1-mixed-two '"MixedFilamentsTakenFromProject" not in tags' \
        "a project given with another file took its mixed filaments"
    check u1-on-bambu '"MixedFilamentsTakenFromProject" not in tags and "mixed filament" not in ev["ProjectSettingsNotRead"][0]["message"]' \
        "a project with no mixed filament was said to have one"
    pass "bambu slices another app's project for the printer the run names, and says what it does not keep"
fi

# A Bambu Studio project is one by its Application as an XML reader reads it:
# single quotes and spaces around "=" are the same attribute.
python3 - <<'PYEOF'
import re, zipfile
with zipfile.ZipFile("maker.3mf") as zin, zipfile.ZipFile("quoted.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "3D/3dmodel.model":
            data, n = re.subn(rb'<metadata name="Application">', rb"<metadata name = 'Application'>", data)
            assert n == 1
        zout.writestr(item, data)
PYEOF
run quoted "$B" quoted.3mf --printer-preset "$A1M"
check quoted "$with_presets and \"ProjectSettingsNotRead\" not in tags and $kept" \
    "a Bambu Studio project with a single-quoted Application was taken for another app's project"
pass "bambu reads its own project whatever quotes its Application uses"

# The two Orca apps load each other's projects as projects, settings and
# plates: OrcaSlicer reads a Snapmaker Orca project, and Snapmaker Orca one
# whose Application is "OrcaSlicer-...". Each loader flags only the
# Application names it knows, so such a project used to lose the printer
# change and was refused. (OrcaSlicer itself writes "BambuStudio-...", which
# both loaders know.) The Snapmaker
# project states nozzle_volume_type "standard", a value OrcaSlicer does not
# have, so that run names --allow-substitution, as for any such value.
if [ -n "$S" ] && [ -n "$O" ]; then
    run u1-on-orca "$O" u1-make/out/u1.3mf --printer-preset "$A1M" --allow-substitution
    check u1-on-orca "$with_presets and g.get(\"printer_settings_id\").strip('\"') == \"$A1M\" and used() == [2]" \
        "a Snapmaker Orca project was not sliced for the A1 mini on the OrcaSlicer engine"
    K1="Creality K1 (0.4 nozzle)"
    run k1-make "$O" cube.stl --printer-preset "$K1" --export-3mf k1.3mf
    [ "$(cat k1-make/rc)" = 0 ] || { show k1-make; fail "the K1 project was not made"; }
    python3 - <<'PYEOF'
import re, zipfile
with zipfile.ZipFile("k1-make/out/k1.3mf") as zin, zipfile.ZipFile("k1-orca.3mf", "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "3D/3dmodel.model":
            data = re.sub(rb'(<metadata name="Application">)[^<]*', rb"\g<1>OrcaSlicer-2.3.0", data)
        zout.writestr(item, data)
PYEOF
    run k1-on-snap "$S" k1-orca.3mf --printer-preset "$U1"
    check k1-on-snap "$with_presets and g.get(\"printer_settings_id\").strip('\"') == \"$U1\"" \
        "an OrcaSlicer project was not sliced for the U1 on the Snapmaker Orca engine"
    pass "the OrcaSlicer and Snapmaker Orca engines slice each other's projects for the printer the run names"
fi

[ "$FAILS" = 0 ] || { echo "$FAILS check(s) failed"; exit 1; }
echo "PASS: printer change"
