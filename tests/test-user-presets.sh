#!/usr/bin/env bash
# A person's own presets (--user-presets), on every packaged engine:
#   - a folder of preset files: a process that inherits a system process, a
#     process that inherits that user process (the child sorts first), a
#     filament that inherits a system filament; all three picked by name and
#     sliced with every parent's values;
#   - a desktop export archive (.zip) of a filament preset;
#   - --list-presets lists them, marked as user presets;
#   - a preset whose parent is in neither the engine's profiles nor the
#     --user-presets is refused (-5) with a sentence naming the preset, the
#     parent and --user-presets; so is such a file given with --process or
#     --load-settings, which used to slice with the parent's keys at the
#     engine defaults;
#   - a user preset with a system preset's name: the system preset is used and
#     an event names both;
#   - a --load-settings file that inherits a user preset is read over it;
#   - a --config file without "type" is the kind of the one preset id it holds,
#     so an unknown parent is refused there too;
#   - a preset name the desktop app does not allow (a path in it) is refused;
#   - a duplicate in an archive is not imported over the preset kept;
#   - --layout-plan writes the same one JSON document with --user-presets;
#   - an OrcaSlicer bundle's preset is picked by its own name;
#   - a user printer preset with a round bed: a model near its edge is in the
#     exported 3MF's plate picture (the plate's box is every point's, not the
#     box of points 0 and 2 that a rectangle's corners give);
#   - a user preset at <outputdir>/result.json, as a file or in a folder, is
#     not written over by the run's result.json, also when an earlier
#     --user-presets input or the command line is refused.
# Usage: tests/test-user-presets.sh /path/to/slicer_cli[.exe] /path/to/slicer_cli-orcaslicer[.exe] /path/to/slicer_cli-snapmaker[.exe]
set -euo pipefail
export PYTHONIOENCODING=utf-8 PYTHONUTF8=1

abs() { echo "$(cd "$(dirname "$1")" && pwd -P)/$(basename "$1")"; }
BINS=()
for b in "${@:?usage: $0 slicer_cli slicer_cli-orcaslicer slicer_cli-snapmaker}"; do BINS+=("$(abs "$b")"); done
WORKDIR="$(mktemp -d)"
[ -n "${KEEP_WORKDIR:-}" ] && echo "work directory: $WORKDIR" || trap 'rm -rf "$WORKDIR"' EXIT
cd "$WORKDIR"
# On Windows the binaries read native paths in ';' lists: give them D:/... form.
native() { case "$(uname -s)" in MINGW*|MSYS*|CYGWIN*) cygpath -m "$1";; *) echo "$1";; esac; }

FAILS=0
fail() { echo "FAIL: $*"; FAILS=$((FAILS + 1)); }
pass() { echo "PASS: $*"; }
run() {   # run NAME BINARY ARGS... : a --slice 1 run into NAME/out
    local name=$1; shift
    mkdir -p "$name"
    set +e
    "$@" --slice 1 --outputdir "$name/out" > "$name/stdout" 2> "$name/stderr"
    echo $? > "$name/rc"
    set -e
}
show() { tail -n 6 "$1/stderr"; grep '^\[\[SLICER_EVENT\]\]' "$1/stdout" | grep -v -e engine_log -e '"progress"' | tail -n 4 || true; }

# check NAME 'python expression over r (result.json), g (G-code settings), ev (events by tag)' MESSAGE
cat > check.py <<'PYEOF'
import json, os, re, sys
name, expr = sys.argv[1], sys.argv[2]
r = {}
if os.path.exists(name + "/out/result.json"):
    r = json.load(open(name + "/out/result.json", encoding="utf-8"))
g = {}
if os.path.exists(name + "/out/plate_1.gcode"):
    for line in open(name + "/out/plate_1.gcode", encoding="utf-8", errors="replace"):
        m = re.match(r"^; ([a-z0-9_]+) = (.*)$", line.rstrip("\r\n"))
        if m:
            g[m.group(1)] = m.group(2).strip().strip('"')
ev = {}
for line in open(name + "/stdout", encoding="utf-8", errors="replace"):
    if line.startswith("[[SLICER_EVENT]] "):
        e = json.loads(line[len("[[SLICER_EVENT]] "):])
        ev.setdefault(e.get("tag"), []).append(e)
rc = r.get("return_code")
err = r.get("error_string") or ""
if not eval(expr):
    print("  %s: not true: %s" % (name, expr))
    print("  rc=%r error=%r" % (rc, err[:400]))
    print("  tags=%s" % sorted(t for t in ev if t))
    sys.exit(1)
PYEOF
check() { if python3 check.py "$1" "$2"; then pass "$3"; else show "$1"; fail "$3"; fi; }

A1M="Bambu Lab A1 mini 0.4 nozzle"
PROC="0.20mm Standard @BBL A1M"
FIL="Bambu PLA Basic @BBL A1M"

python3 - "$PROC" "$FIL" "$A1M" <<'PYEOF'
import json, math, os, sys, zipfile
proc, fil, printer = sys.argv[1:4]
def box(path, s, h, x0=0, y0=0):
    v = [(x0 + x, y0 + y, z) for z in (0, h) for y in (0, s) for x in (0, s)]
    f = [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)]
    with open(path, "w") as o:
        o.write("solid t\n")
        for a, b, c in f:
            o.write("facet normal 0 0 0\nouter loop\n")
            for i in (a, b, c): o.write("vertex %g %g %g\n" % v[i])
            o.write("endloop\nendfacet\n")
        o.write("endsolid t\n")
box("cube.stl", 20, 20)
def preset(kind, name, inherits, **keys):
    d = {"name": name, "from": "User", "inherits": inherits, "version": "2.0.0.0"}
    d[{"process": "print_settings_id", "filament": "filament_settings_id", "machine": "printer_settings_id"}[kind]] = \
        [name] if kind == "filament" else name
    d.update(keys)
    return d
def write(path, d):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    json.dump(d, open(path, "w"), indent=1)
# The folder, as the desktop keeps a user's presets (user/default/<kind>/).
# The child's file sorts before its parent's: the import must take the parent first.
write("mine/process/A child.json", preset("process", "My Child Process", "My Base Process", sparse_infill_density="33%"))
write("mine/process/B base.json", preset("process", "My Base Process", proc, wall_loops="5"))
write("mine/filament/my pla.json", preset("filament", "My PLA 215", fil, nozzle_temperature=["215"], filament_id="GFA00"))
write("mine/notes.txt", {"not": "a preset"})
# A desktop export of one filament preset.
with zipfile.ZipFile("export.zip", "w") as z:
    z.writestr("filament/My PETG 245.json", json.dumps(preset("filament", "My PETG 245", fil, nozzle_temperature=["245"], filament_id="GFA00")))
# A preset whose parent exists nowhere.
write("orphan/process.json", preset("process", "Orphan Process", "Nobody's Process", wall_loops="3"))
# A user preset with a system preset's name.
write("clash/process.json", preset("process", proc, proc, wall_loops="7"))
# Settings files that name a user preset as their parent.
write("files/process-over-user.json", dict(preset("process", "Over My Base", "My Base Process", sparse_infill_density="44%"), type="process"))
write("files/process-orphan.json", dict(preset("process", "File Orphan", "Nobody's Process", wall_loops="3"), type="process"))
write("files/machine.json", {"type": "machine", "name": "My A1 mini", "from": "User", "inherits": printer, "version": "2.0.0.0"})
# A --config file without "type": a process by its print_settings_id.
write("files/typeless-orphan.json", preset("process", "Typeless Orphan", "Nobody's Process", wall_loops="3"))
# A name with a path in it: the import would save it outside its folder.
write("badname/process.json", preset("process", "../../../escaped-preset", proc, wall_loops="3"))
# The same process given loose and in an archive that also holds its parent:
# the loose one is kept (given first), the archive's is not imported over it.
write("dup/x.json", preset("process", "Dup Child", "Dup Base", sparse_infill_density="22%"))
with zipfile.ZipFile("dup.zip", "w") as z:
    z.writestr("process/base.json", json.dumps(preset("process", "Dup Base", proc, wall_loops="5")))
    z.writestr("process/x.json", json.dumps(preset("process", "Dup Child", "Dup Base", sparse_infill_density="55%")))
# An OrcaSlicer bundle: its presets load as "<_local>/<bundle id>/<name>".
with zipfile.ZipFile("mine.orca_bundle", "w") as z:
    z.writestr("bundle_structure.json", json.dumps({"id": "bundleA", "name": "My Bundle", "version": "1.0"}))
    z.writestr("process/p.json", json.dumps(preset("process", "My Bundle Process", proc, wall_loops="6")))
    z.writestr("printer/m.json", json.dumps(preset("machine", "My Bundle Printer", printer)))
# A round bed of 36 points on the A1 mini's 180 mm square, from (180, 90)
# anticlockwise. Points 0 and 2 bound a sliver at the right edge; the cube
# stands at the left edge.
write("round/machine/round.json", preset("machine", "My Round A1 mini", printer, printable_area=[
    "%gx%g" % (round(90 + 90 * math.cos(math.pi * i / 18), 3), round(90 + 90 * math.sin(math.pi * i / 18), 3)) for i in range(36)]))
box("edge.stl", 20, 20, 15, 80)
PYEOF

MINE="$(native "$WORKDIR/mine")"
for bin in "${BINS[@]}"; do
    e=$(basename "$bin" .exe)
    # 1. A folder: user presets by name, a user parent before its child.
    run $e-folder "$bin" cube.stl --user-presets "$MINE" --printer-preset "$A1M" \
        --process-preset "My Child Process" --filament-preset "My PLA 215"
    check $e-folder 'rc == 0 and g.get("print_settings_id") == "My Child Process" and g.get("wall_loops") == "5" and g.get("sparse_infill_density") == "33%" and g.get("nozzle_temperature", "").split(",")[0] == "215"' \
        "$e: a user process over a user process over a system one, and a user filament, slice by name with every parent's values"
    check $e-folder '"UserPresetsLoaded" in ev and {"My Child Process", "My Base Process", "My PLA 215"} <= {p["name"] for p in ev["UserPresetsLoaded"][0]["presets"]}' \
        "$e: the run says which user presets it loaded"

    # 2. A desktop export archive, with the folder: both inputs count.
    run $e-zip "$bin" cube.stl --user-presets "$MINE" --user-presets "$(native "$WORKDIR/export.zip")" \
        --printer-preset "$A1M" --process-preset "My Base Process" --filament-preset "My PETG 245"
    check $e-zip 'rc == 0 and g.get("nozzle_temperature", "").split(",")[0] == "245" and g.get("wall_loops") == "5"' \
        "$e: a filament from a desktop export archive slices by name"

    # 3. --list-presets lists them, marked as user presets.
    mkdir -p $e-list
    "$bin" --list-presets --printer "$A1M" --user-presets "$MINE" > $e-list/out.json 2> $e-list/stderr || true
    if python3 - $e-list/out.json <<'PYEOF'
import json, sys
d = json.load(open(sys.argv[1], encoding="utf-8"))
assert "My Child Process" in d["processes"] and "My Base Process" in d["processes"], d.get("processes", [])[:5]
assert "My PLA 215" in d["filaments"]
assert {p["name"] for p in d["user_presets"]} == {"My Child Process", "My Base Process", "My PLA 215"}, d["user_presets"]
PYEOF
    then pass "$e: --list-presets lists the user presets"; else fail "$e: --list-presets does not list the user presets"; fi

    # 4. A parent known nowhere is refused, naming the preset, the parent and the flag.
    run $e-orphan "$bin" cube.stl --user-presets "$(native "$WORKDIR/orphan")" --printer-preset "$A1M"
    check $e-orphan 'rc == -5 and "Orphan Process" in err and "Nobody\x27s Process" in err and "--user-presets" in err and "verify" not in err' \
        "$e: a user preset with an unknown parent is refused, naming it, its parent and --user-presets"
    run $e-file-orphan "$bin" cube.stl --printer-preset "$A1M" --process "$(native "$WORKDIR/files/process-orphan.json")"
    check $e-file-orphan 'rc == -5 and "File Orphan" in err and "Nobody\x27s Process" in err' \
        "$e: a --process file with an unknown parent is refused, not sliced at the engine defaults"
    run $e-ls-orphan "$bin" cube.stl --load-settings "$(native "$WORKDIR/files/machine.json");$(native "$WORKDIR/files/process-orphan.json")"
    check $e-ls-orphan 'rc == -5 and "Nobody\x27s Process" in err' \
        "$e: a --load-settings file with an unknown parent is refused"

    # 5. A user preset with a system preset's name: the system preset is used, and said.
    run $e-clash "$bin" cube.stl --user-presets "$(native "$WORKDIR/clash")" --printer-preset "$A1M" --process-preset "$PROC"
    check $e-clash 'rc == 0 and g.get("wall_loops") != "7" and "UserPresetNameClash" in ev and ev["UserPresetNameClash"][0]["name"] == "'"$PROC"'"' \
        "$e: a user preset with a system preset's name gives way to it, with an event"

    # 6. Settings files over a user preset.
    run $e-file-over "$bin" cube.stl --user-presets "$MINE" --printer-preset "$A1M" --process "$(native "$WORKDIR/files/process-over-user.json")"
    check $e-file-over 'rc == 0 and g.get("wall_loops") == "5" and g.get("sparse_infill_density") == "44%"' \
        "$e: a --process file that inherits a user preset is read over it"
    run $e-ls-over "$bin" cube.stl --user-presets "$MINE" \
        --load-settings "$(native "$WORKDIR/files/machine.json");$(native "$WORKDIR/files/process-over-user.json")"
    check $e-ls-over 'rc == 0 and g.get("wall_loops") == "5" and g.get("sparse_infill_density") == "44%"' \
        "$e: a --load-settings file that inherits a user preset is read over it"

    # 7. A --config file without "type" whose parent is known nowhere.
    run $e-config-orphan "$bin" cube.stl --printer-preset "$A1M" --config "$(native "$WORKDIR/files/typeless-orphan.json")"
    check $e-config-orphan 'rc == -5 and "Typeless Orphan" in err and "Nobody\x27s Process" in err' \
        "$e: a --config process file without \"type\" with an unknown parent is refused"

    # 8. A preset name with a path in it is refused.
    run $e-badname "$bin" cube.stl --user-presets "$(native "$WORKDIR/badname")" --printer-preset "$A1M"
    check $e-badname 'rc == -5 and "escaped-preset" in err and "Rename the preset" in err' \
        "$e: a preset name with a path in it is refused"

    # 9. A loose preset kept over its duplicate in an archive that holds its parent.
    run $e-dup "$bin" cube.stl --user-presets "$(native "$WORKDIR/dup/x.json")" --user-presets "$(native "$WORKDIR/dup.zip")" \
        --printer-preset "$A1M" --process-preset "Dup Child"
    check $e-dup 'rc == 0 and g.get("sparse_infill_density") == "22%" and g.get("wall_loops") == "5" and "UserPresetDuplicate" in ev' \
        "$e: the duplicate in an archive is not imported over the preset kept"

    # 10. --layout-plan: the same one JSON document with --user-presets as
    # without. A valid request (schemaVersion, engine, profilesDir,
    # profiles.machine, models), so both runs must succeed: an event printed
    # before the document, or a refusal, fails here.
    case "$e" in
        slicer_cli) eng=bambu; cands="references/BambuStudio/resources/profiles resources/profiles" ;;
        slicer_cli-orcaslicer) eng=orca; cands="references/OrcaSlicer/resources/profiles resources/profiles-orca" ;;
        *) eng=snapmaker; cands="resources/snapmaker/profiles" ;;
    esac
    # The engine's profiles folder, where the binary looks for it: a package
    # (beside the binary, or one level up from bin/) or a build tree (one or
    # two levels below the checkout's references/; the Snapmaker tree is the
    # build's own resources/snapmaker, cmake/snapmaker_resources.cmake).
    prof=
    for c in $cands; do
        for up in "" ".." "../.."; do
            d="$(dirname "$bin")${up:+/$up}/$c"
            [ -z "$prof" ] && [ -d "$d/BBL/machine" ] && prof="$(cd "$d" && pwd -P)"
        done
    done
    mkdir -p $e-layout
    if [ -z "$prof" ]; then fail "$e: no profiles folder found for --layout-plan beside $bin"; else
        python3 - "$eng" "$(native "$prof")" "$(native "$WORKDIR/cube.stl")" > $e-layout/problem.json <<'PYEOF'
import json, sys
print(json.dumps({"schemaVersion": 1, "engine": sys.argv[1], "profilesDir": sys.argv[2],
                  "profiles": {"machine": "BBL/machine/Bambu Lab A1 mini 0.4 nozzle.json"},
                  "spacing": {"minObjectDistanceMm": 10.0}, "models": [{"id": "a", "path": sys.argv[3]}]}))
PYEOF
        set +e
        "$bin" --layout-plan --input "$(native "$WORKDIR/$e-layout/problem.json")" > $e-layout/plain.out 2> $e-layout/plain.err
        rc1=$?
        "$bin" --layout-plan --input "$(native "$WORKDIR/$e-layout/problem.json")" --user-presets "$MINE" > $e-layout/with.out 2> $e-layout/with.err
        rc2=$?
        set -e
        if [ $rc1 != 0 ] || [ $rc2 != 0 ]; then
            fail "$e: --layout-plan exit $rc1 without --user-presets, $rc2 with: $(head -c 300 $e-layout/plain.out) $(tail -n 3 $e-layout/with.err)"
        elif python3 - $e-layout/plain.out $e-layout/with.out <<'PYEOF'
import json, sys
a, b = (json.loads(open(f, encoding="utf-8").read()) for f in sys.argv[1:3])   # each stdout is exactly one JSON document
assert a.get("placements"), a
sys.exit(a != b)
PYEOF
        then pass "$e: --layout-plan writes the same one JSON document with --user-presets"
        else fail "$e: --layout-plan stdout with --user-presets is not the one document it is without: $(head -c 300 $e-layout/with.out)"; fi
    fi

    # 11. OrcaSlicer: a bundle's preset by its own name.
    if [ "$e" = slicer_cli-orcaslicer ]; then
        run $e-bundle "$bin" cube.stl --user-presets "$(native "$WORKDIR/mine.orca_bundle")" --printer-preset "$A1M" \
            --process-preset "My Bundle Process"
        check $e-bundle 'rc == 0 and g.get("wall_loops") == "6"' \
            "$e: an OrcaSlicer bundle's preset is picked by its own name"
        # --list-presets takes the bundle's printer by the same name.
        set +e
        "$bin" --list-presets --printer "My Bundle Printer" --user-presets "$(native "$WORKDIR/mine.orca_bundle")" > $e-bundle/list.json 2> $e-bundle/list.err
        lrc=$?
        set -e
        if [ $lrc -eq 0 ] && python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); sys.exit(0 if "error" not in d and d.get("printer") else 1)' $e-bundle/list.json; then
            pass "$e: --list-presets takes an OrcaSlicer bundle's printer by its own name"
        else fail "$e: --list-presets refuses an OrcaSlicer bundle's printer by its own name (rc $lrc): $(head -c 300 $e-bundle/list.json)"; fi
    fi

    # 12. A path that is not there.
    run $e-missing "$bin" cube.stl --user-presets "$(native "$WORKDIR/nothing-here")" --printer-preset "$A1M"
    check $e-missing 'rc == -3 and "--user-presets" in err and "nothing-here" in err' \
        "$e: a --user-presets path that does not exist is refused, naming it"

    # 13. A round bed: the plate picture shows a model near its edge.
    run $e-round "$bin" edge.stl --user-presets "$(native "$WORKDIR/round")" --printer-preset "My Round A1 mini" \
        --arrange 0 --export-3mf p.3mf
    check $e-round 'rc == 0 and g.get("printer_settings_id") == "My Round A1 mini"' "$e: a user printer preset with a round bed slices"
    if grep -q '"tag":"PlatePicturesNotDrawn"' $e-round/stdout; then
        echo "  $e-round: no OpenGL here, the picture is not checked"
    elif python3 - $e-round/out/p.3mf <<'PYEOF'
import struct, sys, zipfile, zlib
z = zipfile.ZipFile(sys.argv[1])
data = z.read("Metadata/plate_1.png")
pos, idat = 8, b""
while pos < len(data):
    n, kind = struct.unpack(">I4s", data[pos:pos + 8]); body = data[pos + 8:pos + 8 + n]; pos += 12 + n
    if kind == b"IHDR":
        w, h, depth, ctype = struct.unpack(">IIBB", body[:10]); assert (depth, ctype) == (8, 6), (depth, ctype)
    elif kind == b"IDAT":
        idat += body
raw, stride, prev, drawn = zlib.decompress(idat), w * 4, bytearray(w * 4), 0
for y in range(h):   # PNG filters undone row by row; a drawn pixel has alpha > 0
    f, line = raw[y * (stride + 1)], bytearray(raw[y * (stride + 1) + 1:(y + 1) * (stride + 1)])
    for x in range(stride):
        a = line[x - 4] if x >= 4 else 0; b = prev[x]; c = prev[x - 4] if x >= 4 else 0
        p = a + b - c; pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
        line[x] = (line[x] + (0, a, b, (a + b) // 2, a if pa <= pb and pa <= pc else b if pb <= pc else c)[f]) & 255
    drawn += sum(1 for i in range(3, stride, 4) if line[i]); prev = line
assert drawn > 0.01 * w * h, "Metadata/plate_1.png is %dx%d with %d drawn pixels" % (w, h, drawn)
PYEOF
    then pass "$e: a round bed's plate picture shows the model at its edge"
    else show $e-round; fail "$e: a round bed's plate picture does not show the model at its edge"; fi

    # 14. A user preset at <outputdir>/result.json, given as a file and inside a
    # folder: the run reads it, so result.json is not written over it. Also
    # when an earlier --user-presets input is refused, and when the command
    # line is refused before it is all read.
    for how in file folder after-missing bad-flag; do
        d=$e-keep-$how
        mkdir -p $d/out
        cp "$WORKDIR/mine/process/B base.json" $d/out/result.json
        out="$(native "$WORKDIR/$d/out")"
        case $how in
            file)          args=(--user-presets "$out/result.json") ;;
            folder)        args=(--user-presets "$out") ;;
            after-missing) args=(--user-presets "$(native "$WORKDIR/nothing-here")" --user-presets "$out") ;;
            bad-flag)      args=() ;;
        esac
        if [ $how = bad-flag ]; then
            # --slice and --outputdir first: the refusal knows where result.json goes.
            set +e
            "$bin" --slice 1 --outputdir "$d/out" cube.stl --user-presets "$out" --not-a-real-flag > $d/stdout 2> $d/stderr
            set -e
        else
            run $d "$bin" cube.stl "${args[@]}" --printer-preset "$A1M" --process-preset "My Base Process"
        fi
        if cmp -s "$WORKDIR/mine/process/B base.json" $d/out/result.json && grep -q "result.json is not written over it" $d/stderr; then
            pass "$e: a user preset ($how) at <outputdir>/result.json is not written over"
        else show $d; fail "$e: a user preset ($how) at <outputdir>/result.json was written over"; fi
    done
done

echo "test-user-presets: $FAILS failed"
[ "$FAILS" -eq 0 ]
