#!/usr/bin/env bash
# The refusals a caller reads in result.json (issue #78), on every packaged
# engine: each carries the engine's reason, names the setting and the number
# to change, and never sends the caller to a desktop app or an upload.
#   - a slice that fails on an object with nothing on its first layers (a
#     sharp pyramid on its tip, supports off): -100 with the engine's reason
#     and enable_support. Each engine refuses it its own way: BambuStudio and
#     OrcaSlicer on the empty first layer (GCode.cpp 1679-1741 at 56a57d0,
#     2411-2413 at f92a7c0), Snapmaker Orca on the empty layers under the
#     first one it can print (GCode.cpp 1915-1943 at bac6fd5, a critical
#     warning the run stops on);
#   - the same model with --convert-unit, which the engine's own test does not
#     convert: the failure says --convert-unit changed nothing, and --scale;
#   - a layer height over the nozzle: -51 naming layer_height, its value and
#     the nozzle diameter, without blaming a 3MF;
#   - a plate over --mtcpp: -59 with the plate's triangle count, mtcpp and
#     --simplify.
# Usage: tests/test-error-messages.sh /path/to/slicer_cli[.exe] /path/to/slicer_cli-orcaslicer[.exe] /path/to/slicer_cli-snapmaker[.exe]
set -euo pipefail
export PYTHONIOENCODING=utf-8 PYTHONUTF8=1

abs() { echo "$(cd "$(dirname "$1")" && pwd -P)/$(basename "$1")"; }
BINS=()
for b in "${@:?usage: $0 slicer_cli slicer_cli-orcaslicer slicer_cli-snapmaker}"; do BINS+=("$(abs "$b")"); done
WORKDIR="$(mktemp -d)"
[ -n "${KEEP_WORKDIR:-}" ] && echo "work directory: $WORKDIR" || trap 'rm -rf "$WORKDIR"' EXIT
cd "$WORKDIR"

FAILS=0
run() {   # run NAME BINARY ARGS... : a --slice 1 run into NAME/out
    local name=$1; shift
    mkdir -p "$name"
    set +e
    "$@" --slice 1 --outputdir "$name/out" > "$name/stdout" 2> "$name/stderr"
    echo $? > "$name/rc"
    set -e
}
# check NAME 'python expression over rc and err (result.json)' MESSAGE
check() {
    if python3 - "$1" "$2" <<'PYEOF'
import json, os, sys
name, expr = sys.argv[1], sys.argv[2]
r = json.load(open(name + "/out/result.json", encoding="utf-8")) if os.path.exists(name + "/out/result.json") else {}
rc, err = r.get("return_code"), r.get("error_string") or ""
# No refusal sends the caller to a desktop app or an upload service.
desk = any(w in err for w in ("before uploading", "verify the slicing", "in the 3mf", "try to upload"))
if desk or not eval(expr):
    print("  %s: not true: %s%s" % (name, expr, " (desktop/upload advice)" if desk else ""))
    print("  rc=%r error=%r" % (rc, err[:500]))
    sys.exit(1)
PYEOF
    then echo "PASS: $3"; else echo "FAIL: $3"; FAILS=$((FAILS + 1)); fi
}

python3 - <<'PYEOF'
def solid(path, v, f):
    with open(path, "w") as o:
        o.write("solid t\n")
        for a, b, c in f:
            o.write("facet normal 0 0 0\nouter loop\n")
            for i in (a, b, c): o.write("vertex %g %g %g\n" % v[i])
            o.write("endloop\nendfacet\n")
        o.write("endsolid t\n")
s, h = 20, 20
solid("cube.stl", [(x, y, z) for z in (0, h) for y in (0, s) for x in (0, s)],
      [(0,2,1),(1,2,3),(4,5,6),(5,7,6),(0,1,4),(1,5,4),(2,6,3),(3,6,7),(0,4,2),(2,4,6),(1,3,5),(3,7,5)])
# A sharp pyramid on its tip: a 4 mm square top, the tip 40 mm below it. Its
# lowest millimetres are thinner than a line (Snapmaker Orca finds nothing to
# print from 0 to 4 mm), so its first layer prints nothing. Its volume (213 mm3) is over the engine's inch test (8 mm3), so
# --convert-unit leaves it as it is.
solid("tip.stl", [(0, 0, 40), (4, 0, 40), (4, 4, 40), (0, 4, 40), (2, 2, 0)],
      [(0, 1, 2), (0, 2, 3), (4, 1, 0), (4, 2, 1), (4, 3, 2), (4, 0, 3)])
PYEOF

A1M="Bambu Lab A1 mini 0.4 nozzle"
for bin in "${BINS[@]}"; do
    e=$(basename "$bin" .exe)
    run $e-tip "$bin" tip.stl --printer-preset "$A1M" --enable-support=0
    check $e-tip 'rc == -100 and "enable_support" in err and len(err) > len("Failed slicing the model.") + 20' \
        "$e: a slice that fails on an empty first layer says why and names enable_support"
    run $e-units "$bin" tip.stl --convert-unit --printer-preset "$A1M" --enable-support=0
    check $e-units 'rc == -100 and "--convert-unit changed nothing" in err and "--scale 25.4" in err' \
        "$e: a failure after --convert-unit did nothing says so and names --scale"
    run $e-layer "$bin" cube.stl --printer-preset "$A1M" --layer-height 1.2
    check $e-layer 'rc == -51 and "layer_height is 1.2 mm" in err and "nozzle_diameter is 0.4 mm" in err' \
        "$e: a layer height over the nozzle names layer_height, 1.2 mm and the 0.4 mm nozzle"
    run $e-mtcpp "$bin" cube.stl --printer-preset "$A1M" --mtcpp 5
    check $e-mtcpp 'rc == -59 and "has 12 triangles" in err and "mtcpp" in err and "--simplify" in err' \
        "$e: a plate over the triangle limit names its count, mtcpp and --simplify"
done

echo "test-error-messages: $FAILS failed"
[ "$FAILS" -eq 0 ]
