#!/usr/bin/env bash
# The Piocreat G5 Ultra profile (profiles/orca), used the way the package lays it out: both heaters are
# set and waited for before any plastic, the plastic is that of a 1.75 mm filament, and nothing leaves the build space.
# Usage: tests/test_g5_ultra_profile.sh BIN
set -euo pipefail
[ "$#" = 1 ] || { echo "usage: $0 BIN" >&2; exit 64; }
ROOT="$(cd "$(dirname "$0")/.." && pwd -P)"
BIN="$(cd "$(dirname "$1")" && pwd -P)/$(basename "$1")"
W="$(mktemp -d "${TMPDIR:-/tmp}/g5.XXXXXX")"; trap 'rm -rf "$W"' EXIT
mkdir -p "$W/pkg/resources/profiles-orca"; cp "$BIN" "$W/pkg/slicer_cli-orcaslicer"
ln -s "$ROOT/references/OrcaSlicer/resources" "$W/pkg/resources/orca"
ln -s "$ROOT/profiles/orca/"* "$W/pkg/resources/profiles-orca/"
cd "$W"
python3 - <<'PY'
import struct
for name, s, h in (("box.stl", 80., 10.), ("tall.stl", 60., 405.)):
    v = [(x, y, z) for x in (0, s) for y in (0, s) for z in (0, h)]
    quads = [(0,1,3,2), (4,6,7,5), (0,4,5,1), (2,3,7,6), (0,2,6,4), (1,5,7,3)]
    tris = [t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))]
    open(name, "wb").write(b"\0" * 80 + struct.pack("<I", len(tris)) + b"".join(struct.pack("<12fH", 0, 0, 0, *v[a], *v[b], *v[c], 0) for a, b, c in tris))
PY
fail=0
check() { if [ "$2" = "$3" ]; then echo "ok   $1"; else echo "FAIL $1: expected $3, got $2"; fail=1; fi; }
slice() { # slice <nozzle> <process> <model> <name> [flags]
    local n="$1" p="$2" m="$3" o="$4"; shift 4
    "$W/pkg/slicer_cli-orcaslicer" "$m" --printer-preset "Piocreat G5 Ultra $n nozzle" --process-preset "$p @Piocreat G5 Ultra $n" \
        --filament-preset "Generic PETG @Piocreat G5 Ultra" "$@" -o "$o.gcode" > "$o.log" 2>&1
}
for n in 2.0 3.0; do for p in Vase Standard; do ( slice $n "1.00mm $p" box.stl "$n$p" || true ) & done; done
for n in 2.0 3.0; do
    ( "$W/pkg/slicer_cli-orcaslicer" box.stl --printer-preset "Piocreat G5 Ultra $n nozzle" \
        --filament-preset "Generic PETG @Piocreat G5 Ultra" -o "$n-default.gcode" > "$n-default.log" 2>&1 || true ) &
done
( slice 2.0 "1.00mm Vase" tall.stl tall && echo sliced || echo refused ) > tall.txt & wait
for f in 2.0Vase 2.0Standard 3.0Vase 3.0Standard; do
    check "$f: heaters, plastic and limits" "$(python3 - "$f.gcode" <<'PY'
import math, re, sys
heat, x, y, z, bad, area, dist = [], 0., 0., 0., [], 0., 0.
first = True
try: lines = open(sys.argv[1], encoding="utf-8", errors="replace").read().split("\n")
except OSError: print("not sliced"); sys.exit()
for line in lines:
    code = line.split(";")[0].strip()
    if re.match(r"M10[49]|TEMPERATURE_WAIT", code) and first: heat.append(code)
    if not re.match(r"G1 ", code): continue
    a = {k: float(v) for k, v in re.findall(r"([XYZE])(-?\d*\.?\d+)", code)}
    nx, ny, z = a.get("X", x), a.get("Y", y), a.get("Z", z)
    if a.get("E", 0) > 0:
        first = False
        d = math.hypot(nx - x, ny - y)
        if d > 5: area += a["E"] * math.pi * 1.75 ** 2 / 4; dist += d
        if not (0 <= nx <= 500 and 0 <= ny <= 500 and 0 < z <= 400): bad.append(line)
    x, y = nx, ny
if heat != ["M104 S240", "M104 T1 S260", "M109 S240", 'TEMPERATURE_WAIT SENSOR="heater_generic extruder1" MINIMUM=258 MAXIMUM=263']: print("heaters", heat)
elif bad: print("outside", bad[0])
elif not 2. < area / dist < 3.2: print("bead area", round(area / dist, 2))
else: print("good")
PY
)" good
done
for n in 2.0 3.0; do
    check "$n: a job that names no process is a solid print" \
        "$(grep -aE '^; (print_settings_id|spiral_mode) = ' "$n-default.gcode" 2>/dev/null | sort | tr -d '"' | tr '\n' ' ')" \
        "; print_settings_id = 1.00mm Standard @Piocreat G5 Ultra $n ; spiral_mode = 0 "
    check "$n: vase mode moves in X and Y without a step at a layer change" \
        "$(grep -aE '^; spiral_mode(_smooth)? = ' "${n}Vase.gcode" 2>/dev/null | sort | tr '\n' ' ')" \
        "; spiral_mode = 1 ; spiral_mode_smooth = 1 "
done
check "a part taller than 400 mm is refused" "$(cat tall.txt)" refused
exit "$fail"
