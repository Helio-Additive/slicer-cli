#!/usr/bin/env bash
# On a pellet printer pellet_flow_coefficient sets how much is extruded; on any
# other printer it changes nothing. OrcaSlicer engine.
# Usage: tests/test_pellet_printer.sh BIN
set -euo pipefail
[ "$#" = 1 ] || { echo "usage: $0 BIN" >&2; exit 64; }
FILES="$(cd "$(dirname "$0")/../libslic3r/orcaslicer-pellet/files" && pwd)"
case "$1" in /*|[A-Za-z]:*) BIN="$1" ;; *) BIN="$PWD/$1" ;; esac
WORKDIR="$(mktemp -d "${TMPDIR:-/tmp}/pellet.XXXXXX")"
trap 'rm -rf "$WORKDIR"' EXIT
cd "$WORKDIR"
python3 - <<'PY'
import struct
s, h = 60.0, 12.0
v = [(x, y, z) for x in (0, s) for y in (0, s) for z in (0, h)]
quads = [(0,1,3,2), (4,6,7,5), (0,4,5,1), (2,3,7,6), (0,2,6,4), (1,5,7,3)]
tris = [t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))]
with open("box.stl", "wb") as f:
    f.write(b"\0" * 80 + struct.pack("<I", len(tris)))
    for a, b, c in tris:
        f.write(struct.pack("<12fH", 0, 0, 0, *v[a], *v[b], *v[c], 0))
PY
fail=0
check() { if [ "$2" = "$3" ]; then echo "ok   $1"; else echo "FAIL $1: expected $3, got $2"; fail=1; fi; }
slice() { # slice <name> <args...>: G-code in <name>.gcode, exit code in RC
    local name="$1"; shift
    set +e; "$BIN" "${MODEL:-box.stl}" "$@" -o "$name.gcode" > "$name.log" 2>&1; RC=$?; set -e
}
used() { sed -n 's/^; filament used \[mm\] = //p' "$1.gcode" | head -1; }
ratio() { python3 -c 'import sys; print(round(float(sys.argv[1]) / float(sys.argv[2]), 2))' "$(used "$1")" "$(used "$2")"; }
moves() { grep -E '^(G|M|T)[0-9]' "$1.gcode"; }

PELLET=(--printer-preset "Ginger G1 3.0 nozzle" --filament-preset "Generic PLA @Ginger")
slice pellet "${PELLET[@]}";                                check "pellet printer slices" "$RC" 0
slice half "${PELLET[@]}" --pellet-flow-coefficient=0.5;    check "coefficient 0.5 slices" "$RC" 0
check "coefficient 0.5 asks for half the E" "$(ratio half pellet)" 0.5
slice same "${PELLET[@]}" --pellet-flow-coefficient=1
check "coefficient 1 is the profile's own" "$(ratio same pellet)" 1.0
slice zero "${PELLET[@]}" --pellet-flow-coefficient=0
check "coefficient 0 is refused" "$([ "$RC" != 0 ] && echo refused || echo sliced)" refused
slice both "${PELLET[@]}" --pellet-flow-coefficient=0.5 --filament-diameter=1.75
check "two different flows are refused" "$([ "$RC" != 0 ] && echo refused || echo sliced)" refused

NORMAL=(--printer-preset "Bambu Lab A1 mini 0.4 nozzle")
slice normal "${NORMAL[@]}";                                check "filament printer slices" "$RC" 0
slice normal_flag "${NORMAL[@]}" --pellet-flow-coefficient=0.5
check "filament printer slices with the coefficient" "$RC" 0
moves normal > normal.moves; moves normal_flag > normal_flag.moves
check "a filament printer ignores the coefficient" "$([ -s normal.moves ] && cmp -s normal.moves normal_flag.moves && echo same || echo different)" same

# The features from GingerSlicer: each acts on a pellet printer only, and only when it is on.
SCREW_FLAGS=(--use-extruder-rotation-volume=1 --use-active-pellet-feeding=1 --active-feeder-motor-name=feeder)
RAMPS=(--max-volumetric-extrusion-rate-slope=50 --pellet-ers-mode=1 --pellet-ers-min-rate=10)
COOLING=(--slow-down-for-layer-cooling=1 --slow-down-min-speed=1 --dont-slow-down-outer-wall=0 --slow-down-layer-time=1
         --volume-based-cooling=1 --cooling-time-per-cross-section=100)
ramps() { grep -c '_ERS_RAMPDOWN' "$1.gcode" || true; }
seconds() { # the estimated print time
    sed -n 's/^; estimated printing time (normal mode) = //p' "$1.gcode" | python3 -c '
import re, sys
print(sum(int(n) * {"d": 86400, "h": 3600, "m": 60, "s": 1}[u] for n, u in re.findall(r"(\d+)([dhms])", sys.stdin.read())))'
}
check "no flow ramps unless they are on" "$(ramps pellet)" 0
slice ramped "${PELLET[@]}" "${RAMPS[@]}"
check "flow ramps are written" "$([ "$(ramps ramped)" -gt 0 ] && echo yes || echo no)" yes
check "flow ramps keep the amount of plastic" "$(ratio ramped pellet)" 1.0
slice ramped_slow "${PELLET[@]}" --process-preset "1.50mm Standard" --max-volumetric-extrusion-rate-slope=5 --pellet-ers-mode=1 --pellet-ers-min-rate=0.5
slice ramped_two "${PELLET[@]}" --gcode-flavor=marlin "${SCREW_FLAGS[@]}"
check "other firmware gets no Klipper command" "$(grep -c SET_EXTRUDER ramped_two.gcode || true)" 0
check "a thick bead ramps down below 1 mm/s" "$(awk '/^G1 / {for (i = 2; i <= NF; i++) if ($i ~ /^F[0-9.]+/) {f = substr($i, 2) + 0; if (f > 0 && (!m || f < m)) m = f}} END {print (m && m < 30) ? "yes" : "no: F" m}' ramped_slow.gcode)" yes
slice thick "${PELLET[@]}" --process-preset "1.50mm Standard" "${COOLING[@]:0:4}"
slice thick_cooled "${PELLET[@]}" --process-preset "1.50mm Standard" "${COOLING[@]}"
check "a thick layer gets more time to cool" "$([ "$(seconds thick_cooled)" -gt "$(seconds thick)" ] && echo yes || echo no)" yes
ZONES=(--multi-zone=1 --multi-zone-number=3 --multi-zone-1-initial-layer=170 --multi-zone-1-temperature=170
       --multi-zone-2-initial-layer=200 --multi-zone-2-temperature=195 --multi-zone-3-initial-layer=210 --multi-zone-3-temperature=205)
SCREW=(--use-extruder-rotation-volume=1 --extruder-rotation-volume=456 --use-active-pellet-feeding=1
       --active-feeder-motor-name=feeder --mixing-stepper-rotation-volume=6000)
zones() { grep -oE '^M10[49] S[0-9]+ Z[0-9]+' "$1.gcode" | grep "$2" | tr '\n' ' ' | sed 's/ $//' || true; }
check "no zone or screw commands unless they are on" "$(grep -cE '^M10[49].* Z[0-9]|SET_EXTRUDER_ROTATION' pellet.gcode || true)" 0
# Klipper: the start G-code heats the printer, so the zones are values it can use. Other firmware: we write them.
slice zones "${PELLET[@]}" "${ZONES[@]}" "${SCREW[@]}" --machine-start-gcode='HEAT A={multi_zone_1_initial_layer[0]} B={multi_zone_2_initial_layer[0]}'
check "the start G-code can use the zones" "$(grep -E '^HEAT' zones.gcode)" "HEAT A=170 B=200"
slice zones_marlin "${PELLET[@]}" "${ZONES[@]}" --gcode-flavor=marlin --machine-start-gcode=G28
check "the first layer sets every zone" "$(zones zones_marlin M104 | grep -oE '^M104 S210 Z3 M104 S200 Z2 M104 S170 Z1')" "M104 S210 Z3 M104 S200 Z2 M104 S170 Z1"
# The same on a printer with a nozzle per filament.
slice zones_tools "${PELLET[@]}" "${ZONES[@]}" --single-extruder-multi-material=0 --gcode-flavor=marlin --machine-start-gcode=G28
check "the first layer sets every zone without multi-material" "$(zones zones_tools M104 | grep -oE '^M104 S210 Z3 M104 S200 Z2 M104 S170 Z1')" "M104 S210 Z3 M104 S200 Z2 M104 S170 Z1"
check "later layers change only the zones that differ" "$(zones zones M104 | grep -oE 'M104 S205 Z3 M104 S195 Z2$')" "M104 S205 Z3 M104 S195 Z2"
check "the screw and the feeder get their volume" "$(grep -E '^SET_EXTRUDER_ROTATION' zones.gcode | sort -u | tr '\n' ' ')" \
    "SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=extruder DISTANCE=456 SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=feeder DISTANCE=6000 "
# Two filaments on one screw: the motor stays the same, the volume is each filament's.
set +e; "$BIN" box.stl box.stl "${PELLET[@]}" --filament-preset "Generic PLA @Ginger" --load-filament-ids 1,2 --arrange 1 --enable-prime-tower=0 \
    --use-extruder-rotation-volume=1 --extruder-rotation-volume=456,789 --slice 1 --outputdir screws_out > screws.log 2>&1; RC=$?; set -e
check "two filaments on one screw slice" "$RC" 0
check "two filaments on one screw name the same motor" "$(grep -E '^SET_EXTRUDER_ROTATION' screws_out/plate_1.gcode | sort -u | tr '\n' ' ')" \
    "SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=extruder DISTANCE=456 SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=extruder DISTANCE=789 "
plate() { # plate <name> <args...>: one plate through the plate path, G-code in <name>/plate_1.gcode, exit code in RC
    local name="$1"; shift
    rm -rf "$name"; set +e; "$BIN" "$@" --slice 1 --outputdir "$name" > "$name.log" 2>&1; RC=$?; set -e
    cp "$name/plate_1.gcode" "$name.gcode" 2>/dev/null || true
}
TWO=("${PELLET[@]}" --filament-preset "Generic PLA @Ginger" --load-filament-ids 1,2 --arrange 1)
# Each filament prints with the zones of its own, also when they are the same on every layer.
for tower in 0 1; do
    plate "zones_two_$tower" box.stl box.stl "${TWO[@]}" --enable-prime-tower=$tower --multi-zone=1 --multi-zone-number=1 \
        --multi-zone-1-initial-layer=170,180 --multi-zone-1-temperature=170,180
    check "a filament change sets the zones, prime tower $tower" "$(awk 'BEGIN {want["T0"] = "S170"; want["T1"] = "S180"}
        /^T[01]/ {t = $1; used[t] = 1} /^M10[49] .* Z1/ {zone = $2} t && /^G1 .*E[0-9.]/ && zone != want[t] {bad++}
        END {print (used["T0"] && used["T1"] && !bad) ? "yes" : "no: " bad + 0 " moves"}' "zones_two_$tower.gcode")" yes
done
# The start G-code of a filament can extrude, so the screw knows its volume before.
plate start_two box.stl box.stl "${TWO[@]}" --enable-prime-tower=0 --use-extruder-rotation-volume=1 --extruder-rotation-volume=456,789 \
    --filament-start-gcode='"_START0";"_START1"'
check "the screw knows its volume before the start G-code of a filament" "$(awk '/^SET_EXTRUDER_ROTATION/ {v = $3} /^_START0/ {n++; if (v != "DISTANCE=456") bad++}
    /^_START1/ {n++; if (v != "DISTANCE=789") bad++} END {print (n > 2 && !bad) ? "yes" : "no: " bad + 0 " of " n + 0}' start_two.gcode)" yes
# The second filament goes on at the height of the first one, so no line states a height for it.
COOL_SECOND=(--process-preset "1.50mm Standard" --slow-down-for-layer-cooling=1,1 --slow-down-min-speed=1,1 --dont-slow-down-outer-wall=0,0
             --slow-down-layer-time=1,1 --enable-prime-tower=0)
plate second_cooled box.stl box.stl "${TWO[@]}" "${COOL_SECOND[@]}" --volume-based-cooling=0,1 --cooling-time-per-cross-section=100,100
check "two filaments with a time to cool slice" "$RC" 0
# 225 s for each layer of 1.5 mm; half the layers start with the other filament.
check "the second filament of a layer gets its time to cool" "$([ "$(seconds second_cooled)" -gt 1500 ] && echo yes || echo no)" yes
# Single path: a plate with two holes, printed with fewer stops, and with fewer still when ribs join its walls.
python3 - holes.stl <<'PY'
import struct, sys
xs, ys, H, t = [0, 20, 40, 60, 80, 100], [0, 35, 65, 100], 12., []
solid = lambda i, j: 0 <= i < 5 and 0 <= j < 3 and not (j == 1 and i in (1, 3))
def quad(a, b, c, d): t.extend([(a, b, c), (a, c, d)])
for i in range(5):
    for j in range(3):
        if not solid(i, j): continue
        x0, x1, y0, y1 = xs[i], xs[i + 1], ys[j], ys[j + 1]
        quad((x0, y0, H), (x1, y0, H), (x1, y1, H), (x0, y1, H))
        quad((x0, y0, 0), (x0, y1, 0), (x1, y1, 0), (x1, y0, 0))
        for di, dj, p, q in ((-1, 0, (x0, y1), (x0, y0)), (1, 0, (x1, y0), (x1, y1)), (0, -1, (x0, y0), (x1, y0)), (0, 1, (x1, y1), (x0, y1))):
            if not solid(i + di, j + dj): quad((*p, 0), (*q, 0), (*q, H), (*p, H))
open(sys.argv[1], 'wb').write(b'\0' * 80 + struct.pack('<I', len(t)) + b''.join(struct.pack('<12fH', 0, 0, 0, *a, *b, *c, 0) for a, b, c in t))
PY
travel() { # millimetres moved without printing
    python3 - "$1.gcode" <<'PY'
import math, re, sys
x = y = total = 0.
for line in open(sys.argv[1], encoding='utf-8', errors='replace'):
    if not re.match(r'G[0-3] ', line): continue
    a = {k: float(v) for k, v in re.findall(r'([XYE])(-?\d*\.?\d+)', line.split(';')[0])}
    nx, ny = a.get('X', x), a.get('Y', y)
    if a.get('E', 0.) <= 0: total += math.hypot(nx - x, ny - y)
    x, y = nx, ny
print(int(total))
PY
}
# Adaptive layers: a cone leaning 45 degrees gets thinner layers, a box with straight walls keeps its own.
python3 - cone.stl <<'PY'
import math, struct, sys
n, H, a, b, t = 48, 20., 30., 50., []
ring = lambda r, z: [(60 + r * math.cos(2 * math.pi * k / n), 60 + r * math.sin(2 * math.pi * k / n), z) for k in range(n)]
lo, hi = ring(a, 0.), ring(b, H)
for k in range(n):
    m = (k + 1) % n
    t += [(lo[k], lo[m], hi[m]), (lo[k], hi[m], hi[k]), ((60, 60, 0.), lo[m], lo[k]), ((60, 60, H), hi[k], hi[m])]
open(sys.argv[1], 'wb').write(b'\0' * 80 + struct.pack('<I', len(t)) + b''.join(struct.pack('<12fH', 0, 0, 0, *p, *q, *r, 0) for p, q, r in t))
PY
layers() { grep -c '^;LAYER_CHANGE' "$1.gcode"; }
ADAPTIVE=(--pellet-adaptive-layer-height=1 --adaptive-layer-surface-step=1 --adaptive-layer-min-height=0.4)
THICK=("${PELLET[@]}" --process-preset "1.50mm Standard")
MODEL=cone.stl slice cone "${THICK[@]}"
MODEL=cone.stl slice cone_adaptive "${THICK[@]}" "${ADAPTIVE[@]}"
slice box_adaptive "${THICK[@]}" "${ADAPTIVE[@]:0:1}" --adaptive-layer-surface-step=5 --adaptive-layer-min-height=0.4
check "a leaning wall gets thinner layers" "$([ "$(layers cone_adaptive)" -gt "$(layers cone)" ] && echo yes || echo no)" yes
# From the thinner first layer the layers grow step by step, back to the height of the process.
check "a straight wall gets back to its layer height" "$(grep '^;HEIGHT:' box_adaptive.gcode | tail -1)" ";HEIGHT:1.5"
# A height range of the object states its own height: the adaptive layers keep it.
python3 - tall.stl <<'PY'
import struct, sys
v = [(x, y, z) for x in (0, 60.) for y in (0, 60.) for z in (0, 40.)]
quads = [(0,1,3,2), (4,6,7,5), (0,4,5,1), (2,3,7,6), (0,2,6,4), (1,5,7,3)]
t = [f for a, b, c, d in quads for f in ((a, b, c), (a, c, d))]
open(sys.argv[1], 'wb').write(b'\0' * 80 + struct.pack('<I', len(t)) + b''.join(struct.pack('<12fH', 0, 0, 0, *v[a], *v[b], *v[c], 0) for a, b, c in t))
PY
cat > range.json <<'JSON'
{"plates": [{"plate_name": "p", "need_arrange": true, "objects": [{"path": "tall.stl", "count": 1, "filaments": [1],
  "height_ranges": [{"min_z": 20, "max_z": 21, "range_params": {"layer_height": "0.8"}}]}]}]}
JSON
set +e; "$BIN" --load-assemble-list range.json "${THICK[@]}" "${ADAPTIVE[@]}" --slice 0 --outputdir range_out > range.log 2>&1; RC=$?; set -e
check "adaptive layers slice with a height range" "$RC" 0
thinnest() { awk -F: '/^;Z:/ {z = $2} /^;HEIGHT:/ && z > 15 && z < 30 && (!m || $2 < m) {m = $2} END {print (m && m < 1.2) ? "kept" : "lost " m}' "$1"; }
check "adaptive layers keep the height that a range states" "$(thinnest range_out/plate_1.gcode)" kept
# A range that starts and ends between two layers is not stepped over.
ranges() { # ranges <file> <stl> <json ranges>
    printf '{"plates": [{"plate_name": "p", "need_arrange": true, "objects": [{"path": "%s", "count": 1, "filaments": [1], "height_ranges": [%s]}]}]}' "$2" "$3" > "$1"
}
ranges narrow.json tall.stl '{"min_z": 19.3, "max_z": 20.1, "range_params": {"layer_height": "0.4"}}'
plate narrow --load-assemble-list narrow.json "${THICK[@]}" --pellet-adaptive-layer-height=1 --adaptive-layer-surface-step=5 --adaptive-layer-min-height=0.4
check "a range thinner than a layer slices" "$RC" 0
check "adaptive layers keep a range thinner than a layer" \
    "$(awk -F: '/^;Z:/ {z = $2} /^;HEIGHT:/ && z > 19 && z < 21 && (!m || $2 < m) {m = $2} END {print (m && m < 0.45) ? "kept" : "lost " m}' narrow.gcode)" kept
# The checks before slicing see the adaptive layers: a tower needs the same layers everywhere, organic supports need even ones.
plate towers box.stl cone.stl "${TWO[@]}" --process-preset "1.50mm Standard" "${ADAPTIVE[@]}" --enable-prime-tower=1
check "a prime tower refuses parts with different adaptive layers" "$(grep -qi 'same variable layer height' towers.log && [ "$RC" != 0 ] && echo refused || echo sliced)" refused
MODEL=cone.stl slice organic "${THICK[@]}" "${ADAPTIVE[@]}" --enable-support=1 --support-type="tree(auto)" --support-style=organic
check "organic supports refuse adaptive layers" "$(grep -qi 'not supported with Organic' organic.log && [ "$RC" != 0 ] && echo refused || echo sliced)" refused
SINGLE=(--single-path-mode=1 --single-path-wall-ribs=1)
HOLES=("${PELLET[@]}" --process-preset "1.50mm Standard" --sparse-infill-pattern=grid)
MODEL=holes.stl slice holes "${HOLES[@]}"
MODEL=holes.stl slice holes_single "${HOLES[@]}" "${SINGLE[@]:0:1}"
MODEL=holes.stl slice holes_ribs "${HOLES[@]}" "${SINGLE[@]}"
check "single path travels less" "$([ "$(travel holes_single)" -lt "$(travel holes)" ] && echo yes || echo no)" yes
check "wall ribs travel less still" "$([ "$(travel holes_ribs)" -lt "$(travel holes_single)" ] && echo yes || echo no)" yes
# Ribs in the upper half only: the lower half prints as it does without them. A rib that needs a stub there is not made.
RIBS_ABOVE='"layer_height": "1.5", "single_path_mode": "1", "single_path_wall_ribs": "1"'
ranges upper.json holes.stl '{"min_z": 6, "max_z": 12, "range_params": {'"$RIBS_ABOVE"'}}'
ranges plain.json holes.stl '{"min_z": 6, "max_z": 12, "range_params": {"layer_height": "1.5", "single_path_mode": "1"}}'
plate upper --load-assemble-list upper.json "${HOLES[@]}"
plate plain --load-assemble-list plain.json "${HOLES[@]}"
below() { awk -v top="$2" -F: '/^;Z:/ {z = $2} z > 0 && z < top && /^G[1-3] .*E[0-9.]/ {split($0, a, "E"); e += a[2]} END {if (e > 0) printf "%.0f\n", e; else print "nothing below in " FILENAME}' "$1.gcode"; }
check "a height range with ribs slices" "$RC" 0
check "ribs above leave the walls and the infill below alone" "$(below upper 6)" "$(below plain 6)"
# Single path in the upper half only orders the parts of a layer there too, as it does when it is on everywhere.
python3 - posts.stl <<'PY'
import struct, sys
t = []
for x0, y0 in ((0, 0), (90, 90), (0, 90), (90, 0), (45, 45), (0, 45), (90, 45), (45, 0), (45, 90)):
    v = [(x0 + x, y0 + y, z) for x in (0, 20.) for y in (0, 20.) for z in (0, 12.)]
    t += [(v[a], v[b], v[c]) for q in ((0,1,3,2), (4,6,7,5), (0,4,5,1), (2,3,7,6), (0,2,6,4), (1,5,7,3)) for a, b, c in ((q[0], q[1], q[2]), (q[0], q[2], q[3]))]
open(sys.argv[1], 'wb').write(b'\0' * 80 + struct.pack('<I', len(t)) + b''.join(struct.pack('<12fH', 0, 0, 0, *a, *b, *c, 0) for a, b, c in t))
PY
above() { awk -F: '/^;Z:/ {on = $2 > 6.1} on' "$1.gcode" > "$1_above.gcode"; travel "$1_above"; }
ranges posts.json posts.stl '{"min_z": 6, "max_z": 12, "range_params": {"layer_height": "1.5", "single_path_mode": "1"}}'
ranges posts_all.json posts.stl '{"min_z": 6, "max_z": 12, "range_params": {"layer_height": "1.5"}}'
plate posts --load-assemble-list posts.json "${HOLES[@]}"
plate posts_all --load-assemble-list posts_all.json "${HOLES[@]}" "${SINGLE[@]:0:1}"
check "single path in a height range slices" "$RC" 0
check "single path in a height range travels as little as everywhere" "$([ "$(above posts)" -le "$(($(above posts_all) * 11 / 10))" ] && echo yes || echo "no: $(above posts) mm, $(above posts_all) mm")" yes
# Every line pattern that can be joined stays inside the part, also mirrored and shifted from layer to layer.
for pattern in zigzag crosszag lockedzag; do
    MODEL=holes.stl slice "joined_$pattern" "${PELLET[@]}" --process-preset "1.50mm Standard" --sparse-infill-pattern=$pattern --symmetric-infill-y-axis=1 "${SINGLE[@]}"
    check "$pattern as one path slices" "$RC" 0
    check "$pattern as one path uses the plastic of separate lines" "$(MODEL=holes.stl slice "lines_$pattern" "${PELLET[@]}" --process-preset "1.50mm Standard" --sparse-infill-pattern=$pattern --symmetric-infill-y-axis=1
        python3 -c 'import sys; r = float(sys.argv[1]) / float(sys.argv[2]); print("yes" if 0.8 < r < 1.25 else r)' "$(used "joined_$pattern")" "$(used "lines_$pattern")")" yes
done
# Avoid crossing walls keeps off a top surface. On a pellet printer the nozzle drips, so it goes over the top surface
# rather than out of the part: here through the slot between two arms. Any other printer does as the engine does.
python3 - slot.stl <<'PY'
import struct, sys
t = []
for x0, x1, y0, y1 in ((0, 20, 0, 20), (20, 40, 0, 20), (40, 60, 0, 20), (0, 20, 20, 60), (40, 60, 20, 60)):
    a, b, c, d = (x0, y0), (x1, y0), (x1, y1), (x0, y1)
    t += [((*a, 12), (*b, 12), (*c, 12)), ((*a, 12), (*c, 12), (*d, 12)), ((*a, 0), (*c, 0), (*b, 0)), ((*a, 0), (*d, 0), (*c, 0))]
rim = [(0, 0), (20, 0), (40, 0), (60, 0), (60, 20), (60, 60), (40, 60), (40, 20), (20, 20), (20, 60), (0, 60), (0, 20)]
for a, b in zip(rim, rim[1:] + rim[:1]):
    t += [((*a, 0), (*b, 0), (*b, 12)), ((*a, 0), (*b, 12), (*a, 12))]
open(sys.argv[1], 'wb').write(b'\0' * 80 + struct.pack('<I', len(t)) + b''.join(struct.pack('<12fH', 0, 0, 0, *a, *b, *c, 0) for a, b, c in t))
PY
in_slot() { # does a move without plastic pass through the slot, in any layer
    python3 - "$1.gcode" <<'PY'
import re, sys
x = y = z = None
moves = []
for line in open(sys.argv[1]):
    if line.startswith(';Z:'): z = float(line[3:])
    if not re.match(r'G[01] ', line) or z is None: continue
    at = {k: float(v) for k, v in re.findall(r'([XYE])(-?[\d.]+)', line.split(';')[0])}
    to = (at.get('X', x), at.get('Y', y))
    if x is not None and to != (x, y): moves.append((z, x, y, *to, at.get('E', 0)))
    x, y = to
walls = [m for m in moves if m[5] > 0 and m[0] > moves[-1][0] - 3]
middle = (min(m[1] for m in walls) + max(m[1] for m in walls)) / 2
back = max(m[2] for m in walls)
print('yes' if any(m[5] <= 0 and any(abs(m[1] + (m[3] - m[1]) * i / 200 - middle) < 8 and m[2] + (m[4] - m[2]) * i / 200 > back - 36
                                   for i in range(201)) for m in moves) else 'no')
PY
}
SLOT=("${PELLET[@]}" --wall-loops=1)
MODEL=slot.stl slice slot_free "${SLOT[@]}"
check "travels pass through the slot when walls may be crossed" "$(in_slot slot_free)" yes
MODEL=slot.stl slice slot "${SLOT[@]}" --reduce-crossing-wall=1
check "avoid crossing walls slices" "$RC" 0
check "a pellet printer goes over a top surface rather than out of the part" "$(in_slot slot)" no
MODEL=slot.stl slice slot_filament "${SLOT[@]}" --reduce-crossing-wall=1 --pellet-modded-printer=0
check "any other printer still keeps off the top surface" "$(in_slot slot_filament)" yes
slice normal_all "${NORMAL[@]}" "${RAMPS[@]:1}" "${COOLING[@]:4}" "${ZONES[@]}" "${SCREW[@]}" "${SINGLE[@]}" "${ADAPTIVE[@]}"
check "filament printer slices with the pellet settings" "$RC" 0
moves normal_all > normal_all.moves
check "a filament printer ignores the pellet settings" "$([ -s normal_all.moves ] && cmp -s normal.moves normal_all.moves && echo same || echo different)" same
# The G-code of a filament printer states no pellet setting, not even when it is given; a pellet printer states them all.
ADDED="$(sed -nE 's/.*add\("([a-z_]+)".*/\1/p' "$FILES/PelletPrintConfig.inc" | sed 's/^multi_zone_$/multi_zone_1_temperature/' | sort -u)"
stated() { grep -oE '^; [a-z0-9_]+ = ' "$1.gcode" | sed -E 's/^; | = $//g' | sort -u | grep -Fxc "$ADDED" || true; }
check "a filament printer states no pellet setting" "$(stated normal)" 0
check "a filament printer states no pellet setting it was given" "$(stated normal_all)" 0
check "a pellet printer states every pellet setting" "$(stated pellet)" "$(wc -l <<<"$ADDED" | tr -d ' ')"
exit "$fail"
