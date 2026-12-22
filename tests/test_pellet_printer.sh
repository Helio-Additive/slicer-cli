#!/usr/bin/env bash
# On a pellet printer pellet_flow_coefficient sets how much is extruded; on any
# other printer it changes nothing. OrcaSlicer engine.
# Usage: tests/test_pellet_printer.sh BIN
set -euo pipefail
[ "$#" = 1 ] || { echo "usage: $0 BIN" >&2; exit 64; }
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
    set +e; "$BIN" box.stl "$@" -o "$name.gcode" > "$name.log" 2>&1; RC=$?; set -e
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
check "later layers change only the zones that differ" "$(zones zones M104 | grep -oE 'M104 S205 Z3 M104 S195 Z2$')" "M104 S205 Z3 M104 S195 Z2"
check "the screw and the feeder get their volume" "$(grep -E '^SET_EXTRUDER_ROTATION' zones.gcode | sort -u | tr '\n' ' ')" \
    "SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=extruder DISTANCE=456 SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=feeder DISTANCE=6000 "
slice normal_all "${NORMAL[@]}" "${RAMPS[@]:1}" "${COOLING[@]:4}" "${ZONES[@]}" "${SCREW[@]}"
check "filament printer slices with the pellet settings" "$RC" 0
moves normal_all > normal_all.moves
check "a filament printer ignores the pellet settings" "$([ -s normal_all.moves ] && cmp -s normal.moves normal_all.moves && echo same || echo different)" same
exit "$fail"
