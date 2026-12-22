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
exit "$fail"
