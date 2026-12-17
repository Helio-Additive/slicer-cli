#!/usr/bin/env bash
# Slice the Bambu fixture with a PACKAGED bambu engine and require that the
# presets resolve from the package and that no resource read was swallowed.
# Usage: tests/test-packaged-slice.sh /path/to/packaged/slicer_cli[.exe]
set -euo pipefail

BINARY="${1:?usage: $0 /path/to/packaged/slicer_cli [/path/to/packaged/slicer_cli-orcaslicer [/path/to/packaged/slicer_cli-snapmaker]]}"
ORCA_BINARY="${2:-}"
SNAP_BINARY="${3:-}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
FIXTURE="$SCRIPT_DIR/fixtures/calib_base.3mf"
WORKDIR="$(mktemp -d)"
trap 'rm -rf "$WORKDIR"' EXIT

test -f "$FIXTURE"
if ! "$BINARY" "$FIXTURE" -o "$WORKDIR/out.gcode" > "$WORKDIR/slice.log" 2>&1; then
    cat "$WORKDIR/slice.log"
    exit 1
fi
cat "$WORKDIR/slice.log"

# The engine prints the resources root it configured (src/cli_preset_staging.cpp
# configure_engine_resources()); it must be the package's, not "<not found>".
grep -E "^  Engine resources: .*[/\\\\]resources$" "$WORKDIR/slice.log"
# The fixture names all three Bambu presets; the packaged profiles tree and
# its BBL.json vendor index must resolve them (flat-config fallback is a fail).
grep -F "Preset match: printer=1 (resolved='Bambu Lab X1 Carbon 0.4 nozzle') print=1 (resolved='0.20mm Standard @BBL X1C') filament=1 (resolved='Bambu PLA Basic @BBL X1C')" "$WORKDIR/slice.log"
if grep -F 'WARNING: Using flat 3MF config' "$WORKDIR/slice.log"; then
    exit 1
fi
# libslic3r logs a failed resource read and continues on its hardcoded tables
# (Print.cpp get_filament_temp_type: "parse info/filament_info.json got a …
# parse_error"); a swallowed read must fail the package.
if grep -E 'parse (.*[/\\])?(info|flush|filament_mixing)[/\\]|PresetBundle exception' "$WORKDIR/slice.log"; then
    exit 1
fi
test -s "$WORKDIR/out.gcode"
grep -Eq '^G1 .*X.*Y.*E[0-9]' "$WORKDIR/out.gcode"
echo "PASS: packaged slice resolved presets and read resources"

# Staging must also work when the profiles dir and the temp dir are on
# different filesystems. boost::filesystem::copy_file uses the copy_file_range
# syscall on Linux, which reports EXDEV (Invalid cross-device link) when the
# packaged vendor JSONs and TMPDIR live on different filesystems — the Linux
# host that hit this had the profiles tree on btrfs and /tmp on tmpfs. The
# vendor-JSON copy has to fall back to a stream copy (src/cli_preset_staging.cpp stage_file_copy)
# rather than failing the preset load, and a staging failure must never leave
# the slice running on the flat 3MF config.
# /dev/shm is tmpfs on Linux hosts and usually a different device from the
# directory the package is unpacked into. CI runs this script in the macOS and
# Windows package jobs, where this case skips; the Linux package job runs it
# in tests/test-portable-bundle.sh. Windows skips because its binary takes the
# temp folder from TMP/TEMP (GetTempPathW), never TMPDIR, so a Git Bash
# /dev/shm would give a PASS that crossed no filesystem.
case "$(uname -s)" in MINGW*|MSYS*|CYGWIN*) XDEV_HOST=windows ;; *) XDEV_HOST=posix ;; esac
if [ "$XDEV_HOST" = windows ]; then
    echo "SKIP: Windows takes its temp folder from TMP/TEMP, not TMPDIR (cross-filesystem staging case is Linux-only)"
elif [ -d /dev/shm ] && [ -w /dev/shm ]; then
    XDEV_DIR="$(mktemp -d /dev/shm/slicer_cli_xdev.XXXXXX)"
    # set -e can exit on any failed check below; remove the /dev/shm dir too.
    trap 'rm -rf "$WORKDIR" "$XDEV_DIR"' EXIT
    BIN_DEV="$(stat -c '%d' "$(dirname "$BINARY")" 2>/dev/null || stat -f '%d' "$(dirname "$BINARY")")"
    XDEV_DEV="$(stat -c '%d' "$XDEV_DIR" 2>/dev/null || stat -f '%d' "$XDEV_DIR")"
    if [ "$BIN_DEV" = "$XDEV_DEV" ]; then
        echo "SKIP: /dev/shm is on the same filesystem as the packaged engine"
    else
        echo "Presets dir and TMPDIR on different filesystems (devices $BIN_DEV vs $XDEV_DEV)"
        if ! TMPDIR="$XDEV_DIR" "$BINARY" "$FIXTURE" -o "$WORKDIR/xdev.gcode" > "$WORKDIR/xdev.log" 2>&1; then
            cat "$WORKDIR/xdev.log"
            exit 1
        fi
        cat "$WORKDIR/xdev.log"
        grep -F "Preset match: printer=1 (resolved='Bambu Lab X1 Carbon 0.4 nozzle') print=1 (resolved='0.20mm Standard @BBL X1C') filament=1 (resolved='Bambu PLA Basic @BBL X1C')" "$WORKDIR/xdev.log"
        if grep -E 'Invalid cross-device link|PresetBundle exception|Preset staging failed|WARNING: Using flat 3MF config' "$WORKDIR/xdev.log"; then
            exit 1
        fi
        test -s "$WORKDIR/xdev.gcode"
        echo "PASS: presets staged from a different filesystem than TMPDIR"
    fi
else
    echo "SKIP: no writable /dev/shm on this host (cross-filesystem staging case is Linux-only)"
fi

# The Orca engine has its own root (resources/orca): its info/*.json and
# flush/*.txt differ from BambuStudio's. Print::get_hrc_by_nozzle_type reads
# info/nozzle_info.json on every slice, so the root must resolve and no
# read may be swallowed ("parse …/info/nozzle_info.json … unexpected end of input").
if [ -n "$ORCA_BINARY" ]; then
    ORCA_ROOT="$(cd "$(dirname "$ORCA_BINARY")" && pwd -P)"
    cat > "$WORKDIR/model.stl" <<'STL'
solid packaged_test
facet normal 0 0 -1
outer loop
vertex 110 110 0
vertex 110 120 0
vertex 120 110 0
endloop
endfacet
facet normal 0 -1 0
outer loop
vertex 110 110 0
vertex 120 110 0
vertex 110 110 10
endloop
endfacet
facet normal -1 0 0
outer loop
vertex 110 110 0
vertex 110 110 10
vertex 110 120 0
endloop
endfacet
facet normal 1 1 1
outer loop
vertex 120 110 0
vertex 110 120 0
vertex 110 110 10
endloop
endfacet
endsolid packaged_test
STL
    python3 "$SCRIPT_DIR/resolve-orca-profiles.py" "$ORCA_ROOT/resources/profiles-orca/Snapmaker" "$WORKDIR/orca-config.json"
    # The plate is named: from OrcaSlicer 2.5 the U1's default plate is
    # Textured PEI, which "Snapmaker PLA @U1" does not print on
    # (docs/cli-reference.md, "Known upstream behaviour").
    if ! "$ORCA_BINARY" "$WORKDIR/model.stl" \
        --config "$WORKDIR/orca-config.json" \
        --machine "$ORCA_ROOT/resources/profiles-orca/Snapmaker/machine/Snapmaker U1 (0.4 nozzle).json" \
        --filament "$ORCA_ROOT/resources/profiles-orca/Snapmaker/filament/Snapmaker PLA @U1.json" \
        --process "$ORCA_ROOT/resources/profiles-orca/Snapmaker/process/0.20 Standard @Snapmaker U1 (0.4 nozzle).json" \
        --curr-bed-type "High Temp Plate" \
        -o "$WORKDIR/orca.gcode" > "$WORKDIR/orca.log" 2>&1; then
        cat "$WORKDIR/orca.log"
        exit 1
    fi
    cat "$WORKDIR/orca.log"
    grep -E "^  Engine resources: .*[/\\\\]resources[/\\\\]orca$" "$WORKDIR/orca.log"
    if grep -E 'parse (.*[/\\])?(info|flush)[/\\]' "$WORKDIR/orca.log"; then
        exit 1
    fi
    test -s "$WORKDIR/orca.gcode"
    # Orca writes extrusion amounts without a leading zero (E.12345).
    if ! grep -Eq '^G1 .*X.*Y.*E([0-9]|\.[0-9])' "$WORKDIR/orca.gcode"; then
        echo 'FAIL: Orca output has no XY extrusion moves'
        head -n 80 "$WORKDIR/orca.gcode"
        exit 1
    fi
    echo "PASS: packaged orca slice resolved its own resources root"
fi

# The Snapmaker engine finds its own profiles tree and resources root in the
# package (resources/snapmaker, src/cli_snapmaker.cpp snapmaker_profiles_dir): a named U1
# printer must resolve there, and the engine's own data reads beside it
# (info/, profiles/Snapmaker/filament/) must not be swallowed.
if [ -n "$SNAP_BINARY" ]; then
    printf 'solid snap\nfacet normal 0 0 -1\nouter loop\nvertex 0 0 0\nvertex 0 10 0\nvertex 10 0 0\nendloop\nendfacet\nfacet normal 0 -1 0\nouter loop\nvertex 0 0 0\nvertex 10 0 0\nvertex 0 0 10\nendloop\nendfacet\nfacet normal -1 0 0\nouter loop\nvertex 0 0 0\nvertex 0 0 10\nvertex 0 10 0\nendloop\nendfacet\nfacet normal 1 1 1\nouter loop\nvertex 10 0 0\nvertex 0 10 0\nvertex 0 0 10\nendloop\nendfacet\nendsolid snap\n' > "$WORKDIR/snap.stl"
    if ! "$SNAP_BINARY" "$WORKDIR/snap.stl" --printer-preset "Snapmaker U1 (0.4 nozzle)" --arrange 1 --slice 1 \
        --outputdir "$WORKDIR/snap" > "$WORKDIR/snap.log" 2>&1; then
        cat "$WORKDIR/snap.log"
        exit 1
    fi
    cat "$WORKDIR/snap.log"
    grep -E "^  Engine resources: .*[/\\\\]resources[/\\\\]snapmaker$" "$WORKDIR/snap.log"
    # A height range that states no layer height keeps the object's (the
    # engine reads one from every range, Slicing.cpp:189 at the Snapmaker pin).
    # Relative paths: the list is read by the native program.
    SNAP_ABS="$(cd "$(dirname "$SNAP_BINARY")" && pwd -P)/$(basename "$SNAP_BINARY")"
    printf '{"plates": [{"plate_name": "range", "need_arrange": true, "objects": [{"path": "snap.stl", "count": 1, "filaments": [1], "height_ranges": [{"min_z": 0, "max_z": 5, "range_params": {"sparse_infill_density": "80%%"}}]}]}]}\n' > "$WORKDIR/asm-range.json"
    if ! (cd "$WORKDIR" && "$SNAP_ABS" --load-assemble-list asm-range.json --slice 1 \
        --printer-preset "Snapmaker U1 (0.4 nozzle)" --outputdir snap-range > snap-range.log 2>&1); then
        cat "$WORKDIR/snap-range.log"
        exit 1
    fi
    test -s "$WORKDIR/snap-range/plate_1.gcode"
    grep -q RangeLayerHeightFilled "$WORKDIR/snap-range.log"
    echo "PASS: packaged snapmaker height range with no layer height keeps the object's"
    # A filament number past the run's filaments is refused (-2), as the
    # official command line refuses --load-filament-ids past the loaded
    # filaments (Snapmaker_Orca.cpp 1543 at the Snapmaker pin). This run names
    # no filament and has one. The code is read from result.json: Git Bash
    # shows 127 for every negative exit code.
    printf '{"plates": [{"plate_name": "past", "need_arrange": true, "objects": [{"path": "snap.stl", "count": 1, "filaments": [2]}]}]}\n' > "$WORKDIR/asm-past.json"
    if (cd "$WORKDIR" && "$SNAP_ABS" --load-assemble-list asm-past.json --slice 1 \
        --printer-preset "Snapmaker U1 (0.4 nozzle)" --outputdir snap-past > snap-past.log 2>&1); then
        cat "$WORKDIR/snap-past.log"
        echo 'FAIL: a filament number past the loaded filaments was not refused'
        exit 1
    fi
    python3 - "$WORKDIR/snap-past/result.json" <<'PY'
import json, sys
d = json.load(open(sys.argv[1], encoding="utf-8"))
assert d["return_code"] == -2, d
assert "filament 2, but this run has 1 filament(s)" in d["error_string"], d
PY
    test ! -e "$WORKDIR/snap-past/plate_1.gcode"
    echo "PASS: packaged snapmaker refuses a filament number past the loaded filaments (-2)"
    if grep -E 'parse (.*[/\\])?(info|flush|profiles)[/\\]|PresetBundle exception' "$WORKDIR/snap.log"; then
        exit 1
    fi
    test -s "$WORKDIR/snap/plate_1.gcode"
    grep -q '^; printer_settings_id = Snapmaker U1 (0.4 nozzle)' "$WORKDIR/snap/plate_1.gcode"
    echo "PASS: packaged snapmaker slice resolved its own profiles and resources root"

    # An explicit Snapmaker selection reports the resolved names, without
    # changing the default-profile coverage above. The process is named by its
    # old name, which resolves through renamed_from and is reported by its
    # current one. From Snapmaker Orca 2.4.2 (profiles 02.03.09) the U1's
    # generic PLA is its own preset, "Generic PLA @U1 0.4 nozzle"; plain
    # "Generic PLA" no longer lists the U1.
    if ! "$SNAP_BINARY" "$WORKDIR/snap.stl" --printer-preset "Snapmaker U1 (0.4 nozzle)" \
        --process-preset "0.20 Standard @Snapmaker U1 (0.4 nozzle)" --filament-preset "Generic PLA @U1 0.4 nozzle" --arrange 1 --slice 1 \
        --outputdir "$WORKDIR/snap-explicit" > "$WORKDIR/snap-explicit.log" 2>&1; then
        cat "$WORKDIR/snap-explicit.log"
        exit 1
    fi
    test -s "$WORKDIR/snap-explicit/plate_1.gcode"
    python3 - "$WORKDIR/snap-explicit/result.json" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
assert d["printer_preset"] == "Snapmaker U1 (0.4 nozzle)", d
assert d["process_preset"] == "0.20mm Standard @Snapmaker U1 (0.4 nozzle)", d
assert d["filament_presets"] == ["Generic PLA @U1 0.4 nozzle"], d
PY
    echo "PASS: packaged snapmaker explicit presets are reported from trusted resolution"

    # The default filament is the one Snapmaker Orca selects: a stated default
    # it does not ship leaves the selection empty, and the app's own pick then
    # takes a PLA first (PresetBundle::update_compatible) among the filaments
    # its setup guide offers for the printer (those whose printer list names
    # it). The J1 names "Snapmaker J1 PLA", which the tree does not ship, so it
    # takes the first PLA made for the J1, not the first filament of any vendor
    # (a carbon-fibre nylon). The U1 keeps the default it states and ships,
    # "Generic PLA @U1 0.4 nozzle" (Snapmaker U1 (0.4 nozzle).json in the
    # Snapmaker Orca 2.4.2 profiles).
    "$SNAP_BINARY" --list-presets --printer "Snapmaker J1 (0.4 nozzle)" > "$WORKDIR/list-j1.json"
    "$SNAP_BINARY" --list-presets --printer "Snapmaker U1 (0.4 nozzle)" > "$WORKDIR/list-u1.json"
    python3 - "$WORKDIR/list-j1.json" "$WORKDIR/list-u1.json" <<'PY'
import json, sys
j1 = json.load(open(sys.argv[1], encoding="utf-8"))
assert j1["default_filaments"] == ["PolyLite PLA @J1"], j1["default_filaments"]
assert any(r.startswith("filament 'PolyLite PLA @J1'") and "Snapmaker J1 PLA" in r for r in j1["defaults_replaced"]), j1["defaults_replaced"]
u1 = json.load(open(sys.argv[2], encoding="utf-8"))
assert u1["default_filaments"] == ["Generic PLA @U1 0.4 nozzle"], u1["default_filaments"]
PY
    echo "PASS: packaged snapmaker prefers a PLA when the printer's default filament is not shipped (J1)"
fi
