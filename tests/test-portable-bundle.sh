#!/usr/bin/env bash
set -euo pipefail

PACKAGE_ROOT="${1:?Usage: $0 <package-root>}"
PACKAGE_ROOT="$(cd "$PACKAGE_ROOT" && pwd -P)"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
FIXTURES="$SCRIPT_DIR/fixtures"

test -x "$PACKAGE_ROOT/bin/slicer_cli"
test -x "$PACKAGE_ROOT/bin/slicer_cli-orcaslicer"
test -x "$PACKAGE_ROOT/bin/slicer_cli-snapmaker"
test -f "$PACKAGE_ROOT/bin/manifest.json"
# The archive publishes binaries only under bin/, with no symlinks anywhere.
test ! -e "$PACKAGE_ROOT/slicer_cli"
test ! -e "$PACKAGE_ROOT/slicer_cli-orcaslicer"
test ! -e "$PACKAGE_ROOT/slicer_cli-snapmaker"
test ! -e "$PACKAGE_ROOT/manifest.json"
test -z "$(find "$PACKAGE_ROOT" -type l -print -quit)"
test -d "$PACKAGE_ROOT/resources/profiles/BBL/machine"
test -f "$PACKAGE_ROOT/resources/profiles/BBL.json"
test -d "$PACKAGE_ROOT/resources/profiles-orca/Snapmaker/machine"
# Snapmaker's own tree, once, under its resources root (src/cli_snapmaker.cpp snapmaker_profiles_dir).
test -d "$PACKAGE_ROOT/resources/snapmaker/profiles/Snapmaker/machine"
test -n "$(find "$PACKAGE_ROOT/THIRD_PARTY_LICENSES" -type f -print -quit)"
test -f "$FIXTURES/calib_base.3mf"

# The CLI reads explicit JSON overrides; it does not walk `inherits`. Resolve
# the packaged Snapmaker parents on the test host, as a calling app must do.
CONFIG_DIR="$(mktemp -d)"
# The container has no Python: it copies result.json out for the host to check.
RESULT_DIR="$(mktemp -d)"
trap 'rm -rf "$CONFIG_DIR" "$RESULT_DIR"' EXIT
python3 "$SCRIPT_DIR/resolve-orca-profiles.py" "$PACKAGE_ROOT/resources/profiles-orca/Snapmaker" "$CONFIG_DIR/config.json"

# The container runs the package's own architecture.
case "$(file -b "$PACKAGE_ROOT/bin/slicer_cli")" in
    *aarch64*) DOCKER_PLATFORM=linux/arm64 ;;
    *)         DOCKER_PLATFORM=linux/amd64 ;;
esac

# Mount only the archive and test inputs: source-checkout fallbacks must not
# satisfy profile lookup, and network access must not supply missing inputs.
docker run --rm --platform "$DOCKER_PLATFORM" --network none -i \
    -v "$PACKAGE_ROOT:/package-input:ro" \
    -v "$FIXTURES:/fixtures:ro" \
    -v "$CONFIG_DIR:/resolved:ro" \
    -v "$RESULT_DIR:/result" \
    --workdir /tmp \
    ubuntu:22.04 \
    sh -seu <<'CONTAINER'
# Use the container filesystem as an extracted installation would. In
# particular, preset staging must not depend on host-bind copy_file semantics.
cp -R /package-input /package
/package/bin/slicer_cli --help >/dev/null
/package/bin/slicer_cli-orcaslicer --help >/dev/null
/package/bin/slicer_cli-snapmaker --help >/dev/null
test -f /package/bin/manifest.json
test -z "$(find /package -type l -print -quit)"

# This existing 3MF names all three Bambu presets. A successful process alone
# is insufficient: explicitly reject the silent flat-config fallback.
if ! /package/bin/slicer_cli /fixtures/calib_base.3mf -o /tmp/bambu.gcode > /tmp/bambu.log 2>&1; then
    cat /tmp/bambu.log
    exit 1
fi
cat /tmp/bambu.log
grep -F "  Engine resources: /package/resources" /tmp/bambu.log
grep -F "Preset match: printer=1 (resolved='Bambu Lab X1 Carbon 0.4 nozzle') print=1 (resolved='0.20mm Standard @BBL X1C') filament=1 (resolved='Bambu PLA Basic @BBL X1C')" /tmp/bambu.log
if grep -F 'WARNING: Using flat 3MF config' /tmp/bambu.log; then
    exit 1
fi
# libslic3r logs a failed resource read and continues on its hardcoded tables
# (Print.cpp get_filament_temp_type: "parse info/filament_info.json got a …
# parse_error"); a swallowed read must fail the package.
if grep -E 'parse (.*/)?(info|flush|filament_mixing)/|PresetBundle exception' /tmp/bambu.log; then
    exit 1
fi
test -s /tmp/bambu.gcode
grep -Eq '^G1 .*X.*Y.*E[0-9]' /tmp/bambu.gcode

# A closed tetrahedron exercises Orca STL loading with complete settings
# resolved from its packaged profiles, including the parent configurations.
cat > /tmp/model.stl <<'STL'
solid portable_test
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
endsolid portable_test
STL
if ! /package/bin/slicer_cli-orcaslicer /tmp/model.stl \
    --config /resolved/config.json \
    --machine '/package/resources/profiles-orca/Snapmaker/machine/Snapmaker U1 (0.4 nozzle).json' \
    --filament '/package/resources/profiles-orca/Snapmaker/filament/Snapmaker PLA @U1.json' \
    --process '/package/resources/profiles-orca/Snapmaker/process/0.20 Standard @Snapmaker U1 (0.4 nozzle).json' \
    --curr-bed-type 'High Temp Plate' \
    -o /tmp/orca.gcode > /tmp/orca.log 2>&1; then
    cat /tmp/orca.log
    exit 1
fi
cat /tmp/orca.log
# The Orca engine's own root: resources/orca (its info/*.json and flush/*.txt
# are not BambuStudio's bytes). Print::get_hrc_by_nozzle_type reads
# info/nozzle_info.json on every slice; a swallowed read logs "parse …".
grep -F "  Engine resources: /package/resources/orca" /tmp/orca.log
if grep -E 'parse (.*/)?(info|flush)/' /tmp/orca.log; then
    exit 1
fi
test -s /tmp/orca.gcode
if ! grep -Eq '^G1 .*X.*Y.*E([0-9]|\.[0-9])' /tmp/orca.gcode; then
    echo 'FAIL: Orca output has no XY extrusion moves'
    head -n 80 /tmp/orca.gcode
    exit 1
fi
# The Snapmaker engine resolves a named U1 from its packaged profiles tree and
# reads its own data beside it (resources/snapmaker): no swallowed read.
if ! /package/bin/slicer_cli-snapmaker /tmp/model.stl --printer-preset 'Snapmaker U1 (0.4 nozzle)' \
    --arrange 1 --slice 1 --outputdir /tmp/snap > /tmp/snap.log 2>&1; then
    cat /tmp/snap.log
    exit 1
fi
cat /tmp/snap.log
grep -F "  Engine resources: /package/resources/snapmaker" /tmp/snap.log
if grep -E 'parse (.*/)?(info|flush|profiles)/' /tmp/snap.log; then
    exit 1
fi
grep -q '^; printer_settings_id = Snapmaker U1 (0.4 nozzle)' /tmp/snap/plate_1.gcode
cp /tmp/snap/result.json /result/snap-result.json
echo 'PASS: all three packaged engines sliced in the clean offline container'

# Preset staging across filesystems: /package sits on the container's
# overlayfs and /dev/shm is a tmpfs, so copy_file copies between two devices
# (EXDEV from copy_file_range on Linux) and staging must still load the
# presets (src/cli_preset_staging.cpp stage_file_copy). The devices are checked first, so the
# case can never pass without crossing filesystems.
XDEV_DIR="$(mktemp -d /dev/shm/slicer_cli_xdev.XXXXXX)"
if [ "$(stat -c %d /package)" = "$(stat -c %d "$XDEV_DIR")" ]; then
    echo 'FAIL: /dev/shm and /package are on one device; the cross-filesystem case would prove nothing'
    exit 1
fi
if ! TMPDIR="$XDEV_DIR" /package/bin/slicer_cli /fixtures/calib_base.3mf -o /tmp/xdev.gcode > /tmp/xdev.log 2>&1; then
    cat /tmp/xdev.log
    exit 1
fi
grep -F "Preset match: printer=1 (resolved='Bambu Lab X1 Carbon 0.4 nozzle') print=1 (resolved='0.20mm Standard @BBL X1C') filament=1 (resolved='Bambu PLA Basic @BBL X1C')" /tmp/xdev.log
if grep -E 'Invalid cross-device link|PresetBundle exception|Preset staging failed|WARNING: Using flat 3MF config' /tmp/xdev.log; then
    exit 1
fi
test -s /tmp/xdev.gcode
echo 'PASS: presets staged from overlayfs into a tmpfs TMPDIR'
CONTAINER

# The U1's default process is listed under its old name; result.json reports
# the preset's current name (its renamed_from holds the old one). The U1's
# default filament is its own generic PLA from Snapmaker Orca 2.4.2.
python3 - "$RESULT_DIR/snap-result.json" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
assert d["printer_preset"] == "Snapmaker U1 (0.4 nozzle)", d
assert d["process_preset"] == "0.20mm Standard @Snapmaker U1 (0.4 nozzle)", d
assert d["filament_presets"] == ["Generic PLA @U1 0.4 nozzle"], d
PY
echo 'PASS: the packaged Snapmaker result names its resolved presets'
