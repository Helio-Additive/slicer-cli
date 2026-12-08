#!/usr/bin/env bash
# Every unknown setting a run reports has a name.
#
# A project saved by Bambu Studio carries one line with no key for every object
# (<metadata face_count="..."/> in Metadata/model_settings.config). That line is
# not a setting. BambuStudio and OrcaSlicer skip it when they read a project;
# Snapmaker Orca does not, and recorded it as an unknown setting with an empty
# name (src/cli_load_project_archive.cpp drops it now). This test slices the
# Bambu-made fixture on each packaged engine and requires that:
#   - the run succeeds and still reports the real unknown settings by name;
#   - no name is empty, in result.json (the run and each plate) and in the
#     config_unknown_keys event.
# Usage: tests/test-unknown-setting-names.sh /path/to/slicer_cli[.exe] [/path/to/slicer_cli-orcaslicer[.exe] [/path/to/slicer_cli-snapmaker[.exe]]]
set -euo pipefail

BINARY="${1:?usage: $0 /path/to/slicer_cli [/path/to/slicer_cli-orcaslicer [/path/to/slicer_cli-snapmaker]]}"
ORCA_BINARY="${2:-}"
SNAP_BINARY="${3:-}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
FIXTURE="$SCRIPT_DIR/fixtures/calib_base.3mf"
WORKDIR="$(mktemp -d)"
trap 'rm -rf "$WORKDIR"' EXIT

# The fixture must keep its line with no key, or this test checks nothing.
python3 - "$FIXTURE" <<'PY'
import sys, zipfile
text = zipfile.ZipFile(sys.argv[1]).read("Metadata/model_settings.config").decode("utf-8")
assert "<metadata face_count=" in text, "the fixture has no object line without a key"
PY

# check NAME BINARY ARGS... : slice plate 1 and read what the run reported.
check() {
    local name=$1; shift
    if ! "$@" --slice 1 --outputdir "$WORKDIR/$name" > "$WORKDIR/$name.out" 2> "$WORKDIR/$name.err"; then
        cat "$WORKDIR/$name.out" "$WORKDIR/$name.err"
        echo "FAIL: $name did not slice the fixture"
        exit 1
    fi
    python3 - "$WORKDIR/$name/result.json" "$WORKDIR/$name.out" <<'PY'
import json, sys
result = json.load(open(sys.argv[1], encoding="utf-8"))
assert result["return_code"] == 0, result
names = result["unknown_settings"]
assert names, "the fixture states settings this engine does not have; none were reported"
assert all(names), "result.json reports an unknown setting with an empty name: %r" % names[:5]
for plate in result["sliced_plates"]:
    assert all(plate["unknown_settings"]), "plate %s reports an empty name" % plate["id"]
prefix = "[[SLICER_EVENT]] "
events = []
for line in open(sys.argv[2], encoding="utf-8", errors="replace"):
    if line.startswith(prefix):
        event = json.loads(line[len(prefix):])
        if event.get("event") == "config_unknown_keys":
            events.append(event)
assert events, "no config_unknown_keys event"
for event in events:
    assert event["keys"] and all(event["keys"]), "the event reports an empty name: %r" % event["keys"][:5]
    assert event["count"] == len(event["keys"]), event
PY
    echo "PASS: $name reports every unknown setting by name"
}

check bambu "$BINARY" "$FIXTURE"
if [ -n "$ORCA_BINARY" ]; then
    check orca "$ORCA_BINARY" "$FIXTURE" --printer-preset "Bambu Lab X1 Carbon 0.4 nozzle" \
        --process-preset "0.20mm Standard @BBL X1C" --filament-preset "Bambu PLA Basic @BBL X1C"
fi
if [ -n "$SNAP_BINARY" ]; then
    check snapmaker "$SNAP_BINARY" "$FIXTURE" --printer-preset "Snapmaker U1 (0.4 nozzle)"
fi
