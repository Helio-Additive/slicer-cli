#!/usr/bin/env bash
# Every unknown setting a run reports has a name.
#
# A project saved by Bambu Studio carries one line with no key for every object
# (<metadata face_count="..."/> in Metadata/model_settings.config). That line is
# not a setting. BambuStudio and OrcaSlicer skip it when they read a project;
# Snapmaker Orca does not, and recorded it as an unknown setting with an empty
# name (src/cli_load_project_archive.cpp drops it now). This test slices the
# Bambu-made fixture on each packaged engine and requires that:
#   - the run succeeds and reports a setting no engine has, by its name, in
#     result.json (the run and each plate) and in the config_unknown_keys event;
#   - the three places report the same names, and no name is empty.
# Usage: tests/test-unknown-setting-names.sh /path/to/slicer_cli[.exe] [/path/to/slicer_cli-orcaslicer[.exe] [/path/to/slicer_cli-snapmaker[.exe]]]
set -euo pipefail

BINARY="${1:?usage: $0 /path/to/slicer_cli [/path/to/slicer_cli-orcaslicer [/path/to/slicer_cli-snapmaker]]}"
ORCA_BINARY="${2:-}"
SNAP_BINARY="${3:-}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
FIXTURE="$SCRIPT_DIR/fixtures/calib_base.3mf"
WORKDIR="$(mktemp -d)"
trap 'rm -rf "$WORKDIR"' EXIT

# The project under test: the fixture, which must keep its line with no key,
# plus one setting no engine has. That name must come through on every engine.
NAMED=slicer_cli_test_setting_no_engine_has
python3 - "$FIXTURE" "$WORKDIR/project.3mf" "$NAMED" <<'PY'
import json, sys, zipfile
src, dst, named = sys.argv[1:4]
with zipfile.ZipFile(src) as zin, zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        data = zin.read(item.filename)
        if item.filename == "Metadata/model_settings.config":
            assert b"<metadata face_count=" in data, "the fixture has no object line without a key"
        if item.filename == "Metadata/project_settings.config":
            settings = json.loads(data)
            settings[named] = "1"
            data = json.dumps(settings, indent=4).encode("utf-8")
        zout.writestr(item, data)
PY
PROJECT="$WORKDIR/project.3mf"

# check NAME BINARY ARGS... : slice plate 1 and read what the run reported.
check() {
    local name=$1; shift
    if ! "$@" --slice 1 --outputdir "$WORKDIR/$name" > "$WORKDIR/$name.out" 2> "$WORKDIR/$name.err"; then
        cat "$WORKDIR/$name.out" "$WORKDIR/$name.err"
        echo "FAIL: $name did not slice the project"
        exit 1
    fi
    python3 - "$WORKDIR/$name/result.json" "$WORKDIR/$name.out" "$NAMED" <<'PY'
import json, sys
named = sys.argv[3]
result = json.load(open(sys.argv[1], encoding="utf-8"))
assert result["return_code"] == 0, result
names = result["unknown_settings"]
assert named in names, "result.json does not report the unknown setting %s: %r" % (named, names[:5])
assert all(names), "result.json reports an unknown setting with an empty name: %r" % names[:5]
assert result["sliced_plates"], result
for plate in result["sliced_plates"]:
    assert plate["unknown_settings"] == names, "plate %s reports other names than the run" % plate["id"]
prefix = "[[SLICER_EVENT]] "
events = []
for line in open(sys.argv[2], encoding="utf-8", errors="replace"):
    if line.startswith(prefix):
        event = json.loads(line[len(prefix):])
        if event.get("event") == "config_unknown_keys":
            events.append(event)
assert events, "no config_unknown_keys event"
for event in events:
    assert all(event["keys"]), "the event reports an empty name: %r" % event["keys"][:5]
    assert event["count"] == len(event["keys"]), event
reported = set(key for event in events for key in event["keys"])
assert set(names) <= reported, "result.json reports names the events do not: %r" % sorted(set(names) - reported)[:5]
PY
    echo "PASS: $name reports every unknown setting by name"
}

check bambu "$BINARY" "$PROJECT"
if [ -n "$ORCA_BINARY" ]; then
    check orca "$ORCA_BINARY" "$PROJECT" --printer-preset "Bambu Lab X1 Carbon 0.4 nozzle" \
        --process-preset "0.20mm Standard @BBL X1C" --filament-preset "Bambu PLA Basic @BBL X1C"
fi
if [ -n "$SNAP_BINARY" ]; then
    check snapmaker "$SNAP_BINARY" "$PROJECT" --printer-preset "Snapmaker U1 (0.4 nozzle)"
fi
