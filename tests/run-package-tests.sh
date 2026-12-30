#!/usr/bin/env bash
# The package tests CI runs on an unpacked release package, in three groups so
# that each group is a job of its own. Every test belongs to one group; the
# groups together are the whole set. Stops at the first test that fails.
#
# Usage: tests/run-package-tests.sh GROUP PACKAGE_ROOT
#   GROUP: slice-path | projects | presets
set -euo pipefail

GROUP="${1:?usage: $0 slice-path|projects|presets PACKAGE_ROOT}"
ROOT="${2:?usage: $0 slice-path|projects|presets PACKAGE_ROOT}"
TESTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"

# Programs: at the package root (macOS, Windows) or in bin/ (Linux).
OS=linux; DIR="$ROOT/bin"; EXE=""; PYTHON=python3
case "$(uname -s)" in
    Darwin) OS=macos; DIR="$ROOT" ;;
    MINGW*|MSYS*|CYGWIN*) OS=windows; DIR="$ROOT"; EXE=.exe; PYTHON=python ;;
esac
B="$DIR/slicer_cli$EXE"; O="$DIR/slicer_cli-orcaslicer$EXE"; S="$DIR/slicer_cli-snapmaker$EXE"
for program in "$B" "$O" "$S"; do "$program" --help > /dev/null; done

# t FILE ARGS... : one test, with the time it took.
t() {
    local file=$1 start=$SECONDS; shift
    echo "== $file"
    case "$file" in
        *.py) "$PYTHON" "$TESTS/$file" "$@" ;;
        *) bash "$TESTS/$file" "$@" ;;
    esac
    echo "== $file took $((SECONDS - start)) s"
}

case "$GROUP" in
slice-path)
    # The complete slice path (--slice, --arrange, presets by name, --export-3mf,
    # --info, --list-presets) and the default-path checks, on both engines. The
    # three scripts it runs when called by itself are in the projects group.
    export SLICE_PATH_ONLY=1
    t test-complete-slice-path.sh "$B" "$O"
    ;;
projects)
    t test-pr35-findings.sh "$B" "$O"
    t test_refusal_sentences.sh "$B" "$O"
    t test-product-invariants.sh "$B" "$O"
    # A project sliced for another printer keeps its maker's settings.
    t test-printer-change.sh "$B" "$O" "$S"
    # What a run reads from its input and reports about it.
    t test-project-inputs.sh "$B" "$O" "$S"
    ;;
presets)
    # A packaged slice must resolve presets from the package and read the
    # resource folders without a swallowed parse error (libslic3r logs
    # "parse info/…" and continues on its hardcoded tables).
    [ $OS = linux ] || t test-packaged-slice.sh "$B" "$O" "$S"
    # A project line with no key is never reported as an unknown setting.
    t test-unknown-setting-names.sh "$B" "$O" "$S"
    # Settings files and projects that name their parents, and a project
    # moved to another printer (an H2D project given the H2D 0.6 mm printer).
    [ $OS = windows ] || t test-inherits-inputs.sh "$B" "$O"
    if [ $OS = macos ]; then
        # --list-settings: the settings table of both engines as JSON.
        t test_list_settings.sh "$B" "$O"
        # --list-flags: the flags of every binary as JSON.
        t test_list_flags.sh "$B" "$O" "$S"
    fi
    t test_model_imports.py "$B" "$O" "$S"
    # A person's own presets (--user-presets), by name, on every engine.
    t test-user-presets.sh "$B" "$O" "$S"
    # Refusals carry the engine's reason and the setting to change.
    t test-error-messages.sh "$B" "$O" "$S"
    # --presets-catalog: every printer against its own --list-presets --printer run.
    t test_presets_catalog.py "$B" "$O" "$S"
    ;;
*) echo "unknown group: $GROUP" >&2; exit 2 ;;
esac
echo "PASS: package tests, group $GROUP"
