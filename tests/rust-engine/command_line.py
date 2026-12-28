"""The command line of slicer_cli-rust against the three C++ programs: what it lists, how it helps, what it refuses.

data/command_line.json.gz holds the answers of slicer_cli, slicer_cli-orcaslicer and slicer_cli-snapmaker: --list-flags,
--list-settings, --help, --engine-info on files of this repository, and the exit status, the error lines and result.json of
command lines that end before a slice. slicer_cli-rust must answer the same for each engine. A flag that nothing carries out yet
(cli_flag_support.rs `NOT_CARRIED_OUT`) is the one difference it may show: it says so in these documents and refuses the call.

Usage: python3 command_line.py <slicer_cli-rust>
       python3 command_line.py <folder with the three C++ programs and their resources> --record
"""
import gzip
import json
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EXPECTED = os.path.join(ROOT, "tests/rust-engine/data/command_line.json.gz")
PROGRAMS = {"bambu": "slicer_cli", "orca": "slicer_cli-orcaslicer", "snapmaker": "slicer_cli-snapmaker"}
WAITING = "nothing in it carries the flag out"
MARK = "  [not supported: refuses with the reason]"
FILES = ["tests/rust-engine/fixtures/Cube_25.6.stl", "tests/fixtures/calib_base.3mf", "tests/fixtures/calib_base_orca.3mf", "tests/fixtures/calib_base_snapmaker.3mf",
         "crates/libslic3r/tests/data/painted_cube.3mf", "crates/libslic3r/tests/data/painted_cube_tagged.3mf", "README.md", "tests/no-such-file.3mf"]

# A value of each kind that is wrong, or right in a way worth checking, for a few settings and for every other flag.
VALUES = {"bool": ["2", ""], "bools": ["1,x", "0,1"], "int": ["x", " 7", "7 ", "3.5"], "ints": ["1,x", "1,2"], "float": ["x", "0x10", "50%"], "floats": ["1,x", "0.4,0.6"],
          "percent": ["x", "15"], "percents": ["1%,x"], "float_or_percent": ["x", "5%"], "string": ["", "--x"], "strings": ["a;b", "\"a;b"], "enum": ["nowhere", "0"], "enums": ["nowhere"],
          "point": ["1", "1x2"], "points": ["0x0;1x1", "1x2,3x4"], "other": ["x"]}
OWN = ["", "x", "0", "-1", "1,2", "5:2,6:3", "2:2", "low", "100", "nan", "3,5,", "3,,5"]
CALLS = [["--no-such"], ["-x", "1"], ["---slice=1"], ["--=5"], ["-psn_0_1"], ["--slice=foo", "--outputdir=out"], ["--slice=-3", "--outputdir=out"], ["--outputdir", "out", "--no-such", "--slice", "2"],
         ["-o", "--slice", "--no-such"], ["--", "--slice", "1"], ["--metadata-name=a", "--metadata-value=b;c"], ["--metadata-name=a", "--metadata-name=b", "--metadata-value=b;c"], ["--wipe-tower-filament=1"],
         ["--spiral-mode=1"], ["--layer-height=0"], ["--wall-loops=-1", "--nozzle-diameter=0.001"], ["--arrange=x", "--slice=1", "--outputdir=out"], ["--camera-view"], ["--post-process=x"], ["--host-type=octoprint"],
         ["--slice=1", "--outputdir=out", "--list-flags"], ["--slice=1", "--outputdir=out", "--engine-info", "x"], ["--slice", "1", "--outputdir", "out"], ["--filament-map-mode=Default"], ["--cut=5"], ["--sla"], []]


def run(command, folder, words):
    done = subprocess.run(command + words, cwd=folder, capture_output=True, stdin=subprocess.DEVNULL,
                          env=dict(os.environ, UNFINISHED_ENGINE="1"))
    clean = lambda data: data.decode(errors="replace")
    errors = [line for line in clean(done.stderr).splitlines() if line.strip() and "Engine resources" not in line and not line.startswith("PP ")]
    return done.returncode, clean(done.stdout), errors


def call(command, words):
    with tempfile.TemporaryDirectory() as folder:
        status, _, errors = run(command, folder, words)
        # The folder is another one in every run.
        errors = [line.replace(os.path.realpath(folder), "FOLDER").replace(folder, "FOLDER") for line in errors]
        path = os.path.join(folder, "out", "result.json")
        result = json.load(open(path)) if os.path.exists(path) else None
        if result:
            result = {key: result[key] for key in ("return_code", "plate_index", "error_string", "engine")}
        return [status, errors[:4], result]


def in_parallel(command, calls):
    with ThreadPoolExecutor(3) as pool:
        return list(pool.map(lambda words: call(command, words), calls))


def calls_of(flags, settings):
    """Every flag of the command line, and every ninth setting of each type with its wrong values."""
    calls, seen = list(CALLS), {}
    for flag in flags["flags"]:
        for value in (VALUES.get(flag["type"], []) if flag["source"] == "official" and "type" in flag else OWN if flag["takes_value"] else ["1", "x"]):
            calls.append([f"{flag['flag']}={value}"])
        calls.append([flag["flag"]])
    for setting in settings["settings"]:
        seen[setting["type"]] = seen.get(setting["type"], -1) + 1
        if seen[setting["type"]] % 9 == 0:
            calls += [[f"--{setting['key'].replace('_', '-')}={value}"] for value in VALUES.get(setting["type"], ["x"])]
    # These run, list or time, and the pipe is there on Linux only.
    skip = re.compile(r"^(--help|-h|--gcode-timing|--printer-vendor-bbl|--list-|--layout|--pipe)")
    return [words for words in calls if not (len(words) == 1 and skip.match(words[0]))]


def answers(command):
    ask = lambda words: run(command, ROOT, words)
    flags, settings = json.loads(ask(["--list-flags"])[1]), json.loads(ask(["--list-settings"])[1])
    flags["flags"] = [flag for flag in flags["flags"] if flag["flag"] != "--pipe"]
    helped = re.sub(r"\n  --pipe .*\n( {10}.*\n)?", "\n", ask(["--help"])[1]).replace(command[0], "PROGRAM")
    return {"flags": flags, "settings": settings, "help": helped,
            "info": {name: [*ask(["--engine-info", name])[:2]] for name in FILES}}


def without_waiting(document):
    """The listing without what waits, and the flags that do."""
    waiting = set()
    for entry in document.get("flags", document.get("settings", [])):
        for key in ("refusal", "refused_as_flag"):
            if WAITING in entry.get(key, ""):
                waiting.add(entry.get("flag") or "--" + entry["key"].replace("_", "-"))
                del entry[key]
                if key == "refusal":
                    entry["supported"] = True
    return document, waiting


def main():
    if "--record" in sys.argv:
        recorded = {}
        for engine, name in PROGRAMS.items():
            command = [os.path.join(os.path.abspath(sys.argv[1]), name)]
            recorded[engine] = answers(command)
            calls = calls_of(recorded[engine]["flags"], recorded[engine]["settings"])
            recorded[engine]["calls"] = [list(pair) for pair in zip(calls, in_parallel(command, calls))]
            # The catalogues are the package's, not the program's.
            for status_and_text in recorded[engine]["info"].values():
                status_and_text[1] = without_catalogues(status_and_text[1])
        with open(EXPECTED, "wb") as out, gzip.GzipFile(filename="", mode="wb", fileobj=out, mtime=0) as packed:
            packed.write(json.dumps(recorded, separators=(",", ":")).encode())
        print("command-line: recorded", {engine: len(recorded[engine]["calls"]) for engine in recorded})
        return 0
    program = os.path.abspath(sys.argv[1])
    expected = json.loads(gzip.open(EXPECTED).read())
    problems, count = [], 0
    for engine, want in expected.items():
        command = [program, "--engine", engine]
        got = answers(command)
        listed, waiting = without_waiting(got["flags"])
        settings, of_settings = without_waiting(got["settings"])
        # The listing of Snapmaker Orca's program names another reason for this one.
        waiting |= of_settings | {"--simplify-keep-paint"}
        got["info"] = {name: [status, without_catalogues(text)] for name, (status, text) in got["info"].items()}
        text = lambda document: document.replace(MARK, "").replace("  [accepted; no effect: slicer-cli keeps no settings between runs]", "")
        for name, same in [("--list-flags", listed == want["flags"]), ("--list-settings", settings == want["settings"]), ("--engine-info", got["info"] == want["info"]),
                           ("--help", text(got["help"].split("\n=== This program ===")[0]) == text(want["help"]))]:
            count += 1
            if not same:
                problems.append(f"{engine} {name} differs")
        # A negative status: the C++ program ends with an exception; here the value is refused.
        calls = [(words, answer) for words, answer in want["calls"] if answer[0] >= 0]
        for (words, answer), seen in zip(calls, in_parallel(command, [words for words, _ in calls])):
            count += 1
            waits = any(WAITING in line and line.split(" ")[0] in waiting for line in seen[1])
            if seen != answer and not waits:
                problems.append(f"{engine} {words}: {json.dumps(seen)[:300]}, the C++ {json.dumps(answer)[:300]}")
    print(f"command-line: {count - len(problems)} of {count} equal" + "".join("\n" + problem for problem in problems[:40]))
    return 1 if problems else 0


def without_catalogues(text):
    try:
        document = json.loads(text)
    except ValueError:
        return text
    for key in ("engines", "fits", "recommended"):
        document.pop(key, None)
    return json.dumps(document, sort_keys=True)


if __name__ == "__main__":
    sys.exit(main())
