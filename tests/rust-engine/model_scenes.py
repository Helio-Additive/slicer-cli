#!/usr/bin/env python3
"""Several objects at a time, moved and copied by plate actions, as the C++ programs slice them.

Every case is a difference that a random run over models, presets, plate actions and settings found and reduced: a
printer's settings, the model files and the flags beside them. The answers in data/model_scenes.json.gz (exit code,
sentences, events, result.json, and the lines and SHA-256 of each plate's G-code as in model_settings.py) are those of the C++
programs on one worker thread; `--record` writes them, never from the Rust engine:

    python3 tests/rust-engine/model_scenes.py <C++ program> --record <engine> <settings.json> <model>... -- <flag>...

Usage: python3 tests/rust-engine/model_scenes.py <slicer_cli-rust> [--jobs N] [--only TEXT]
"""
import base64
import concurrent.futures
import glob
import gzip
import hashlib
import json
import os
import subprocess
import sys
import tempfile

from benchy_settings import ROOT, Fuzz, gcode_of

DATA = os.path.join(ROOT, "tests/rust-engine/data/model_scenes.json.gz")


def sliced(program, engine, settings, models, flags):
    """What the program, the C++ one for no engine flag, answers for one case."""
    rust = "rust" in os.path.basename(program)
    with tempfile.TemporaryDirectory() as folder:
        config, out = os.path.join(folder, "settings.json"), os.path.join(folder, "out")
        with open(config, "w") as f:
            json.dump(settings, f)
        os.mkdir(out)
        paths = []
        for name, body in models:
            paths.append(os.path.join(folder, name))
            with open(paths[-1], "wb") as f:
                f.write(body)
        env = dict(os.environ, TMPDIR=folder)
        if rust:
            env.update(UNFINISHED_ENGINE="1", LIGHTNING_INTERSECTION_START="0", FUZZY_SKIN_SEED="5489")
        call = [program, *(["--engine", engine] if rust else ["--no-plate-pictures"]), "--config", config,
                *flags, "--slice", "0", "--outputdir", out, *paths]
        run = subprocess.run(call, capture_output=True, text=True, errors="replace", env=env, cwd=folder)
        told = run.stdout + "\n" + run.stderr
        plates = {}
        for path in sorted(glob.glob(os.path.join(out, "*.gcode"))):
            data = gcode_of(engine, path)
            plates[os.path.basename(path)] = [data.count(b"\n"), hashlib.sha256(data).hexdigest()]
        return {"code": run.returncode, "text": Fuzz.sentence(told).replace(folder, ""), "plates": plates,
                "events": Fuzz.events(told, (out, "out"), (folder, "")),
                "result": Fuzz.result_of(os.path.join(out, "result.json"), (out, "out"), (folder, ""))}


def record(program, engine, settings, rest):
    models, flags = rest[:rest.index("--")], rest[rest.index("--") + 1:]
    data = {"models": {}, "cases": []}
    if os.path.exists(DATA):
        with gzip.open(DATA) as f:
            data = json.load(f)
    with open(settings) as f:
        settings = json.load(f)
    bodies = []
    for path in models:
        with open(path, "rb") as f:
            bodies.append((os.path.basename(path), f.read()))
        data["models"][bodies[-1][0]] = base64.b64encode(gzip.compress(bodies[-1][1], 9, mtime=0)).decode()
    case = {"engine": engine, "models": [name for name, _ in bodies], "flags": flags, "settings": settings}
    case["answer"] = sliced(program, engine, settings, bodies, flags)
    alike = ("engine", "models", "flags", "settings")
    data["cases"] = [c for c in data["cases"] if any(c[k] != case[k] for k in alike)] + [case]
    with open(DATA, "wb") as f:
        f.write(gzip.compress(json.dumps(data, sort_keys=True).encode(), 9, mtime=0))
    print(f"{engine} {case['models']} {flags}: {case['answer']['code']} {case['answer']['plates']}")
    return 0


def main():
    args = sys.argv[1:]
    if args[1:2] == ["--record"]:
        return record(os.path.abspath(args[0]), args[2], args[3], args[4:])
    jobs, only = 3, ""
    while len(args) > 2:
        value, flag = args.pop(), args.pop()
        if flag == "--jobs":
            jobs = int(value)
        elif flag == "--only":
            only = value
        else:
            sys.exit(__doc__)
    if len(args) != 1:
        sys.exit(__doc__)
    with gzip.open(DATA) as f:
        data = json.load(f)
    bodies = {name: gzip.decompress(base64.b64decode(body)) for name, body in data["models"].items()}
    names = [f"{c['engine']} {' '.join(c['models'])} {' '.join(c['flags'])}" for c in data["cases"]]
    cases = [(n, c) for n, c in zip(names, data["cases"]) if only in n]
    failed = 0
    with concurrent.futures.ThreadPoolExecutor(jobs) as pool:
        answers = pool.map(lambda c: sliced(os.path.abspath(args[0]), c[1]["engine"], c[1]["settings"],
                                            [(n, bodies[n]) for n in c[1]["models"]], c[1]["flags"]), cases)
        for (name, case), answer in zip(cases, answers):
            if other := [k for k, v in case["answer"].items() if answer[k] != v]:
                failed += 1
                print(f"FAIL {name}: other {', '.join(other)}")
                for k in other:
                    print(f"  C++  {str(case['answer'][k])[:300]}\n  Rust {str(answer[k])[:300]}")
    print(f"{len(cases) - failed} of {len(cases)} cases as the C++ programs")
    return 1 if failed or not cases else 0


if __name__ == "__main__":
    sys.exit(main())
