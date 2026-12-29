"""Several model files on one plate against the C++ programs: where `--slice 1` puts them (Arrange.cpp and libnest2d of the
engine), what it says when they do not fit, and the G-code.

The jobs are those of scripts/parity/arrange_fuzz.py by their seeds, on the printers of data/benchy_settings.json.gz. The answers
in data/model_files_arranged.json are those of the C++ programs on one worker thread.

Usage: model_files_arranged.py <slicer_cli-rust>
       model_files_arranged.py <C++ program> --record bambu|orca|snapmaker
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import gzip
import json
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts/parity"))
from arrange_fuzz import run_job, write_job  # noqa: E402

DATA = Path(__file__).with_name("data")
ANSWERS = DATA / "model_files_arranged.json"
SEEDS = {"bambu": range(1, 9), "orca": range(1, 13), "snapmaker": range(1, 9)}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("program", type=Path)
    p.add_argument("--record", choices=list(SEEDS))
    a = p.parse_args()
    program = str(a.program.resolve())
    with gzip.open(DATA / "benchy_settings.json.gz") as f:
        of_test = json.load(f)["bases"]
    # One filament each: a preset of several is named with them.
    bases = {engine: [b["settings"] for name, b in sorted(of_test.items()) if name.startswith(engine + ": ") and "|" not in name] for engine in SEEDS}
    answers = json.loads(ANSWERS.read_text()) if ANSWERS.exists() else {}

    def job(at):
        engine, seed = at
        with tempfile.TemporaryDirectory() as folder:
            call = write_job(folder, seed, bases[engine])
            return at, run_job([program] if a.record else [program, "--engine", engine], folder, call, "out")

    failed = False
    with ThreadPoolExecutor(3) as pool:
        for (engine, seed), answer in pool.map(job, [(engine, seed) for engine in SEEDS if a.record in (None, engine) for seed in SEEDS[engine]]):
            if a.record:
                answers.setdefault(engine, {})[str(seed)] = answer
                continue
            wanted = answers[engine][str(seed)]
            differs = [key for key in wanted if wanted[key] != answer.get(key)]
            print(f"{engine} {seed}: " + (f"FAIL: differs in {differs}" if differs else f"as recorded ({wanted['status']})"))
            failed = failed or bool(differs)
    if a.record:
        ANSWERS.write_text(json.dumps(answers, indent=1, sort_keys=True) + "\n")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
