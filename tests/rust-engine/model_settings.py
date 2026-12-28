#!/usr/bin/env python3
"""Small models with the settings that once gave other G-code than the C++ programs.

As benchy_settings.py, for differences a random run over models, printers and settings found; the models lie in
data/model_settings.json.gz beside the answers of the C++ programs on one worker thread, which
`scripts/parity/benchy_fuzz.py --export <file> --hand <settings>` writes.

The program needs its `resources` folder beside it.

Usage: python3 tests/rust-engine/model_settings.py <slicer_cli-rust> [--jobs N] [--only TEXT]
"""
import argparse
import base64
import concurrent.futures
import gzip
import json
import os
import sys
import tempfile

from benchy_settings import ROOT, Project, check, of_stl, told


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("rust")
    p.add_argument("--jobs", type=int, default=3)
    p.add_argument("--only", default="", help="only the cases whose model, base or settings hold this text")
    a = p.parse_args()
    with open(os.path.join(ROOT, "tests/rust-engine/data/model_settings.json.gz"), "rb") as f:
        data = json.loads(gzip.decompress(f.read()))
    rust, failed = os.path.abspath(a.rust), 0
    cases = [c for c in data["cases"] if a.only in f"{c['model']} {c['base']} {json.dumps(told(c))}"]
    with tempfile.TemporaryDirectory() as folder, concurrent.futures.ThreadPoolExecutor(a.jobs) as pool:
        bodies, runs = {}, []
        for case in cases:
            model, base = os.path.join(folder, case["model"]), dict(data["bases"][case["base"]])
            if case["model"] not in bodies:
                with open(model, "wb") as f:
                    f.write(gzip.decompress(base64.b64decode(data["models"][case["model"]])))
                bodies[case["model"]] = of_stl(model)
            if "parts" in case:
                base["with_mesh"] = Project.with_mesh(base["project"], bodies[case["model"]])
            runs.append(pool.submit(check, rust, model, base, case))
        for case, run in zip(cases, runs):
            if why := run.result():
                failed += 1
                print(f"FAIL {case['model']} {case['base']} {json.dumps(told(case))}: {why}")
    print(f"{len(cases) - failed} of {len(cases)} cases as the C++ programs")
    return 1 if failed or not cases else 0


if __name__ == "__main__":
    sys.exit(main())
