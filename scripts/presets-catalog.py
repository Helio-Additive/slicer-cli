"""presets-catalog.py: the release's preset catalog, from a package.

Usage: presets-catalog.py PACKAGE_ROOT VERSION OUTPUT

Runs --presets-catalog with each of the package's three programs (in bin/ on
Linux, at the root on macOS and Windows) and writes one JSON document,
schemas/presets-catalog.schema.json "release": the three catalogs, each with
the folder of the package its preset files are in. Checks the document
against the schema and that every preset's file is in the package. The
output is compact UTF-8 JSON with sorted keys, so the same package gives the
same bytes. Standard library only.
"""
import json, os, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(HERE, "..", "tests", "tools"))
import check_json_schema  # noqa: E402

SCHEMA = os.path.join(HERE, "..", "schemas", "presets-catalog.schema.json")
# Where each program's profiles tree is in the package (the package steps of
# .github/workflows/slicer-cli-ci.yml), relative to the package root.
PROGRAMS = [
    ("slicer_cli", "bambustudio", "resources/profiles"),
    ("slicer_cli-orcaslicer", "orcaslicer", "resources/profiles-orca"),
    ("slicer_cli-snapmaker", "snapmaker", "resources/snapmaker/profiles"),
]


def program_path(root, name):
    for path in (os.path.join(root, "bin", name), os.path.join(root, name), os.path.join(root, name + ".exe")):
        if os.path.isfile(path):
            return path
    raise SystemExit(f"presets-catalog.py: {name} is not in {root}")


def main():
    if len(sys.argv) != 4:
        raise SystemExit(__doc__)
    root, version, output = sys.argv[1:]
    engines = []
    for name, engine, profiles_dir in PROGRAMS:
        program = program_path(root, name)
        p = subprocess.run([program, "--presets-catalog"], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        if p.returncode != 0:
            raise SystemExit(f"presets-catalog.py: {name} --presets-catalog exited {p.returncode}: "
                             f"{p.stdout[:500]!r} {p.stderr[-500:]!r}")
        catalog = json.loads(p.stdout)
        if catalog.get("engine") != engine:
            raise SystemExit(f"presets-catalog.py: {name} reports engine {catalog.get('engine')!r}, not {engine!r}")
        missing = [preset["file"] for kind in ("printers", "processes", "filaments") for preset in catalog[kind]
                   if not os.path.isfile(os.path.join(root, profiles_dir, preset["file"]))]
        if missing:
            raise SystemExit(f"presets-catalog.py: {name}: {len(missing)} preset files are not in "
                             f"{profiles_dir}, first {missing[0]!r}")
        engines.append({"program": name, "profiles_dir": profiles_dir, "catalog": catalog})
    doc = {"catalog_version": engines[0]["catalog"]["catalog_version"], "slicer_cli_version": version,
           "engines": engines}
    schema = json.load(open(SCHEMA, encoding="utf-8"))
    check_json_schema.walk(schema, "#")
    problems = check_json_schema.errors(doc, schema, schema, "$")
    if problems:
        raise SystemExit("presets-catalog.py: the catalog does not match the schema:\n" + "\n".join(problems[:20]))
    with open(output, "w", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(doc, sort_keys=True, separators=(",", ":"), ensure_ascii=False))
        f.write("\n")
    for e in engines:
        c = e["catalog"]
        print(f"{e['program']}: {len(c['printers'])} printers, {len(c['processes'])} processes, "
              f"{len(c['filaments'])} filaments")


if __name__ == "__main__":
    main()
