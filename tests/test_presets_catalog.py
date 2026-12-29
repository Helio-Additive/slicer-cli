"""test_presets_catalog.py: --presets-catalog against --list-presets, per engine.

Usage: test_presets_catalog.py [--all | --sample N] PROGRAM...

For each program (any of slicer_cli, slicer_cli-orcaslicer,
slicer_cli-snapmaker, from a build tree or a package):

  - the catalog matches schemas/presets-catalog.schema.json, and two runs
    print the same bytes;
  - its printers are the ones --list-presets lists, in its order, with the
    same printer_model;
  - for each printer checked, its defaults, plate type and compatible
    processes and filaments are the ones a separate
    --list-presets --printer NAME run reports. The catalog lists every
    printer from one loaded bundle, so a difference here is state one
    printer left for the next;
  - every process and filament index is in range and ascending, and every
    preset names its file;
  - --presets-catalog is refused with --slice, --printer, --list-presets and
    --user-presets.

Printers checked: every one with --all; else --sample N spread evenly over
the list, the first and last included (default 60). Standard library only.
"""
import atexit, json, os, shutil, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(HERE, "tools"))
import check_json_schema  # noqa: E402

SCHEMA = os.path.join(HERE, "..", "schemas", "presets-catalog.schema.json")
FAILS = []


def fail(message):
    FAILS.append(message)
    print("FAIL: " + message)


WORKDIR = tempfile.mkdtemp(prefix="presets-catalog-test-")
atexit.register(shutil.rmtree, WORKDIR, True)


def run(program, *args):
    # In a folder of its own: a refused --slice run writes result.json there.
    p = subprocess.run([os.path.abspath(program), *args], stdout=subprocess.PIPE, stderr=subprocess.PIPE, cwd=WORKDIR)
    return p.returncode, p.stdout, p.stderr


def schema_errors(doc):
    schema = json.load(open(SCHEMA, encoding="utf-8"))
    check_json_schema.walk(schema, "#")
    return check_json_schema.errors(doc, schema, schema, "$")


def sample(names, count):
    if count <= 0 or count >= len(names):
        return list(names)
    step = (len(names) - 1) / (count - 1)
    picked = sorted({round(i * step) for i in range(count)})
    return [names[i] for i in picked]


def check_program(program, count):
    rc, first, err = run(program, "--presets-catalog")
    if rc != 0:
        fail(f"{program} --presets-catalog: exit {rc}: {first[:300]!r} {err[-300:]!r}")
        return
    catalog = json.loads(first)
    engine = catalog["engine"]
    tag = f"{os.path.basename(program)} [{engine}]"
    for e in schema_errors(catalog):
        fail(f"{tag}: schema: {e}")
    rc, second, _ = run(program, "--presets-catalog")
    if rc != 0 or second != first:
        fail(f"{tag}: a second --presets-catalog run printed other bytes (exit {rc})")

    rc, out, _ = run(program, "--list-presets")
    listing = json.loads(out)
    if rc != 0:
        fail(f"{tag}: --list-presets exit {rc}")
        return
    want = [(p["name"], p["printer_model"]) for p in listing["printers"]]
    have = [(p["name"], p["printer_model"]) for p in catalog["printers"]]
    if want != have:
        fail(f"{tag}: printers differ from --list-presets ({len(have)} against {len(want)})")

    processes, filaments = catalog["processes"], catalog["filaments"]
    for kind, presets in (("process", processes), ("filament", filaments), ("printer", catalog["printers"])):
        names = [p["name"] for p in presets]
        if len(set(names)) != len(names):
            fail(f"{tag}: a {kind} name is listed twice")
        missing = [p["name"] for p in presets if not p["file"]]
        if missing:
            fail(f"{tag}: {len(missing)} {kind} presets name no file, first {missing[0]!r}")
    for printer in catalog["printers"]:
        for key, presets in (("processes", processes), ("filaments", filaments)):
            places = printer[key]
            if places != sorted(set(places)) or (places and not 0 <= places[0] <= places[-1] < len(presets)):
                fail(f"{tag}: {printer['name']}: {key} indices are not ascending places in the catalog")

    by_name = {p["name"]: p for p in catalog["printers"]}
    checked = sample([p["name"] for p in catalog["printers"]], count)
    differ = 0
    for name in checked:
        rc, out, _ = run(program, "--list-presets", "--printer", name)
        one = json.loads(out)
        if rc != 0:
            fail(f"{tag}: --list-presets --printer {name!r}: exit {rc}: {one.get('error')}")
            continue
        p = by_name[name]
        got = {
            "default_process": p["default_process"],
            "default_filaments": p["default_filaments"],
            "defaults_replaced": p["defaults_replaced"],
            "default_bed_type": p["default_bed_type"],
            "processes": [processes[i]["name"] for i in p["processes"]],
            "filaments": [filaments[i]["name"] for i in p["filaments"]],
        }
        for key, value in got.items():
            if one[key] != value:
                differ += 1
                fail(f"{tag}: {name!r}: {key} differs from --list-presets --printer: "
                     f"{json.dumps(value)[:200]} against {json.dumps(one[key])[:200]}")

    for args, words in ((["--slice", "1"], "slices nothing"), (["--printer", checked[0]], "--list-presets for one printer"),
                        (["--list-presets"], "not both"), (["--user-presets", SCHEMA], "system presets only")):
        rc, out, err = run(program, "--presets-catalog", *args)
        text = (out + err).decode("utf-8", "replace")
        if rc == 0 or words not in text:
            fail(f"{tag}: --presets-catalog {' '.join(args)} not refused (exit {rc}): {text[-300:]!r}")

    if not differ:
        print(f"PASS: {tag}: {len(catalog['printers'])} printers, {len(processes)} processes, "
              f"{len(filaments)} filaments; {len(checked)} printers match --list-presets --printer; "
              f"{len(first)} bytes, the same on a second run")


def main():
    args = sys.argv[1:]
    count = 60
    if args and args[0] == "--all":
        count, args = 0, args[1:]
    elif args and args[0] == "--sample":
        count, args = int(args[1]), args[2:]
    if not args:
        raise SystemExit(__doc__)
    for program in args:
        check_program(program, count)
    if FAILS:
        print(f"{len(FAILS)} check(s) failed")
        sys.exit(1)


if __name__ == "__main__":
    main()
