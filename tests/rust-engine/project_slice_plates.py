"""Check `--slice N --outputdir DIR` on a Bambu Studio project of two plates against slicer_cli.

slicer_cli slices the plates of a project one by one (cli_slice_run.cpp 388-470 `run_slice_mode`): `--slice N` loads
plate N alone, `--slice 0` loads the file once and slices every plate by its membership (170-172,
cli_load_project_archive.cpp 782-912), and a plate beyond the count is refused with `PlateOutOfRange` and the exit
status 254. An object printed without supports that needs them gets the engine's warning (PrintObject.cpp 1335-1356,
6524-6538 `is_support_necessary`) with the layers the front end adds (cli_plate_report.cpp 215-255).

The project is made here from tests/fixtures/calib_base.3mf: its cube on plate 1 and, on a second plate, a pillar of
10 x 10 x 20 mm with an arm of 30 mm at its top. Each of `--slice 1`, `2`, `0` and `3`, with the settings as saved
(`--project-settings-as-saved`) and with today's presets, must give what a slicer_cli build limited to one worker gave
(data/project_slice_plates.json): the exit status, every plate's G-code (SHA-256 and line count), result.json's
outcome, objects with their ids, warnings and settings lists, the `Error:` lines and the events of the refusal and of
the warning.

Without the work it checks the test fails: `CLI_PROJECT_PLATES=0` refuses `--slice` on a project,
`CLI_PROJECT_PLATES_ONE_LOAD=0` numbers the objects of `--slice 0` per load, `SUPPORT_NEED_CHECK=0` leaves the
warning out.

Usage: python3 project_slice_plates.py <slicer_cli-rust>
       python3 project_slice_plates.py <slicer_cli> --record
"""
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import zipfile

from pin_vectors import pin_vectors

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
# One file for each pin (pin_vectors.py): this one from slicer_cli of 7aff212, project_slice_plates_pin_56a57d0.json from 56a57d0.
DATA = str(pin_vectors(os.path.join(ROOT, "tests/rust-engine/data/project_slice_plates.json")))
EVENT_TAGS = ("PlateOutOfRange", "SlicingNeedSupportOn", "UnsupportedRegions")


def arm_mesh():
    """A pillar with an arm at its top as one closed solid: the outline in XZ, extruded along Y, centred."""
    outline = [(0, 0), (10, 0), (10, 16), (40, 16), (40, 20), (0, 20)]
    vertices = [(x - 20, y - 5, z - 10) for y in (0, 10) for (x, z) in outline]
    n = len(outline)
    caps = [(0, 1, 5), (1, 2, 5), (2, 4, 5), (2, 3, 4)]
    triangles = list(caps) + [(n + a, n + c, n + b) for a, b, c in caps]
    for i in range(n):
        j = (i + 1) % n
        triangles += [(i, n + i, n + j), (i, n + j, j)]
    return vertices, triangles


def write_project(path):
    vertices, triangles = arm_mesh()
    objects = (
        '  <object id="3" type="model">\n   <mesh>\n    <vertices>\n'
        + "".join(f'     <vertex x="{x}" y="{y}" z="{z}"/>\n' for x, y, z in vertices)
        + "    </vertices>\n    <triangles>\n"
        + "".join(f'     <triangle v1="{a}" v2="{b}" v3="{c}"/>\n' for a, b, c in triangles)
        + "    </triangles>\n   </mesh>\n  </object>\n"
        '  <object id="4" type="model">\n   <components>\n'
        '    <component objectid="3" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n   </components>\n  </object>\n'
    )
    # The second of two plates stands one bed and a fifth of it to the right of the first (the plates' grid).
    item = '  <item objectid="4" transform="1 0 0 0 1 0 0 0 1 435.2 128 10" printable="1"/>\n'
    settings = (
        '  <object id="4">\n    <metadata key="name" value="Arm"/>\n    <metadata key="extruder" value="1"/>\n'
        f'    <metadata face_count="{len(triangles)}"/>\n    <part id="3" subtype="normal_part">\n'
        '      <metadata key="name" value="Arm"/>\n'
        '      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
        f'      <mesh_stat face_count="{len(triangles)}" edges_fixed="0" degenerate_facets="0" facets_removed="0"'
        ' facets_reversed="0" backwards_edges="0"/>\n    </part>\n  </object>\n'
    )
    plate = (
        '  <plate>\n    <metadata key="plater_id" value="2"/>\n    <metadata key="plater_name" value=""/>\n'
        '    <metadata key="locked" value="false"/>\n    <metadata key="filament_map_mode" value="Auto For Flush"/>\n'
        '    <metadata key="filament_maps" value="1"/>\n    <metadata key="filament_volume_maps" value="0"/>\n'
        '    <model_instance>\n      <metadata key="object_id" value="4"/>\n'
        '      <metadata key="instance_id" value="0"/>\n      <metadata key="identify_id" value="3522"/>\n'
        "    </model_instance>\n  </plate>\n"
    )
    assemble = '   <assemble_item object_id="4" instance_id="0" transform="1 0 0 0 1 0 0 0 1 70 0 10" offset="0 0 0" />\n'
    with zipfile.ZipFile(os.path.join(ROOT, "tests/fixtures/calib_base.3mf")) as src, \
            zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as dst:
        for entry in src.infolist():
            data = src.read(entry)
            if entry.filename == "3D/3dmodel.model":
                text = data.decode()
                assert " </resources>" in text and " </build>" in text
                data = text.replace(" </resources>", objects + " </resources>").replace(" </build>", item + " </build>").encode()
            elif entry.filename == "Metadata/model_settings.config":
                text = data.decode()
                assert "  <plate>" in text and "  <assemble>" in text and "  </assemble>" in text
                text = text.replace("  <plate>", settings + "  <plate>", 1).replace("  <assemble>", plate + "  <assemble>")
                data = text.replace("  </assemble>", assemble + "  </assemble>").encode()
            dst.writestr(entry, data)


def observe(binary, tmp, saved, plate):
    """One call and what it left: only what does not depend on the machine or the time."""
    out = os.path.join(tmp, f"out-{'saved' if saved else 'presets'}-{plate}")
    flags = ["--project-settings-as-saved"] if saved else []
    env = dict(os.environ, TMPDIR=tmp)
    run = subprocess.run([binary] + flags + ["--slice", str(plate), "--outputdir", out, "two_plates.3mf"], cwd=tmp,
                         capture_output=True, text=True, env=env)
    seen = {"exit": run.returncode, "plates": {}, "errors": [l for l in run.stderr.splitlines() if l.startswith("Error:")]}
    for name in sorted(os.listdir(out)) if os.path.isdir(out) else []:
        if name.endswith(".gcode"):
            data = open(os.path.join(out, name), "rb").read()
            seen["plates"][name] = [hashlib.sha256(data).hexdigest(), data.count(b"\n")]
    events = [json.loads(l.split("[[SLICER_EVENT]] ", 1)[1]) for l in run.stdout.splitlines() if "[[SLICER_EVENT]] " in l]
    seen["events"] = [e for e in events if e.get("tag") in EVENT_TAGS]
    result = os.path.join(out, "result.json")
    if os.path.exists(result):
        r = json.load(open(result))
        seen["result"] = {key: r.get(key) for key in ("return_code", "error_string", "plate_index", "unknown_settings",
                                                       "settings_replaced_by_presets")}
        seen["result"]["sliced_plates"] = [
            {"id": p.get("id"), "objects": [[o.get("id"), o.get("name")] for o in p.get("objects", [])],
             "triangle_count": p.get("triangle_count"), "warnings": p.get("warnings"),
             "warning_message": p.get("warning_message"), "unknown_settings": p.get("unknown_settings"),
             "settings_replaced_by_presets": p.get("settings_replaced_by_presets")}
            for p in r.get("sliced_plates", [])]
    return seen


def main():
    binary = os.path.abspath(sys.argv[1])
    record = "--record" in sys.argv[2:]
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        write_project(os.path.join(tmp, "two_plates.3mf"))
        for saved in (True, False):
            for plate in (1, 2, 0, 3):
                seen[f"{'saved' if saved else 'presets'}/{plate}"] = observe(binary, tmp, saved, plate)
    if record:
        with open(DATA, "w") as out:
            out.write("{\n" + ",\n".join("  " + json.dumps(k) + ": " + json.dumps(v) for k, v in seen.items()) + "\n}\n")
        print("project-slice-plates: recorded")
        return 0
    want = json.load(open(DATA))
    problems = []
    for call, expected in want.items():
        got = seen.get(call, {})
        for key in expected:
            if got.get(key) != expected[key]:
                problems.append(f"{call} {key}: {json.dumps(got.get(key))[:400]}")
    print("project-slice-plates: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
