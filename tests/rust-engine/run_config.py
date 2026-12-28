"""Run files (`--config run.json`) of slicer_cli-rust: the same run as the command line that says the same.

Each run is made twice, from words and from a run file in another folder: the exit status, the G-code, the events, the error
lines and result.json must be the same. Then what the command line changes of a file, and what is refused and how. The values
of every flag and setting are compared by tests/run_config_<engine>.rs.

Usage: python3 run_config.py <slicer_cli-rust>
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, "tests/rust-engine/data")
CUBE = os.path.join(ROOT, "tests/rust-engine/fixtures/Cube_25.6.stl")
BAMBU = os.path.join(ROOT, "crates/libslic3r/tests/data/cube_arachne_settings.json")
PAINTED = os.path.join(ROOT, "crates/libslic3r/tests/data/painted_cube_tagged.3mf")
SCHEMA = "https://github.com/Helio-Additive/slicer-cli/blob/main/schemas/run-config.{}.schema.json"

# name: the engine, the words, and the options and settings of the file that say the same. The inputs are the words without
# dashes in front.
RUNS = {
    "bundle": ("bambu", ["cube.stl", "--config", "settings.json", "-o", "out/a.gcode"], {"config": "settings.json", "output": "out/a.gcode"}, {}),
    "settings": ("bambu", ["cube.stl", "--config", "settings.json", "-o", "out/a.gcode", "--layer-height", "0.24", "--enable-support", "--brim-type=outer_only",
                           "--brim-width=3", "--nozzle-temperature=214", "--sparse-infill-density=22%"],
                 {"config": "settings.json", "output": "out/a.gcode"},
                 {"layer_height": 0.24, "enable_support": True, "brim_type": "outer_only", "brim_width": "3", "nozzle_temperature": [214],
                  "sparse_infill_density": "22%"}),
    "short-flags": ("bambu", ["cube.stl", "--config", "settings.json", "-o", "out/a.gcode", "--infill=30", "--perimeters=3", "--temp=215", "--bed-temp=57"],
                    {"config": "settings.json", "output": "out/a.gcode", "infill": 30, "perimeters": 3, "temp": 215, "bed_temp": 57}, {}),
    "slice": ("bambu", ["cube.stl", "--config", "settings.json", "--slice", "1", "--outputdir", "out"],
              {"config": "settings.json", "slice": 1, "outputdir": "out"}, {}),
    "two-files": ("bambu", ["cube.stl", "other.stl", "--config", "settings.json", "--slice=0", "--outputdir=out", "--allow-rotations", "--no-check"],
                  {"config": "settings.json", "slice": 0, "outputdir": "out", "allow_rotations": True, "no_check": True}, {}),
    "project": ("bambu", ["project.3mf", "-o", "out/a.gcode", "--wall-loops=3"], {"output": "out/a.gcode"}, {"wall_loops": 3}),
    "project-slice": ("bambu", ["project.3mf", "--slice=1", "--outputdir=out", "--project-settings-as-saved"],
                      {"slice": 1, "outputdir": "out", "project_settings_as_saved": True}, {}),
    "progress": ("bambu", ["cube.stl", "--config", "settings.json", "-o", "out/a.gcode", "--progress"],
                 {"config": "settings.json", "output": "out/a.gcode", "progress": True}, {}),
    "too-many-triangles": ("bambu", ["cube.stl", "--config", "settings.json", "--slice", "1", "--outputdir", "out", "--mtcpp", "5"],
                           {"config": "settings.json", "slice": 1, "outputdir": "out", "mtcpp": 5}, {}),
    "vase-refused": ("bambu", ["cube.stl", "--config", "settings.json", "--slice", "1", "--outputdir", "out", "--spiral-mode"],
                     {"config": "settings.json", "slice": 1, "outputdir": "out"}, {"spiral_mode": True}),
    "no-such-file": ("bambu", ["none.stl", "--config", "settings.json", "--slice", "1", "--outputdir", "out"],
                     {"config": "settings.json", "slice": 1, "outputdir": "out"}, {}),
    "orca": ("orca", ["cube.stl", "--config", "orca.json", "--slice", "1", "--outputdir", "out", "--layer-height=0.6"],
             {"config": "orca.json", "slice": 1, "outputdir": "out"}, {"layer_height": 0.6}),
    "snapmaker": ("snapmaker", ["cube.stl", "--config", "snapmaker.json", "--slice", "1", "--outputdir", "out", "--wall-loops=3"],
                  {"config": "snapmaker.json", "slice": 1, "outputdir": "out"}, {"wall_loops": 3}),
}

# What is refused: the file without its $schema, and the sentence with the place in the file.
REFUSED = {
    "misspelt-option": ({"options": {"outputdirr": "x"}}, "'outputdirr' is not an option of a run file; the nearest is 'outputdir' (run.json: /options/outputdirr)"),
    "misspelt-setting": ({"settings": {"layer_hight": 0.2}},
                         "'layer_hight' is not a print setting of the BambuStudio engine; the nearest is 'layer_height' (run.json: /settings/layer_hight)"),
    "setting-as-option": ({"options": {"layer_height": 0.2}}, "'layer_height' is a print setting, not an option: it goes into /settings (run.json: /options/layer_height)"),
    "option-as-setting": ({"settings": {"slice": 1}}, "'slice' is an option, not a print setting: it goes into /options (run.json: /settings/slice)"),
    "unknown-part": ({"setings": {}}, "'setings' is not a part of a run file; the nearest is 'settings' (run.json: /setings)"),
    "option-at-the-top": ({"slice": 1}, "'slice' is not a part of a run file; it is an option and goes into /options (run.json: /slice)"),
    "value-of-the-words": ({"settings": {"brim_width": "wide"}},
                           "--brim-width: 'wide' is not a value BambuStudio takes for this flag; it takes a number (run.json: /settings/brim_width)"),
    "wrong-type": ({"options": {"simplify": 3}}, "--simplify expects one of extra-high, high, medium, low, extra-low, got '3' (run.json: /options/simplify)"),
    "switch-as-text": ({"options": {"verbose": "yes"}}, "--verbose: \"yes\" is not a value for this flag; it takes true or false (run.json: /options/verbose)"),
    "below-the-range": ({"settings": {"sparse_infill_density": 130}},
                        "--sparse-infill-density: 130 is not in the range of this setting; it takes a number from 0.0 to 100.0 (run.json: /settings/sparse_infill_density)"),
    "negative-plate": ({"options": {"slice": -1}}, "--slice expects 0 (every plate) or a plate number (run.json: /options/slice)"),
    "rule-between-values": ({"settings": {"spiral_mode": True, "wall_loops": 2, "top_shell_layers": 0, "sparse_infill_density": 0}},
                            "Params in command line error: wall_loops: Invalid value when spiral vase mode is enabled: 2 (run.json: /settings/wall_loops)"),
    "scripts": ({"settings": {"post_process": ["touch.sh"]}},
                "--post-process: slicer-cli does not run post-processing scripts, as the official command lines do not; run the script on the G-code yourself. "
                "(run.json: /settings/post_process)"),
    "other-engine": ({"engine": "orca"}, "engine: 'orca' is not the engine of the file's $schema, which is bambu; make them the same (run.json: /engine)"),
    "flag-of-another-engine": ({"options": {"strict": True}},
                               "--strict works only in slicer_cli-orcaslicer (the OrcaSlicer engine); slicer_cli runs the Bambu Studio engine, which has no such flag. "
                               "(run.json: /options/strict)"),
    "inputs-as-text": ({"inputs": "cube.stl"}, "inputs: \"cube.stl\" is no list of model files (run.json: /inputs)"),
    "run-file-in-a-run-file": ({"options": {"config": "run.json"}}, "config: \"run.json\" is a run file too; name a settings bundle here (run.json: /options/config)"),
}


def run(program, folder, words, out="out"):
    done = subprocess.run([program] + words, cwd=folder, capture_output=True, env=dict(os.environ, UNFINISHED_ENGINE="1"))
    text = lambda data: data.decode(errors="replace")
    files = {}
    for base, _, names in os.walk(os.path.join(folder, out)):
        for name in names:
            content = open(os.path.join(base, name), encoding="utf-8", errors="replace").read()
            if name == "result.json":
                document = json.loads(content)
                times = lambda node: {k: times(v) for k, v in node.items() if not k.endswith("_time") and k != "sliced_time"} if isinstance(node, dict) else \
                    [times(v) for v in node] if isinstance(node, list) else node
                content = json.dumps(times(document))
            else:
                content = "\n".join(line for line in content.splitlines() if not line.startswith("; generated by"))
            files[name] = content
    events = [line for line in text(done.stdout).splitlines() if line and '"event":"engine_log"' not in line]
    return {"exit": done.returncode, "out": events, "err": [line for line in text(done.stderr).splitlines() if line], "files": files}


def write(folder, document, engine="bambu"):
    with open(os.path.join(folder, "run.json"), "w") as out:
        json.dump(dict({"$schema": SCHEMA.format(engine)}, **document), out)


def main():
    program = os.path.abspath(sys.argv[1])
    problems = []
    with tempfile.TemporaryDirectory() as tmp:
        def folder_of(name):
            folder = os.path.join(tmp, name)
            os.makedirs(os.path.join(folder, "job"))
            for source, target in [(CUBE, "cube.stl"), (CUBE, "other.stl"), (PAINTED, "project.3mf"), (BAMBU, "settings.json"),
                                   (os.path.join(DATA, "ginger_g1_two_filaments.json"), "orca.json"),
                                   (os.path.join(DATA, "snapmaker_u1_two_filaments.json"), "snapmaker.json")]:
                shutil.copyfile(source, os.path.join(folder, "job", target))
            return folder

        for name, (engine, words, options, settings) in RUNS.items():
            said = run(program, os.path.join(folder_of(name + "-words"), "job"), ["--engine", engine] + words)
            folder = folder_of(name + "-file")
            inputs = [word for word in words[:2] if word.endswith((".stl", ".3mf"))]
            write(os.path.join(folder, "job"), {"inputs": inputs, "options": options, "settings": settings}, engine)
            # From another folder: the paths of the file start at the file's.
            wrote = run(program, folder, ["--config", "job/run.json"], out="job/out")
            same = lambda text: re.sub(r" \(job/run\.json: [^)]*\)", "", json.dumps(text).replace("job/", ""))
            for key in said:
                if json.dumps(said[key]) != same(wrote[key]):
                    problems.append(f"{name} {key}: words {json.dumps(said[key])[:300]}, file {same(wrote[key])[:300]}")
            if name in ("bundle", "slice", "project", "orca", "snapmaker") and (said["exit"] or not any("G1 " in text for text in said["files"].values())):
                problems.append(f"{name}: no G-code, exit {said['exit']}: {said['err'][-2:]}")

        # The command line wins over the file: a setting, a flag and the model files. A list replaces the file's.
        folder = os.path.join(folder_of("wins"), "job")
        write(folder, {"inputs": ["none.stl"], "options": {"config": "settings.json", "output": "out/file.gcode"}, "settings": {"layer_height": 0.12, "wall_loops": 3}})
        won = run(program, folder, ["--config", "run.json", "cube.stl", "--layer-height=0.28", "-o", "out/words.gcode"])
        text = won["files"].get("words.gcode", "")
        if won["exit"] or list(won["files"]) != ["words.gcode"] or "; layer_height = 0.28\n" not in text or "; wall_loops = 3\n" not in text:
            problems.append(f"wins: exit {won['exit']}, {list(won['files'])}, {won['err'][-2:]}")

        folder = os.path.join(folder_of("refused"), "job")
        for name, (document, sentence) in REFUSED.items():
            write(folder, document)
            got = run(program, folder, ["--config", "run.json"])
            if got["exit"] != (254 if name == "negative-plate" else 1) or f"Error: {sentence}" not in got["err"]:
                problems.append(f"{name}: exit {got['exit']}, {got['err'][-1:]}")
        # A refused file with --slice leaves result.json where the file says.
        write(folder, {"options": {"slice": 1, "outputdir": "out", "arange": 1}})
        got = run(program, folder, ["--config", "run.json"])
        if got["exit"] != 254 or json.loads(got["files"].get("result.json", "{}")).get("return_code") != -2:
            problems.append(f"refused-slice: exit {got['exit']}, {list(got['files'])}")
        for name, content, words, sentence in [
            ("two-configs", None, ["--config", "run.json", "--config", "settings.json"],
             "Error: --config names the run file run.json and another file; a run file is the only --config of a run. Name a settings bundle in its /options/config"),
            ("broken", '{"$schema": "' + SCHEMA.format("bambu") + '", "options": {"slice": 1,}}', ["--config", "run.json"],
             "Error: run.json is a run file and cannot be read as JSON: trailing comma at line 1 column "),
            ("twice", '{"$schema": "' + SCHEMA.format("bambu") + '", "options": {"slice": 1, "slice": 2}}', ["--config", "run.json"],
             "Error: run.json is a run file and cannot be read as JSON: the key \"slice\" is given twice"),
        ]:
            if content:
                with open(os.path.join(folder, "run.json"), "w") as out:
                    out.write(content)
            got = run(program, folder, words)
            if got["exit"] != 1 or not got["err"][-1].startswith(sentence):
                problems.append(f"{name}: exit {got['exit']}, {got['err'][-1:]}")
    print("run-config: " + ("equal" if not problems else "DIFFERS\n" + "\n".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
