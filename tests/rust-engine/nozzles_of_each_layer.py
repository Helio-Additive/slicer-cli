"""Check OrcaSlicer's nozzle choice per layer against slicer_cli-orcaslicer.

--enable-filament-dynamic-map=1 (OrcaSlicer.cpp 5785-5800) lets a printer with several nozzles change the nozzle of a
filament from layer to layer: the choice is made layer by layer with the nozzles' contents of the layers before
(ToolOrdering.cpp, MultiNozzleUtils.cpp), and the prime tower, the flushed volumes and the G-code follow it. The settings
are those slicer_cli-orcaslicer 2.5.4 exports for a Bambu Lab H2C with four filaments of two materials and a short start
G-code (data/h2c_four_filaments.json). Every case is a tower of floors, each floor with a set of filaments of its own:

tower         one object with the prime tower.
no-tower      without the prime tower.
unset         the same as the first without the flag: one nozzle for each filament of the print.
by-object     two objects one after another.
supported     a wider floor on top, its supports with a filament of their own.
order         an order of the filaments the maker set, for the first layer and the others.
manual        nozzles the maker chose: the flag changes nothing of them.
racks         the number of nozzles of the right extruder stated by the project.

Each call must give what slicer_cli-orcaslicer gave (data/nozzles_of_each_layer.json): the exit status, the G-code
(SHA-256 and line count, without the line that states the time), the error lines and the tags of the events.

--engine orca is not switched on yet, so the calls state UNFINISHED_ENGINE=1. Without the work it checks the test fails:
CLI_SETTING_FLAGS=0 refuses the flag.

Usage: python3 nozzles_of_each_layer.py <slicer_cli-rust>
       python3 nozzles_of_each_layer.py <slicer_cli-orcaslicer> --record
"""
import json
import os
import sys
import tempfile

from snapmaker_projects import AS_SAVED, box, observe, write_project

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
EXPECTED = os.path.join(DATA, "nozzles_of_each_layer.json")
FLAG = "--enable-filament-dynamic-map=1"
FLOORS = [(1, 2), (3, 4), (1, 3), (2, 4), (1, 2, 3, 4), (4,)]


def tower(floors, at, height=1.6, last_width=24):
    """Floor i has one block for each filament of floors[i], side by side."""
    parts = []
    for i, filaments in enumerate(floors):
        width = (last_width if i == len(floors) - 1 else 24) / len(filaments)
        parts += [(box(width, 20, height * i, height * (i + 1), width * (j - (len(filaments) - 1) / 2)), "normal_part", {"extruder": f})
                  for j, f in enumerate(filaments)]
    return {"parts": parts, "at": [(*at, 0.0)]}


def cases():
    one = [tower(FLOORS, (110, 110))]
    two = [tower(FLOORS, (60, 60)), tower(FLOORS[::-1], (190, 100))]
    order = {"first_layer_sequence_choice": "Customize", "first_layer_print_sequence": ["2", "1", "3", "4"],
             "other_layers_sequence_choice": "Customize", "other_layers_print_sequence_nums": "1",
             "other_layers_print_sequence": ["2", "100", "4", "3", "2", "1"]}
    supports = {"enable_support": "1", "support_type": "normal(auto)", "support_interface_filament": "3"}
    return {
        "tower": (one, {}, [FLAG]),
        "no-tower": (one, {"enable_prime_tower": "0"}, [FLAG]),
        "unset": (one, {}, []),
        "by-object": (two, {"print_sequence": "by object"}, [FLAG]),
        "supported": ([tower(FLOORS, (110, 110), last_width=44)], supports, [FLAG]),
        "order": (one, order, [FLAG]),
        "manual": (one, {"filament_map_mode": "Manual", "filament_map": ["1", "2", "2", "1"]}, [FLAG]),
        "racks": (one, {"extruder_nozzle_stats": ["Standard#1", "Standard#3"], "nozzle_volume_type": ["Standard", "Standard"]}, [FLAG]),
    }


def main():
    record = "--record" in sys.argv[2:]
    program = os.path.abspath(sys.argv[1])
    settings = json.load(open(os.path.join(DATA, "h2c_four_filaments.json")))
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name, (objects, own, flags) in cases().items():
            folder = os.path.join(tmp, name)
            os.makedirs(folder)
            write_project(os.path.join(folder, "model.3mf"), objects, stale=own, app="OrcaSlicer-2.5.2", settings=settings)
            seen[name] = observe([program] + ([] if record else ["--engine", "orca"]), folder, [AS_SAVED] + flags)
    if record:
        with open(EXPECTED, "w") as out:
            out.write("{\n" + ",\n".join("  " + json.dumps(k) + ": " + json.dumps(v) for k, v in seen.items()) + "\n}\n")
        print("nozzles-of-each-layer: recorded")
        return 0
    expected = json.load(open(EXPECTED))
    problems = [f"{name} {key}: {json.dumps(seen[name][key])[:400]}"
                for name in expected for key in expected[name] if seen[name][key] != expected[name][key]]
    print("nozzles-of-each-layer: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
