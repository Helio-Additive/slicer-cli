"""Check pellet printers of OrcaSlicer against slicer_cli-orcaslicer.

The C++ program is built with the changes of libslic3r/orcaslicer-pellet, which act on a printer with
pellet_modded_printer only. The settings are those slicer_cli-orcaslicer 2.5.2 exports for a Ginger G1 with a 3 mm
nozzle, layers of 1.5 mm and two filaments (data/ginger_g1_two_filaments.json), and on top of them what each case is
about (tests/test_pellet_printer.sh has the same ones for the C++ program):

plain      nothing of it.
ramps...   the flow ramps at the places where the nozzle stops and starts (GCode/PelletPressureEqualizer.cpp): each
           profile, and the correction of the flow with a slope of its own on the way down.
cooling    the time of a layer from the cross-section of its beads, for the second filament only (GCode/CoolingBuffer.cpp).
zones...   the temperatures of the heating zones and the volume of the screw and the feeder, at the start and at each
           change of filament (GCode/PelletGCode.hpp): on Klipper, and on Marlin with a prime tower.
adaptive   layer heights from the overhang (PelletAdaptiveLayers.cpp), which keep the height two ranges state.
spiral     a vase, which the ramps and the zones leave as it is.
single...  the infill of a layer in one path (Fill/PelletSinglePath.inc) and the islands in the order with the least travel
           (GCode/PelletRouting.inc): a part of each filament side by side, and a plate with a hole on every pattern that
           can be joined; -ribs with the walls joined by ribs too (WallRibs.cpp, PelletWallRibs.cpp).
parts      nine separate parts in one object on a printer that is no pellet printer: they keep their order, for they cannot
           overlap (trafo_for_bbox(), PrintApply.cpp 629-637), and the tour of the islands starts from it.
spiral-lift  the lift on a spiral as short straight moves (GCodeWriter.cpp 1259-1267), printer as in parts.
too-narrow a support line that is narrower than its layer is high: the exception of Flow.cpp 211 ends the slicing.
other      all of it on a printer that is no pellet printer: nothing changes.

Each call must give what slicer_cli-orcaslicer gave (data/pellet_printers.json): the exit status, the G-code (SHA-256 and
line count, without the line that states the time), the error lines and the tags of the events.

--engine orca is not switched on yet, so the calls state UNFINISHED_ENGINE=1. Without the work it checks the test fails:
PELLET_PRINTERS=0 slices for any other printer, SINGLE_PATH_MODE=0 without the joined paths, PART_BOXES_IN_PLACE=0 as if the
nine parts overlapped.

Usage: python3 pellet_printers.py <slicer_cli-rust>
       python3 pellet_printers.py <slicer_cli-orcaslicer> --record
"""
import json
import os
import sys
import tempfile

from snapmaker_projects import AS_SAVED, box, observe, prism, write_project

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
EXPECTED = os.path.join(DATA, "pellet_printers.json")
RAMPS = {"max_volumetric_extrusion_rate_slope": "5", "pellet_ers_mode": "1", "pellet_ers_min_rate": "0.5"}
FLOW = {"pellet_ers_pressure_tau": "0.4", "pellet_ers_deceleration_slope": "20", "pellet_ers_rampup_flow": "120%",
        "pellet_ers_rampdown_flow": "80%"}
COOLING = {"slow_down_for_layer_cooling": ["1", "1"], "slow_down_min_speed": ["1", "1"], "slow_down_layer_time": ["1", "1"],
           "dont_slow_down_outer_wall": ["0", "0"], "volume_based_cooling": ["0", "1"], "cooling_time_per_cross_section": ["100", "100"]}
ZONES = {"multi_zone": "1", "multi_zone_number": "2", "multi_zone_1_initial_layer": ["170", "180"], "multi_zone_1_temperature": ["170", "180"],
         "multi_zone_2_initial_layer": ["200", "205"], "multi_zone_2_temperature": ["190", "199"]}
SCREW = {"use_extruder_rotation_volume": "1", "extruder_rotation_volume": ["456", "789"], "use_active_pellet_feeding": "1",
         "active_feeder_motor_name": ["feeder"], "mixing_stepper_rotation_volume": ["6000", "7000"]}
ADAPTIVE = {"pellet_adaptive_layer_height": "1", "adaptive_layer_surface_step": "1", "adaptive_layer_min_height": "0.4"}
VASE = {"spiral_mode": "1", "wall_loops": "1", "top_shell_layers": "0", "sparse_infill_density": "0%"}


def cone(radius, top, height, sides=48):
    vertices, faces = prism(sides, radius, 0, height)
    return vertices[:sides] + [(x * top / radius, y * top / radius, z) for x, y, z in vertices[sides:]], faces


def plate_with_hole(width, depth, hole, height):
    """A box with a square hole through it."""
    corners = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
    vertices = [(x * w / 2, y * d / 2, z) for z in (0, height) for w, d in ((width, depth), (hole, hole)) for x, y in corners]
    faces = []
    for k in range(4):
        m = (k + 1) % 4
        for a, b, c, d in ((k, m, m + 8, k + 8), (m + 4, k + 4, k + 12, m + 12), (m, k, k + 4, m + 4), (k + 8, m + 8, m + 12, k + 12)):
            faces += [(a, b, c), (a, c, d)]
    return vertices, faces


def cases():
    part = "normal_part"
    two = [{"parts": [(box(60, 60, 0, 12), part, {"extruder": 1}), (box(30, 50, 0, 12, 50), part, {"extruder": 2})],
            "at": [(250, 250, 0.0)]}]
    lean = [{"parts": [(cone(60, 30, 40), part, {"extruder": 1})], "at": [(250, 250, 0.0)]}]
    ranges = [(5, 10, {"layer_height": 1.2, "extruder": 0}), (10, 12, {"layer_height": 0.6, "extruder": 0})]
    everything = {**RAMPS, **FLOW, **COOLING, **ZONES, **SCREW, **ADAPTIVE}
    tower, no_tower = {"enable_prime_tower": "1"}, {"enable_prime_tower": "0"}
    holed = [{"parts": [(plate_with_hole(120, 90, 30, 9), part, {"extruder": 1})], "at": [(250, 250, 0.0)]}]
    nine = [{"parts": [(box(40, 40, 0, 6, x, y), part, {"extruder": 1}) for x in (-60, 0, 60) for y in (-50, 0, 50)], "at": [(250, 250, 0.0)]}]
    single = {**no_tower, "single_path_mode": "1", "sparse_infill_density": "20%"}
    joined = {
        f"single-{pattern}": (holed, {**single, "sparse_infill_pattern": pattern, **own})
        for pattern, own in {"rectilinear": {}, "grid": {"fill_multiline": "2"}, "cubic": {}, "lightning": {}, "crosszag": {}, "lockedzag": {}}.items()
    }
    return {
        "plain": (two, no_tower),
        "ramps-linear": (two, {**no_tower, **RAMPS, "pellet_ers_ramp_profile": "linear"}),
        "ramps-sqrt": (lean, {**no_tower, **RAMPS}),
        "ramps-exponential": (two, {**tower, **RAMPS, **FLOW, "pellet_ers_ramp_profile": "exponential"}),
        "cooling": (two, {**no_tower, **COOLING}),
        "zones": (two, {**no_tower, **ZONES, **SCREW, "machine_start_gcode": "HEAT A={multi_zone_1_initial_layer[0]}"}),
        "zones-marlin": (two, {**tower, **ZONES, **SCREW, "gcode_flavor": "marlin", "machine_start_gcode": "G28"}),
        "adaptive": ([{**lean[0], "ranges": ranges}], {**no_tower, **ADAPTIVE}),
        "spiral": (lean, {**no_tower, **RAMPS, **ZONES, **VASE}),
        "other": (two, {**no_tower, **everything, "max_volumetric_extrusion_rate_slope": "0", "pellet_modded_printer": "0"}),
        **joined,
        "single-path": (two, single),
        "single-ribs": (holed, {**single, "single_path_wall_ribs": "1", "single_path_wall_rib_max_length": "60", "sparse_infill_pattern": "grid", "wall_loops": "3"}),
        "parts": (nine, {**no_tower, "pellet_modded_printer": "0"}),
        "spiral-lift": (nine, {**no_tower, "pellet_modded_printer": "0", "initial_layer_print_height": "0.15", "z_hop_types": ["Spiral Lift"]}),
        "too-narrow": (two, {**no_tower, "layer_height": "0.24", "support_line_width": "0.45", "raft_layers": "2", "support_type": "tree(auto)"}),
    }


def main():
    record = "--record" in sys.argv[2:]
    program = os.path.abspath(sys.argv[1])
    settings = json.load(open(os.path.join(DATA, "ginger_g1_two_filaments.json")))
    seen = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name, (objects, own) in cases().items():
            folder = os.path.join(tmp, name)
            os.makedirs(folder)
            write_project(os.path.join(folder, "model.3mf"), objects, stale=own, app="OrcaSlicer-2.5.2", settings=settings)
            seen[name] = observe([program] + ([] if record else ["--engine", "orca"]), folder, [AS_SAVED])
    if record:
        with open(EXPECTED, "w") as out:
            out.write("{\n" + ",\n".join("  " + json.dumps(k) + ": " + json.dumps(v) for k, v in seen.items()) + "\n}\n")
        print("pellet-printers: recorded")
        return 0
    problems = []
    for name, expected in json.load(open(EXPECTED)).items():
        problems += [f"{name} {key}: {json.dumps(seen[name][key])[:400]}" for key in expected if seen[name][key] != expected[key]]
    print("pellet-printers: " + ("equal" if not problems else "DIFFERS " + "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
