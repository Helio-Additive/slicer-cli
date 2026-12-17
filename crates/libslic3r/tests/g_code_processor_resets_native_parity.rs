//! What reset() leaves in six types of GCodeProcessor, against the pin (R1048): PrintEstimatedStatistics::Mode
//! (GCodeProcessor.hpp:81-95), PrintEstimatedStatistics (:114-131, which resets copies of its modes, so they keep
//! their values), GCodeProcessorResult::SettingsIds (:198-202), GCodeProcessor::CpColor (GCodeProcessor.cpp:240-244),
//! GCodeProcessor::TimeMachine::State (:292-301), TimeMachine::CustomGCodeTime (:303-308) and GCodeProcessorResult
//! (:1571-1615; R1048 RESULT_RESET_ALL_MEMBERS for the eight members the port lacked).
//!
//! `tests/data/g_code_processor_resets/vectors.txt.gz` is the output of `gen.cpp` beside it (gzip -9n), which
//! reads GCodeProcessor.hpp with its private members public and links the engine's libslic3r. Each line holds the
//! members before and after reset(); the test builds the value from the first half, resets it and prints it as
//! the second half.
use std::collections::BTreeMap;
use std::io::Read;

use libslic3r::custom_g_code::Type as CustomGCodeType;
use libslic3r::extrusion_entity::ExtrusionRole as R;
use libslic3r::gcode::g_code_processor::{
    CpColor, CustomGCodeTime, EMoveType as M, GCodeProcessorResult, Mode, MoveVertex, PausePrintInfo,
    PrintEstimatedStatistics, SettingsIds, SkipType, SliceWarning, State,
};

const SKIP_TYPES: [SkipType; 4] = [SkipType::StTimelapse, SkipType::StHeadWrapDetect, SkipType::StOther, SkipType::StNone];

fn custom_item() -> libslic3r::custom_g_code::Item {
    libslic3r::custom_g_code::Item {
        print_z: 0.0,
        gcode_type: CustomGCodeType::ColorChange,
        extruder: 1,
        color: String::new(),
        extra: String::new(),
    }
}

fn read_result(i: &mut In) -> GCodeProcessorResult {
    let mut r = GCodeProcessorResult::default();
    r.moves = vec![MoveVertex::default(); i.n()];
    r.lines_ends = vec![7; i.n()];
    for k in 0..3 {
        let area: Vec<(f64, f64)> = (0..i.n()).map(|_| (i.d(), i.d())).collect();
        match k {
            0 => r.printable_area = area,
            1 => r.bed_exclude_area = area,
            _ => r.wrapping_exclude_area = area,
        }
    }
    r.toolpath_outside = i.s() == "1";
    r.is_helio_gcode = i.s() == "1";
    r.label_object_enabled = i.s() == "1";
    r.support_material_on_wipe_tower = i.s() == "1";
    r.long_retraction_when_cut = i.s() == "1";
    r.timelapse_warning_code = i.s().parse().unwrap();
    r.support_traditional_timelapse = i.s() == "1";
    r.printable_height = i.f();
    r.settings_ids.print = i.text();
    r.settings_ids.filament = vec!["GF1".to_string(); i.n()];
    r.settings_ids.printer = i.text();
    r.filaments_count = i.n();
    r.extruder_colors = vec!["#FF0000".to_string(); i.n()];
    r.filament_diameters = (0..i.n()).map(|_| i.f()).collect();
    r.required_nozzle_hrc = (0..i.n()).map(|_| i.s().parse().unwrap()).collect();
    r.filament_densities = (0..i.n()).map(|_| i.f()).collect();
    r.filament_costs = (0..i.n()).map(|_| i.f()).collect();
    r.custom_gcode_per_print_z = (0..i.n()).map(|_| custom_item()).collect();
    r.spiral_vase_layers = (0..i.n()).map(|_| (i.f(), (i.n(), i.n()))).collect();
    for _ in 0..i.n() {
        let key: Vec<u32> = (0..i.n()).map(|_| i.n() as u32).collect();
        let ranges: Vec<(i32, i32)> = (0..i.n()).map(|_| (i.s().parse().unwrap(), i.s().parse().unwrap())).collect();
        r.layer_filaments.insert(key, ranges);
    }
    for _ in 0..i.n() {
        let a: i32 = i.s().parse().unwrap();
        let b: i32 = i.s().parse().unwrap();
        r.filament_change_count_map.insert((a, b), i.s().parse().unwrap());
    }
    r.filament_change_sequence = vec![3; i.n()];
    r.nozzle_change_sequence = vec![1; i.n()];
    r.optimal_assignment = vec![2; i.n()];
    r.pause_printing = vec![PausePrintInfo::default(); i.n()];
    for k in 0..i.n() {
        r.skippable_part_time.insert(SKIP_TYPES[k], 0.0);
    }
    r.warnings = vec![SliceWarning::default(); i.n()];
    r.used_mixed_filaments = vec![4; i.n()];
    r.directly_used_filaments = vec![5; i.n()];
    r.filament_vitrification_temperature = vec![55; i.n()];
    r.limit_filament_maps = vec![1; i.n()];
    r.initial_layer_time = i.f();
    r
}

fn write_result(o: &mut Out, r: &GCodeProcessorResult) {
    o.n(r.moves.len());
    o.n(r.lines_ends.len());
    for a in [&r.printable_area, &r.bed_exclude_area, &r.wrapping_exclude_area] {
        o.n(a.len());
        for (x, y) in a {
            o.d(*x);
            o.d(*y);
        }
    }
    for b in [r.toolpath_outside, r.is_helio_gcode, r.label_object_enabled, r.support_material_on_wipe_tower, r.long_retraction_when_cut] {
        o.n(b as usize);
    }
    o.0.push(r.timelapse_warning_code.to_string());
    o.n(r.support_traditional_timelapse as usize);
    o.f(r.printable_height);
    o.text(&r.settings_ids.print);
    o.n(r.settings_ids.filament.len());
    o.text(&r.settings_ids.printer);
    o.n(r.filaments_count);
    o.n(r.extruder_colors.len());
    o.n(r.filament_diameters.len());
    r.filament_diameters.iter().for_each(|v| o.f(*v));
    o.n(r.required_nozzle_hrc.len());
    r.required_nozzle_hrc.iter().for_each(|v| o.0.push(v.to_string()));
    o.n(r.filament_densities.len());
    r.filament_densities.iter().for_each(|v| o.f(*v));
    o.n(r.filament_costs.len());
    r.filament_costs.iter().for_each(|v| o.f(*v));
    o.n(r.custom_gcode_per_print_z.len());
    o.n(r.spiral_vase_layers.len());
    for (z, (a, b)) in &r.spiral_vase_layers {
        o.f(*z);
        o.n(*a);
        o.n(*b);
    }
    let mut lf: Vec<(&Vec<u32>, &Vec<(i32, i32)>)> = r.layer_filaments.iter().collect();
    lf.sort();
    o.n(lf.len());
    for (k, v) in lf {
        o.n(k.len());
        k.iter().for_each(|x| o.n(*x as usize));
        o.n(v.len());
        for (a, b) in v {
            o.0.push(a.to_string());
            o.0.push(b.to_string());
        }
    }
    o.n(r.filament_change_count_map.len());
    for ((a, b), c) in &r.filament_change_count_map {
        o.0.push(a.to_string());
        o.0.push(b.to_string());
        o.0.push(c.to_string());
    }
    for n in [
        r.filament_change_sequence.len(),
        r.nozzle_change_sequence.len(),
        r.optimal_assignment.len(),
        r.pause_printing.len(),
        r.skippable_part_time.len(),
        r.warnings.len(),
        r.used_mixed_filaments.len(),
        r.directly_used_filaments.len(),
        r.filament_vitrification_temperature.len(),
        r.limit_filament_maps.len(),
    ] {
        o.n(n);
    }
    o.f(r.initial_layer_time);
}

const ROLES: [R; 21] = [
    R::None, R::Perimeter, R::ExternalPerimeter, R::OverhangPerimeter, R::InternalInfill, R::SolidInfill,
    R::FloatingVerticalShell, R::TopSolidInfill, R::BottomSurface, R::Ironing, R::BridgeInfill, R::GapFill, R::Skirt,
    R::Brim, R::SupportMaterial, R::SupportMaterialInterface, R::SupportTransition, R::SupportIroning, R::WipeTower,
    R::Custom, R::Flush,
];
const MOVES: [M; 11] = [
    M::Noop, M::Retract, M::Unretract, M::Seam, M::ToolChange, M::ColorChange, M::PausePrint, M::CustomGCode, M::Travel,
    M::Wipe, M::Extrude,
];

fn read_vectors() -> String {
    let path = format!("{}/tests/data/g_code_processor_resets/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(path).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

struct In<'a>(std::str::Split<'a, char>);
impl In<'_> {
    fn s(&mut self) -> &str {
        self.0.next().unwrap()
    }
    fn n(&mut self) -> usize {
        self.s().parse().unwrap()
    }
    fn f(&mut self) -> f32 {
        f32::from_bits(u32::from_str_radix(self.s(), 16).unwrap())
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).unwrap())
    }
    fn text(&mut self) -> String {
        let h = self.s();
        if h == "-" {
            return String::new();
        }
        String::from_utf8((0..h.len()).step_by(2).map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap()).collect()).unwrap()
    }
}

#[derive(Default)]
struct Out(Vec<String>);
impl Out {
    fn n(&mut self, v: usize) {
        self.0.push(v.to_string());
    }
    fn f(&mut self, v: f32) {
        self.0.push(format!("{:08x}", v.to_bits()));
    }
    fn d(&mut self, v: f64) {
        self.0.push(format!("{:016x}", v.to_bits()));
    }
    fn text(&mut self, v: &str) {
        self.0.push(if v.is_empty() { "-".to_string() } else { v.bytes().map(|b| format!("{b:02x}")).collect() });
    }
}

fn cgt_type(i: &mut In) -> CustomGCodeType {
    assert_eq!(i.s(), "0");
    CustomGCodeType::ColorChange
}

fn read_mode(i: &mut In) -> Mode {
    let mut m = Mode::default();
    m.time = i.f();
    m.prepare_time = i.f();
    m.custom_gcode_times = (0..i.n()).map(|_| (cgt_type(i), (i.f(), i.f()))).collect();
    m.moves_times = (0..i.n()).map(|_| (MOVES[i.n()], i.f())).collect();
    m.roles_times = (0..i.n()).map(|_| (ROLES[i.n()], i.f())).collect();
    m.layers_times = (0..i.n()).map(|_| i.f()).collect();
    m.preview_layers_times = (0..i.n()).map(|_| i.f()).collect();
    m
}

fn write_mode(o: &mut Out, m: &Mode) {
    o.f(m.time);
    o.f(m.prepare_time);
    o.n(m.custom_gcode_times.len());
    for (_, (a, b)) in &m.custom_gcode_times {
        o.n(0);
        o.f(*a);
        o.f(*b);
    }
    o.n(m.moves_times.len());
    for (t, v) in &m.moves_times {
        o.n(*t as usize);
        o.f(*v);
    }
    o.n(m.roles_times.len());
    for (r, v) in &m.roles_times {
        o.n(*r as usize);
        o.f(*v);
    }
    o.n(m.layers_times.len());
    m.layers_times.iter().for_each(|v| o.f(*v));
    o.n(m.preview_layers_times.len());
    m.preview_layers_times.iter().for_each(|v| o.f(*v));
}

fn stats_maps(st: &mut PrintEstimatedStatistics) -> [&mut BTreeMap<usize, f64>; 7] {
    [
        &mut st.model_volumes_per_extruder,
        &mut st.wipe_tower_volumes_per_extruder,
        &mut st.support_volumes_per_extruder,
        &mut st.total_volumes_per_extruder,
        &mut st.flush_per_filament,
        &mut st.load_time_per_filament,
        &mut st.unload_time_per_filament,
    ]
}

fn write_stats(o: &mut Out, st: &mut PrintEstimatedStatistics) {
    o.n(st.volumes_per_color_change.len());
    st.volumes_per_color_change.clone().iter().for_each(|v| o.d(*v));
    for m in stats_maps(st) {
        o.n(m.len());
        for (k, v) in m.iter() {
            o.n(*k);
            o.d(*v);
        }
    }
    o.n(st.used_filaments_per_role.len());
    for (r, (a, b)) in &st.used_filaments_per_role {
        o.n(*r as usize);
        o.d(*a);
        o.d(*b);
    }
    for m in &st.modes {
        o.f(m.time);
        o.f(m.prepare_time);
        o.n(m.layers_times.len());
        m.layers_times.iter().for_each(|v| o.f(*v));
    }
    o.n(st.total_flush_filament_changes as usize);
    o.n(st.total_filament_changes as usize);
}

#[test]
fn g_code_processor_resets_match_the_pin() {
    let text = read_vectors();
    let mut counts = BTreeMap::<String, usize>::new();
    for line in text.lines() {
        let (before, want) = line.split_once(" -> ").unwrap();
        let mut i = In(before.split(' '));
        let kind = i.s().to_string();
        let mut o = Out::default();
        match kind.as_str() {
            "mode" => {
                let mut m = read_mode(&mut i);
                m.reset();
                write_mode(&mut o, &m);
            }
            "stats" => {
                let mut st = PrintEstimatedStatistics::default();
                st.volumes_per_color_change = (0..i.n()).map(|_| i.d()).collect();
                for m in stats_maps(&mut st) {
                    *m = (0..i.n()).map(|_| (i.n(), i.d())).collect();
                }
                st.used_filaments_per_role = (0..i.n()).map(|_| (i.n() as u8, (i.d(), i.d()))).collect();
                for m in st.modes.iter_mut() {
                    m.time = i.f();
                    m.prepare_time = i.f();
                    m.layers_times = (0..i.n()).map(|_| i.f()).collect();
                }
                st.total_flush_filament_changes = i.n() as u32;
                st.total_filament_changes = i.n() as u32;
                st.reset();
                write_stats(&mut o, &mut st);
            }
            "ids" => {
                let mut ids = SettingsIds::default();
                ids.print = i.text();
                ids.filament = (0..i.n()).map(|_| i.text()).collect();
                ids.printer = i.text();
                ids.reset();
                o.text(&ids.print);
                o.n(ids.filament.len());
                ids.filament.iter().for_each(|f| o.text(f));
                o.text(&ids.printer);
            }
            "cp" => {
                let mut cp = CpColor::default();
                cp.counter = i.n() as u8;
                cp.current = i.n() as u8;
                cp.reset();
                o.n(cp.counter as usize);
                o.n(cp.current as usize);
            }
            "state" => {
                let mut st = State::default();
                st.feedrate = i.f();
                st.safe_feedrate = i.f();
                st.axis_feedrate = [i.d(), i.d(), i.d(), i.d()];
                st.abs_axis_feedrate = [i.d(), i.d(), i.d(), i.d()];
                st.enter_direction = [i.f(), i.f(), i.f()];
                st.exit_direction = [i.f(), i.f(), i.f()];
                st.reset();
                o.f(st.feedrate);
                o.f(st.safe_feedrate);
                st.axis_feedrate.iter().chain(st.abs_axis_feedrate.iter()).for_each(|v| o.d(*v));
                st.enter_direction.iter().chain(st.exit_direction.iter()).for_each(|v| o.f(*v));
            }
            "cgt" => {
                let mut t = CustomGCodeTime::default();
                t.needed = i.s() == "1";
                t.cache = i.f();
                t.times = (0..i.n()).map(|_| (cgt_type(&mut i), i.f())).collect();
                t.reset();
                o.n(t.needed as usize);
                o.f(t.cache);
                o.n(t.times.len());
                for (_, v) in &t.times {
                    o.n(0);
                    o.f(*v);
                }
            }
            "result" => {
                let mut r = read_result(&mut i);
                let mut before = Out::default();
                write_result(&mut before, &r);
                assert_eq!(before.0.join(" "), line.split_once(' ').unwrap().1.split_once(" -> ").unwrap().0, "{line}");
                r.reset();
                write_result(&mut o, &r);
            }
            other => panic!("unknown line kind {other}"),
        }
        assert_eq!(o.0.join(" "), want, "{line}");
        *counts.entry(kind).or_default() += 1;
    }
    let counts: Vec<(String, usize)> = counts.into_iter().collect();
    let want: Vec<(String, usize)> =
        [("cgt", 50), ("cp", 30), ("ids", 50), ("mode", 100), ("result", 60), ("state", 50), ("stats", 100)]
            .iter()
            .map(|(k, v)| (k.to_string(), *v))
            .collect();
    assert_eq!(counts, want);
}
