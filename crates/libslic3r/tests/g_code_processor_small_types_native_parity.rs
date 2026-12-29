//! Small types of GCodeProcessor against the pin (R1048): SeamsDetector (activate, get_first_vertex,
//! set_first_vertex, is_active, has_first_vertex; GCodeProcessor.hpp:1043-1063), ExtruderUsageBlcok
//! (initialize_step_1/2/3 and reset; :416-447), FilamentPrintableResult (has_value and reset; :163-174,
//! GCodeProcessor.cpp:181-185), TimeMachine::merge_adjacent_addtional_time_blocks (GCodeProcessor.cpp:423-442),
//! GCodeCheckResult::reset (GCodeProcessor.hpp:156-160), GCodeProcessor::set_skippable_type (GCodeProcessor.cpp:6234-6246),
//! GCodeProcessor::set_extrusion_role (:6223-6232), FilamentVariantRows::value_at (GCodeProcessor.hpp:791-794),
//! TimeMachine::handle_time_block (GCodeProcessor.cpp:416-421) and TimeMachine::reset (:312-336).
//!
//! `tests/data/g_code_processor_small_types/vectors.txt.gz` is the output of `gen.cpp` beside it (gzip -9n),
//! which reads GCodeProcessor.hpp with its private members public and links the engine's libslic3r.
use std::io::Read;

use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::gcode::g_code_processor::{
    ExtruderUsageBlcok, FilamentPrintableResult, FilamentVariantRows, G1LinesCacheItem, GCodeCheckResult, GCodeProcessor,
    GCodeProcessorResult, MoveVertex, SeamsDetector, SkipType, StopTime, TimeBlock, TimeMachine,
};

use ExtrusionRole as R;
const ROLES: [R; 22] = [
    R::None, R::Perimeter, R::ExternalPerimeter, R::OverhangPerimeter, R::InternalInfill, R::SolidInfill,
    R::FloatingVerticalShell, R::TopSolidInfill, R::BottomSurface, R::Ironing, R::BridgeInfill, R::GapFill, R::Skirt,
    R::Brim, R::SupportMaterial, R::SupportMaterialInterface, R::SupportTransition, R::SupportIroning, R::WipeTower,
    R::Custom, R::Flush, R::Mixed,
];
const SKIP_TYPES: [SkipType; 4] = [SkipType::StTimelapse, SkipType::StHeadWrapDetect, SkipType::StOther, SkipType::StNone];

fn write_machine(m: &TimeMachine) -> String {
    let mut out = vec![(m.enabled as i32).to_string()];
    for v in [
        m.acceleration,
        m.max_acceleration,
        m.retract_acceleration,
        m.max_retract_acceleration,
        m.travel_acceleration,
        m.max_travel_acceleration,
        m.extrude_factor_override_percentage,
        // `double time` since pin 7aff212 (GCodeProcessor.hpp 682); the vectors hold the float of the pin before.
        m.time as f32,
        m.prepare_time,
    ] {
        out.push(hf(v));
    }
    out.push(m.stop_times.len().to_string());
    out.push(m.pause_times.len().to_string());
    out.push(hf(m.curr.feedrate));
    out.push(hf(m.prev.safe_feedrate));
    out.push((m.gcode_time.needed as i32).to_string());
    out.push(hf(m.gcode_time.cache));
    out.push(m.blocks.len().to_string());
    out.push(m.g1_times_cache.len().to_string());
    out.extend(m.moves_time.iter().map(|v| hf(*v)));
    out.extend(m.roles_time.iter().map(|v| hf(*v)));
    out.push(m.layers_time.len().to_string());
    out.push(m.m_additional_time_buffer.len().to_string());
    out.join(" ")
}

fn write_check(r: &GCodeCheckResult) -> String {
    let mut out = vec![r.error_code.to_string()];
    for m in [&r.print_area_error_infos, &r.print_height_error_infos] {
        out.push(m.len().to_string());
        for (k, v) in m {
            out.push(k.to_string());
            out.push(v.len().to_string());
            for (a, b) in v {
                out.push(a.to_string());
                out.push(b.to_string());
            }
        }
    }
    out.join(" ")
}

fn read_vectors() -> String {
    let path = format!("{}/tests/data/g_code_processor_small_types/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(path).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

fn f(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).unwrap())
}

fn hf(v: f32) -> String {
    format!("{:08x}", v.to_bits())
}

fn hex_text(s: &str) -> String {
    if s == "-" {
        return String::new();
    }
    String::from_utf8((0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()).unwrap()
}

fn text_hex(s: &str) -> String {
    if s.is_empty() {
        "-".to_string()
    } else {
        s.bytes().map(|b| format!("{b:02x}")).collect()
    }
}

fn role(v: &str) -> ExtrusionRole {
    match v {
        "0" => ExtrusionRole::None,
        "1" => ExtrusionRole::Perimeter,
        "20" => ExtrusionRole::Flush,
        other => panic!("role {other}"),
    }
}

fn usage_fields(u: &ExtruderUsageBlcok) -> String {
    format!(
        "{},{},{},{},{},{},{},{},{},{}",
        u.extruder_id,
        u.start_id,
        u.end_id,
        u.start_filament,
        u.end_filament,
        u.start_nozzle_id,
        u.end_nozzle_id,
        u.post_extrusion_start_id,
        u.post_extrusion_end_id,
        u.ignore_cooling_before_tower as i32
    )
}

#[test]
fn g_code_processor_small_types_match_the_pin() {
    assert_eq!(ExtrusionRole::Flush as u8, 20);
    let text = read_vectors();
    let mut counts = [0usize; 10];
    for line in text.lines() {
        let (input, want) = line.split_once(" -> ").unwrap();
        let mut t = input.split(' ');
        let got: String = match t.next().unwrap() {
            "seam" => {
                let mut d = SeamsDetector::default();
                let mut states = Vec::new();
                for op in t {
                    if let Some(a) = op.strip_prefix('a') {
                        d.activate(a == "1");
                    } else {
                        let v: Vec<f32> = op[1..].split(',').map(f).collect();
                        d.set_first_vertex([v[0], v[1], v[2]]);
                    }
                    let mut st = format!("{}{}", d.is_active() as i32, d.has_first_vertex() as i32);
                    if let Some(v) = d.get_first_vertex() {
                        st += &format!(",{},{},{}", hf(v[0]), hf(v[1]), hf(v[2]));
                    }
                    states.push(st);
                }
                counts[0] += 1;
                states.join(" ")
            }
            "usage" => {
                let mut u = ExtruderUsageBlcok::default();
                u.ignore_cooling_before_tower = t.next().unwrap() == "1";
                let mut after = Vec::new();
                for op in t {
                    let a: Vec<i32> = op.split(',').skip(1).map(|v| v.parse().unwrap()).collect();
                    match &op[..1] {
                        "1" => u.initialize_step_1(a[0], a[1], a[2], a[3]),
                        "2" => u.initialize_step_2(a[0]),
                        "3" => u.initialize_step_3(a[0], a[1], a[2], a[3]),
                        _ => u.reset(),
                    }
                    after.push(usage_fields(&u));
                }
                counts[1] += 1;
                after.join(" ")
            }
            "printable" => {
                let n: usize = t.next().unwrap().parse().unwrap();
                let mut r = FilamentPrintableResult::default();
                r.conflict_filament = (0..n).map(|_| t.next().unwrap().parse().unwrap()).collect();
                r.plate_name = hex_text(t.next().unwrap());
                let before = r.has_value() as i32;
                r.reset();
                counts[2] += 1;
                format!("{before} | {} {} {}", r.has_value() as i32, r.conflict_filament.len(), text_hex(&r.plate_name))
            }
            "merge" => {
                let n: usize = t.next().unwrap().parse().unwrap();
                let buffer: Vec<(ExtrusionRole, f32)> = (0..n).map(|_| (role(t.next().unwrap()), f(t.next().unwrap()))).collect();
                let merged = TimeMachine::merge_adjacent_addtional_time_blocks(&buffer);
                counts[3] += 1;
                let mut out = vec![merged.len().to_string()];
                for (r, v) in &merged {
                    out.push((*r as u8).to_string());
                    out.push(hf(*v));
                }
                out.join(" ")
            }
            "check" => {
                let mut r = GCodeCheckResult::default();
                r.error_code = t.next().unwrap().parse().unwrap();
                for k in 0..2 {
                    let n: usize = t.next().unwrap().parse().unwrap();
                    for _ in 0..n {
                        let key: i32 = t.next().unwrap().parse().unwrap();
                        let m: usize = t.next().unwrap().parse().unwrap();
                        let v: Vec<(i32, i32)> =
                            (0..m).map(|_| (t.next().unwrap().parse().unwrap(), t.next().unwrap().parse().unwrap())).collect();
                        if k == 0 { &mut r.print_area_error_infos } else { &mut r.print_height_error_infos }.insert(key, v);
                    }
                }
                assert_eq!(write_check(&r), input.split_once(' ').unwrap().1, "{line}");
                r.reset();
                counts[4] += 1;
                write_check(&r)
            }
            "skip" => {
                let mut p = GCodeProcessor::new();
                p.m_skippable = t.next().unwrap() == "1";
                p.set_skippable_type(&hex_text(t.next().unwrap()));
                counts[5] += 1;
                SKIP_TYPES.iter().position(|k| *k == p.m_skippable_type).unwrap().to_string()
            }
            "role" => {
                let mut p = GCodeProcessor::new();
                let mut out = Vec::new();
                for r in t {
                    p.set_extrusion_role(ROLES[r.parse::<usize>().unwrap()]);
                    out.push((p.m_extrusion_role as u8).to_string());
                }
                counts[6] += 1;
                out.join(" ")
            }
            "vat" => {
                let row: i32 = t.next().unwrap().parse().unwrap();
                let n: usize = t.next().unwrap().parse().unwrap();
                let iv: Vec<i32> = (0..n).map(|_| t.next().unwrap().parse().unwrap()).collect();
                let n: usize = t.next().unwrap().parse().unwrap();
                let fv: Vec<f32> = (0..n).map(|_| f(t.next().unwrap())).collect();
                counts[7] += 1;
                format!("{} {}", FilamentVariantRows::value_at(&iv, row), hf(FilamentVariantRows::value_at(&fv, row)))
            }
            "tblock" => {
                let mut result = GCodeProcessorResult::default();
                result.moves = vec![MoveVertex::default(); 4];
                let v: Vec<&str> = t.collect();
                for b in v.chunks(9) {
                    let mut block = TimeBlock::default();
                    block.skippable_type = SKIP_TYPES[b[0].parse::<usize>().unwrap()];
                    block.move_id = b[1].parse().unwrap();
                    block.distance = f(b[2]);
                    block.acceleration = f(b[3]);
                    block.feedrate_profile.entry = f(b[4]);
                    block.feedrate_profile.cruise = f(b[5]);
                    block.feedrate_profile.exit = f(b[6]);
                    block.calculate_trapezoid();
                    TimeMachine::handle_time_block(&block, f(b[7]), b[8].parse().unwrap(), &mut result);
                }
                let mut out = Vec::new();
                for k in SKIP_TYPES {
                    out.push(result.skippable_part_time.get(&k).map(|v| hf(*v)).unwrap_or_else(|| "-".to_string()));
                }
                for m in &result.moves {
                    out.push(hf(m.time[0]));
                    out.push(hf(m.time[1]));
                }
                counts[8] += 1;
                out.join(" ")
            }
            "tmreset" => {
                let mut m = TimeMachine::default();
                m.enabled = t.next().unwrap() == "1";
                m.acceleration = f(t.next().unwrap());
                m.max_acceleration = f(t.next().unwrap());
                m.retract_acceleration = f(t.next().unwrap());
                m.max_retract_acceleration = f(t.next().unwrap());
                m.travel_acceleration = f(t.next().unwrap());
                m.max_travel_acceleration = f(t.next().unwrap());
                m.extrude_factor_override_percentage = f(t.next().unwrap());
                m.time = f(t.next().unwrap()) as f64;
                m.prepare_time = f(t.next().unwrap());
                m.stop_times = (0..t.next().unwrap().parse::<usize>().unwrap())
                    .map(|_| StopTime { g1_line_id: 1, elapsed_time: 2.0, layer_id: 3 })
                    .collect();
                m.pause_times = (0..t.next().unwrap().parse::<usize>().unwrap())
                    .map(|_| StopTime { g1_line_id: 4, elapsed_time: 5.0, layer_id: 6 })
                    .collect();
                m.curr.feedrate = f(t.next().unwrap());
                m.prev.safe_feedrate = f(t.next().unwrap());
                m.gcode_time.needed = t.next().unwrap() == "1";
                m.gcode_time.cache = f(t.next().unwrap());
                m.blocks = vec![TimeBlock::default(); t.next().unwrap().parse().unwrap()];
                m.g1_times_cache = (0..t.next().unwrap().parse::<usize>().unwrap())
                    .map(|_| G1LinesCacheItem { id: 7, elapsed_time: 8.0 })
                    .collect();
                for v in m.moves_time.iter_mut() {
                    *v = f(t.next().unwrap());
                }
                for v in m.roles_time.iter_mut() {
                    *v = f(t.next().unwrap());
                }
                m.layers_time = vec![1.5; t.next().unwrap().parse().unwrap()];
                m.m_additional_time_buffer = vec![(R::None, 2.5); t.next().unwrap().parse().unwrap()];
                assert_eq!(write_machine(&m), input.split_once(' ').unwrap().1, "{line}");
                m.reset();
                counts[9] += 1;
                write_machine(&m)
            }
            other => panic!("unknown line kind {other}"),
        };
        assert_eq!(got, want, "{line}");
    }
    assert_eq!(counts, [300, 300, 60, 300, 60, 100, 100, 100, 150, 60]);
}
