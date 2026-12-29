//! GCodeProcessor's machine accessors and a planner block's time against the pin (R1048): get_xyz_max_jerk
//! (GCodeProcessor.cpp:6302-6307), get/set_retract_acceleration (:6309-6323), get/set_acceleration
//! (:6325-6339), get/set_travel_acceleration (:6341-6355), get_filament_load_time (:6357-6361),
//! get_filament_unload_time (:6363-6367), get_extruder_change_time (:6369-6373), get_hotend_change_time
//! (:6375-6378), Trapezoid::deceleration_time (:256-259), TimeBlock::time (:283-288), and get_time,
//! get_prepare_time, get_custom_gcode_times, get_moves_time, get_roles_time, get_layers_time (:2888-2942, 2977-2982),
//! get_extruder_id, get_filament_id, get_last_filament_id (:6565-6594), set_xy_offset, detect_layer_based_on_tag and
//! is_helio_gcode (GCodeProcessor.hpp:546, 1336-1341), and TimeProcessor::reset (GCodeProcessor.cpp:554-569).
//!
//! `tests/data/g_code_processor_accessors/vectors.txt.gz` is the output of `gen.cpp` beside it (gzip -9n),
//! which reads GCodeProcessor.hpp with its private members public and links the engine's libslic3r.
use std::io::Read;

use libslic3r::custom_g_code::Type as CustomGCodeType;
use libslic3r::gcode::g_code_processor::{ETimeMode, GCodeProcessor, TimeBlock, Trapezoid};

const CUSTOM_TYPES: [CustomGCodeType; 6] = [
    CustomGCodeType::ColorChange,
    CustomGCodeType::PausePrint,
    CustomGCodeType::ToolChange,
    CustomGCodeType::Template,
    CustomGCodeType::Custom,
    CustomGCodeType::Unknown,
];

fn custom_index(t: CustomGCodeType) -> usize {
    CUSTOM_TYPES.iter().position(|c| *c == t).unwrap()
}

fn read_vectors() -> String {
    let path = format!("{}/tests/data/g_code_processor_accessors/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(path).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

fn f(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).unwrap())
}

fn limit_lists(ml: &mut libslic3r::gcode::g_code_processor::MachineLimits) -> [&mut Vec<f32>; 17] {
    [
        &mut ml.machine_max_acceleration_x,
        &mut ml.machine_max_acceleration_y,
        &mut ml.machine_max_acceleration_z,
        &mut ml.machine_max_acceleration_e,
        &mut ml.machine_max_acceleration_extruding,
        &mut ml.machine_max_acceleration_retracting,
        &mut ml.machine_max_acceleration_travel,
        &mut ml.machine_max_speed_x,
        &mut ml.machine_max_speed_y,
        &mut ml.machine_max_speed_z,
        &mut ml.machine_max_speed_e,
        &mut ml.machine_max_jerk_x,
        &mut ml.machine_max_jerk_y,
        &mut ml.machine_max_jerk_z,
        &mut ml.machine_max_jerk_e,
        &mut ml.machine_min_extruding_rate,
        &mut ml.machine_min_travel_rate,
    ]
}

fn write_time_processor(t: &mut libslic3r::gcode::g_code_processor::TimeProcessor) -> Vec<String> {
    let mut out = vec![(t.extruder_unloaded as i32).to_string(), (t.machine_envelope_processing_enabled as i32).to_string()];
    for l in limit_lists(&mut t.machine_limits) {
        out.push(l.len().to_string());
        out.extend(l.iter().map(|v| hf(*v)));
    }
    for v in [t.filament_load_times, t.filament_unload_times, t.extruder_change_times, t.hotend_change_times] {
        out.push(hf(v));
    }
    for m in &t.machines {
        out.push((m.enabled as i32).to_string());
        out.push(hf(m.acceleration));
        out.push(hf(m.time as f32));
    }
    out
}

fn hf(v: f32) -> String {
    format!("{:08x}", v.to_bits())
}

const MODES: [ETimeMode; 2] = [ETimeMode::Normal, ETimeMode::Stealth];

#[test]
fn g_code_processor_accessors_match_the_pin() {
    let text = read_vectors();
    let mut counts = [0usize; 8];
    for line in text.lines() {
        let (input, want) = line.split_once(" -> ").unwrap();
        let mut t = input.split_whitespace();
        let got: Vec<String> = match t.next().unwrap() {
            "acc" => {
                let mode: usize = t.next().unwrap().parse().unwrap();
                let mut p = GCodeProcessor::new();
                {
                    let m = &mut p.m_time_processor.machines[mode];
                    m.max_acceleration = f(t.next().unwrap());
                    m.max_retract_acceleration = f(t.next().unwrap());
                    m.max_travel_acceleration = f(t.next().unwrap());
                }
                let value = f(t.next().unwrap());
                p.set_acceleration(MODES[mode], value);
                p.set_retract_acceleration(MODES[mode], value);
                p.set_travel_acceleration(MODES[mode], value);
                counts[0] += 1;
                MODES
                    .iter()
                    .flat_map(|&m| [p.get_acceleration(m), p.get_retract_acceleration(m), p.get_travel_acceleration(m)])
                    .map(hf)
                    .collect()
            }
            "jerk" => {
                let mut p = GCodeProcessor::new();
                let mut lists: Vec<Vec<f32>> = Vec::new();
                for _ in 0..3 {
                    let n: usize = t.next().unwrap().parse().unwrap();
                    lists.push((0..n).map(|_| f(t.next().unwrap())).collect());
                }
                let ml = &mut p.m_time_processor.machine_limits;
                ml.machine_max_jerk_x = lists[0].clone();
                ml.machine_max_jerk_y = lists[1].clone();
                ml.machine_max_jerk_z = lists[2].clone();
                counts[1] += 1;
                MODES.iter().flat_map(|&m| p.get_xyz_max_jerk(m)).map(hf).collect()
            }
            "times" => {
                let mut p = GCodeProcessor::new();
                {
                    let tp = &mut p.m_time_processor;
                    tp.extruder_unloaded = t.next().unwrap() == "1";
                    tp.filament_load_times = f(t.next().unwrap());
                    tp.filament_unload_times = f(t.next().unwrap());
                    tp.extruder_change_times = f(t.next().unwrap());
                    tp.hotend_change_times = f(t.next().unwrap());
                }
                let id: usize = t.next().unwrap().parse().unwrap();
                counts[2] += 1;
                [
                    p.get_filament_load_time(id),
                    p.get_filament_unload_time(id),
                    p.get_extruder_change_time(id),
                    p.get_hotend_change_time(),
                ]
                .into_iter()
                .map(hf)
                .collect()
            }
            "dec" => {
                let tz = Trapezoid {
                    accelerate_until: f(t.next().unwrap()),
                    decelerate_after: f(t.next().unwrap()),
                    cruise_feedrate: f(t.next().unwrap()),
                };
                let distance = f(t.next().unwrap());
                let acceleration = f(t.next().unwrap());
                counts[3] += 1;
                vec![hf(tz.deceleration_time(distance, acceleration))]
            }
            "block" => {
                let mut b = TimeBlock::default();
                b.distance = f(t.next().unwrap());
                b.acceleration = f(t.next().unwrap());
                b.feedrate_profile.entry = f(t.next().unwrap());
                b.feedrate_profile.cruise = f(t.next().unwrap());
                b.feedrate_profile.exit = f(t.next().unwrap());
                b.calculate_trapezoid();
                counts[4] += 1;
                [b.trapezoid.accelerate_until, b.trapezoid.decelerate_after, b.trapezoid.cruise_feedrate, b.time()]
                    .into_iter()
                    .map(hf)
                    .collect()
            }
            "tget" => {
                let mut p = GCodeProcessor::new();
                for m in p.m_time_processor.machines.iter_mut() {
                    m.time = f(t.next().unwrap()) as f64;
                    m.prepare_time = f(t.next().unwrap());
                    let n: usize = t.next().unwrap().parse().unwrap();
                    m.gcode_time.times = (0..n)
                        .map(|_| (CUSTOM_TYPES[t.next().unwrap().parse::<usize>().unwrap()], f(t.next().unwrap())))
                        .collect();
                    for v in m.moves_time.iter_mut() {
                        *v = f(t.next().unwrap());
                    }
                    assert_eq!(m.roles_time.len(), 22);
                    for v in m.roles_time.iter_mut() {
                        *v = f(t.next().unwrap());
                    }
                    let n: usize = t.next().unwrap().parse().unwrap();
                    m.layers_time = (0..n).map(|_| f(t.next().unwrap())).collect();
                }
                let mut out: Vec<String> = Vec::new();
                for &mode in &MODES {
                    out.push(hf(p.get_time(mode)));
                    out.push(hf(p.get_prepare_time(mode)));
                    for remaining in [false, true] {
                        let c = p.get_custom_gcode_times(mode, remaining);
                        out.push(c.len().to_string());
                        for (ty, (a, b)) in c {
                            out.push(custom_index(ty).to_string());
                            out.push(hf(a));
                            out.push(hf(b));
                        }
                    }
                    let mv = p.get_moves_time(mode);
                    out.push(mv.len().to_string());
                    for (ty, v) in mv {
                        out.push((ty as u8).to_string());
                        out.push(hf(v));
                    }
                    let rl = p.get_roles_time(mode);
                    out.push(rl.len().to_string());
                    for (r, v) in rl {
                        out.push((r as u8).to_string());
                        out.push(hf(v));
                    }
                    let ly = p.get_layers_time(mode);
                    out.push(ly.len().to_string());
                    out.extend(ly.into_iter().map(hf));
                }
                counts[5] += 1;
                out
            }
            "ids" => {
                let mut p = GCodeProcessor::new();
                p.m_extruder_id = t.next().unwrap().parse().unwrap();
                let n: usize = t.next().unwrap().parse().unwrap();
                p.m_filament_id = (0..n).map(|_| t.next().unwrap().parse().unwrap()).collect();
                p.m_last_filament_id = (0..n).map(|_| t.next().unwrap().parse().unwrap()).collect();
                let x = f64::from_bits(u64::from_str_radix(t.next().unwrap(), 16).unwrap());
                let y = f64::from_bits(u64::from_str_radix(t.next().unwrap(), 16).unwrap());
                let tag = t.next().unwrap() == "1";
                p.m_is_helio_gcode = t.next().unwrap() == "1";
                p.set_xy_offset(x, y);
                p.detect_layer_based_on_tag(tag);
                let mut out: Vec<String> = Vec::new();
                for force in [false, true] {
                    out.push(p.get_extruder_id(force).to_string());
                    out.push(p.get_filament_id(force).to_string());
                    out.push(p.get_last_filament_id(force).to_string());
                }
                out.push(format!("{:016x}", p.m_x_offset.to_bits()));
                out.push(format!("{:016x}", p.m_y_offset.to_bits()));
                out.push((p.m_detect_layer_based_on_tag as i32).to_string());
                out.push((p.is_helio_gcode() as i32).to_string());
                counts[6] += 1;
                out
            }
            "tpreset" => {
                let mut p = GCodeProcessor::new();
                let tp = &mut p.m_time_processor;
                tp.extruder_unloaded = t.next().unwrap() == "1";
                tp.machine_envelope_processing_enabled = t.next().unwrap() == "1";
                for l in limit_lists(&mut tp.machine_limits) {
                    let n: usize = t.next().unwrap().parse().unwrap();
                    *l = (0..n).map(|_| f(t.next().unwrap())).collect();
                }
                tp.filament_load_times = f(t.next().unwrap());
                tp.filament_unload_times = f(t.next().unwrap());
                tp.extruder_change_times = f(t.next().unwrap());
                tp.hotend_change_times = f(t.next().unwrap());
                for m in tp.machines.iter_mut() {
                    m.enabled = t.next().unwrap() == "1";
                    m.acceleration = f(t.next().unwrap());
                    m.time = f(t.next().unwrap()) as f64;
                }
                assert_eq!(write_time_processor(tp).join(" "), input.split_once(' ').unwrap().1, "{line}");
                tp.reset();
                counts[7] += 1;
                write_time_processor(tp)
            }
            other => panic!("unknown line kind {other}"),
        };
        let want: Vec<&str> = want.split_whitespace().collect();
        assert_eq!(got, want, "{line}");
    }
    assert_eq!(counts, [300, 200, 100, 400, 400, 200, 200, 40]);
}
