//! GCodeProcessor's handlers of M132, M140, M190, M191, M622, M623, M702 and SYNC against the pin (R1048):
//! process_M132 (GCodeProcessor.cpp:5544-5560), process_M140 (:5576-5581), process_M190 (:5583-5588),
//! process_M191 (:5590-5597), process_M622 (:5776-5785), process_M623 (:5787-5791), process_M702 (:5874-5887)
//! and process_SYNC (:5890-5906) through process_buffer (:2785-2791), with enable_stealth_time_estimator
//! (:2548-2551), is_stealth_time_estimator_enabled and enable_machine_envelope_processing
//! (GCodeProcessor.hpp:1304-1307). Each case is a new processor and one program of 1-8 lines; the state the
//! handlers write is compared: the highest bed temperature, the G29 timing flag, the origin, extruder_unloaded
//! and each machine's additional time buffer. Then process_M106 (:5487-5508) and process_M107 (:5510-5518) over 300
//! fan programs (the part and auxiliary fan speeds; R1048 PROCESS_M106_M107_HAS_CHAR: `line.has('P')` finds a bare P).
//! Then process_T (:5909-5917, 5960-5984), process_M1020 (:5919-5958) and process_filament_change (:6054-6125) over 400
//! tool programs on a processor whose nozzle group comes from ensure_nozzle_group_result (:5993-6052).
//!
//! `tests/data/g_code_processor_commands/vectors.txt.gz` is the output of `gen.cpp` beside it (gzip -9n),
//! which reads GCodeProcessor.hpp with its private members public and links the engine's libslic3r.
use std::io::Read;

use libslic3r::gcode::g_code_processor::{GCodeFlavor, GCodeProcessor};

const FLAVORS: [GCodeFlavor; 4] =
    [GCodeFlavor::MarlinLegacy, GCodeFlavor::MarlinFirmware, GCodeFlavor::RepRapFirmware, GCodeFlavor::RepRapSprinter];

/// A `tool` case: the processor set up as the line says, its tool program run, the state compared.
fn tool_case(input: &str) -> String {
    let mut t = input.split(' ').skip(1);
    let mut p = GCodeProcessor::new();
    let n: usize = t.next().unwrap().parse().unwrap();
    p.result_mut().filaments_count = n;
    p.m_flavor = FLAVORS[t.next().unwrap().parse::<usize>().unwrap()];
    let m: usize = t.next().unwrap().parse().unwrap();
    p.m_filament_maps = (0..m).map(|_| t.next().unwrap().parse().unwrap()).collect();
    p.m_handle_hotend_as_extruder = t.next().unwrap() == "1";
    p.m_time_processor.extruder_unloaded = t.next().unwrap() == "1";
    let f = |v: &str| f32::from_bits(u32::from_str_radix(v, 16).unwrap());
    p.m_time_processor.filament_load_times = f(t.next().unwrap());
    p.m_time_processor.filament_unload_times = f(t.next().unwrap());
    p.m_time_processor.extruder_change_times = f(t.next().unwrap());
    p.ensure_nozzle_group_result(n as i32);
    let h = t.next().unwrap();
    let program: Vec<u8> = (0..h.len()).step_by(2).map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap()).collect();
    p.process_buffer(std::str::from_utf8(&program).unwrap());
    let mut out = vec![p.m_extruder_id.to_string(), p.m_filament_id.len().to_string()];
    out.extend(p.m_filament_id.iter().map(|v| v.to_string()));
    out.push(p.m_last_filament_id.len().to_string());
    out.extend(p.m_last_filament_id.iter().map(|v| v.to_string()));
    out.push((p.m_time_processor.extruder_unloaded as i32).to_string());
    let st = &p.result().print_statistics;
    for map in [&st.load_time_per_filament, &st.unload_time_per_filament] {
        out.push(map.len().to_string());
        for (k, v) in map {
            out.push(k.to_string());
            out.push(format!("{:016x}", v.to_bits()));
        }
    }
    out.push(st.total_filament_changes.to_string());
    out.push(st.total_flush_filament_changes.to_string());
    for machine in &p.m_time_processor.machines {
        out.push(machine.m_additional_time_buffer.len().to_string());
        for (role, time) in &machine.m_additional_time_buffer {
            out.push((*role as u8).to_string());
            out.push(hf(*time));
        }
    }
    out.push(p.m_cp_color.current.to_string());
    out.push(p.result().moves.len().to_string());
    for mv in &p.result().moves {
        out.push((mv.move_type as u8).to_string());
        out.push(mv.extruder_id.to_string());
        out.push(mv.cp_color_id.to_string());
    }
    for machine in &p.m_time_processor.machines {
        out.push(machine.blocks.len().to_string());
        for b in &machine.blocks {
            out.push(b.move_id.to_string());
            out.push((b.role as u8).to_string());
            out.push((b.move_type as u8).to_string());
            out.push(b.layer_id.to_string());
            out.push(SKIPS.iter().position(|k| *k == b.skippable_type).unwrap().to_string());
        }
    }
    out.join(" ")
}

const SKIPS: [libslic3r::gcode::g_code_processor::SkipType; 4] = [
    libslic3r::gcode::g_code_processor::SkipType::StTimelapse,
    libslic3r::gcode::g_code_processor::SkipType::StHeadWrapDetect,
    libslic3r::gcode::g_code_processor::SkipType::StOther,
    libslic3r::gcode::g_code_processor::SkipType::StNone,
];

fn read_vectors() -> String {
    let path = format!("{}/tests/data/g_code_processor_commands/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(path).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

fn hf(v: f32) -> String {
    format!("{:08x}", v.to_bits())
}

fn flag(b: bool) -> String {
    (b as i32).to_string()
}

#[test]
fn g_code_processor_commands_match_the_pin() {
    let text = read_vectors();
    let mut cases = 0;
    let mut fans = 0;
    let mut tools = 0;
    for line in text.lines() {
        let (input, want) = line.split_once(" -> ").unwrap();
        let t: Vec<&str> = input.split(' ').collect();
        if t[0] == "tool" {
            assert_eq!(tool_case(input), want, "{line}");
            tools += 1;
            continue;
        }
        if t[0] == "fan" {
            let program: Vec<u8> =
                (0..t[1].len()).step_by(2).map(|i| u8::from_str_radix(&t[1][i..i + 2], 16).unwrap()).collect();
            let mut p = GCodeProcessor::new();
            p.process_buffer(std::str::from_utf8(&program).unwrap());
            assert_eq!(format!("{} {}", hf(p.m_fan_speed), hf(p.m_additional_fan_speed)), want, "{line}");
            fans += 1;
            continue;
        }
        assert_eq!(t[0], "case");
        let mut p = GCodeProcessor::new();
        p.enable_stealth_time_estimator(t[1] == "1");
        p.enable_machine_envelope_processing(t[2] == "1");
        p.m_time_processor.extruder_unloaded = t[3] == "1";
        p.m_time_processor.filament_unload_times = f32::from_bits(u32::from_str_radix(t[4], 16).unwrap());
        let program: Vec<u8> = (0..t[5].len()).step_by(2).map(|i| u8::from_str_radix(&t[5][i..i + 2], 16).unwrap()).collect();
        p.process_buffer(std::str::from_utf8(&program).unwrap());
        let mut got = vec![
            flag(p.is_stealth_time_estimator_enabled()),
            flag(p.m_time_processor.machine_envelope_processing_enabled),
            p.m_highest_bed_temp.to_string(),
            flag(p.m_measure_g29_time),
        ];
        got.extend(p.m_origin.iter().map(|&v| format!("{:016x}", v.to_bits())));
        got.push(flag(p.m_time_processor.extruder_unloaded));
        for machine in &p.m_time_processor.machines {
            got.push(machine.m_additional_time_buffer.len().to_string());
            for (role, time) in &machine.m_additional_time_buffer {
                got.push((*role as u8).to_string());
                got.push(hf(*time));
            }
        }
        let want: Vec<&str> = want.split(' ').collect();
        assert_eq!(got, want, "{line}");
        cases += 1;
    }
    assert_eq!((cases, fans, tools), (600, 300, 400));
}
