//! Snapmaker Orca's G-code processor (`GCode/GCodeProcessor.cpp`) against G-code the C++ at the pin wrote.
//!
//! A finished G-code holds what the processor put into it: the `M73` lines, the estimated times and the filament used. The
//! replay takes them out, puts the placeholders of `GCode.cpp` back, and the processor has to write the same text again.
//! `tests/data/g_code_processor/cube.gcode.gz` is the cube of 25.6 mm for the Snapmaker U1. `GCODE_REPLAY_FILES`, paths
//! separated by colons, adds files that are not in the repository.
//!
//! `tests/data/g_code_processor/g_code_processor.txt.gz` is the output of `gen.cpp` beside it, which links the pin's
//! GCodeProcessor.cpp and runs it over G-code made for the purpose: every G-code flavor, tool changes with preheating, the
//! silent mode, pauses and color changes, and files read with their own settings. The header of gen.cpp describes its
//! lines. The Rust has to write the same G-code, warnings, statistics and moves, the numbers to the last bit.

use libslic3r::config::{ConfigBase, ConfigOptionBool, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::gcode::g_code_processor::MoveVertex;
use libslic3r::print_config::config_def::{static_print_config_defaults, DynamicPrintConfig};
use libslic3r_snapmaker::gcode::g_code_processor::{reserved_tag, ETags, GCodeProcessor, GCodeProcessorResult};
use std::fmt::Write;
use std::io::Read;

#[path = "pin_vectors/mod.rs"]
mod pin_vectors;

fn read_gz(name: &str) -> String {
    let path = format!("{}/tests/data/g_code_processor/{name}", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

/// The settings of the block at the end of the G-code over the defaults.
fn config_of(gcode: &str) -> DynamicPrintConfig {
    let mut config = DynamicPrintConfig::new();
    config.apply(static_print_config_defaults("FullPrintConfig"), false).expect("the defaults");
    let mut substitutions = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable);
    let block = gcode.lines().skip_while(|line| *line != "; CONFIG_BLOCK_START").skip(1);
    for line in block.take_while(|line| *line != "; CONFIG_BLOCK_END") {
        let (key, value) = line[2..].split_once(" =").expect("a setting");
        // An option the engine writes but does not define, as `load_from_gcode_file` does.
        let _ = config.set_deserialize(key, value.trim(), &mut substitutions, false);
    }
    config
}

/// The comments with the filament used, which `GCode::_do_export` writes before the amounts are known.
const FILAMENT_USED: [&str; 6] = [
    "; filament used [mm] =",
    "; filament used [g] =",
    "; total filament used [g] =",
    "; filament used [cm3] =",
    "; filament cost =",
    "; total filament cost =",
];

/// The G-code as `GCode::_do_export` hands it to the processor.
fn without_the_processors_lines(gcode: &str) -> String {
    let tag = |tag: ETags| format!(";{}\n", reserved_tag(tag, false));
    let mut raw = String::new();
    for line in gcode.split_inclusive('\n') {
        if line.starts_with("M73 P0 R") && !raw.contains(&tag(ETags::FirstLineM73Placeholder)) {
            raw.push_str(&tag(ETags::FirstLineM73Placeholder));
        } else if line == "M73 P100 R0\n" {
            raw.push_str(&tag(ETags::LastLineM73Placeholder));
        } else if line.starts_with("; total layer number: ") {
            raw.push_str(&tag(ETags::TotalLayerNumberPlaceholder));
        } else if line.starts_with("; estimated printing time (normal mode)") {
            raw.push_str(&tag(ETags::EstimatedPrintingTimePlaceholder));
        } else if let Some(tag) = FILAMENT_USED.into_iter().find(|tag| line.starts_with(tag)) {
            raw.push_str(&format!("{tag} 0.00\n"));
        } else if !line.starts_with("M73 P") && !line.starts_with("; estimated first layer printing time") {
            raw.push_str(line);
        }
    }
    raw
}

fn replay(gcode: &str) -> (GCodeProcessor, String) {
    let raw = without_the_processors_lines(gcode);
    assert!(!raw.contains("\nM73") && !raw.contains("estimated printing time"), "the replay would compare the C++ with itself");
    let mut processor = GCodeProcessor::new(false);
    processor.apply_config(&config_of(gcode));
    processor.initialize("replay.gcode");
    processor.process_buffer(&raw);
    let written = processor.finalize(Some(&raw)).expect("the new G-code");
    (processor, written)
}

#[test]
fn writes_the_lines_of_the_cpp_again() {
    libslic3r_snapmaker::install().expect("one engine per process");
    let mut files = vec![("cube".to_string(), read_gz("cube.gcode.gz"))];
    for path in std::env::var("GCODE_REPLAY_FILES").unwrap_or_default().split(':').filter(|path| !path.is_empty()) {
        files.push((path.to_string(), std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{path}: {e}"))));
    }
    let mut failed = 0;
    for (name, gcode) in &files {
        let (_, written) = replay(gcode);
        let (expected, got): (Vec<_>, Vec<_>) = (gcode.lines().collect(), written.lines().collect());
        let first = expected.iter().zip(&got).position(|(a, b)| a != b);
        println!("{name}: {} lines, {} written, first difference {first:?}", expected.len(), got.len());
        if let Some(i) = first {
            println!("  expected {:?}\n  written  {:?}", expected[i], got[i]);
        }
        failed += usize::from(*gcode != written);
    }
    assert_eq!(failed, 0, "of {} files", files.len());
}

/// `ExtrusionEntity::role_to_string` for the role of a move. gen.cpp `write_move` writes the move of an internal bridge as
/// that of a bridge, from the time the Rust move did not tell them apart; the vectors keep that.
fn role_name(role: ExtrusionRole) -> &'static str {
    use ExtrusionRole::*;
    match role {
        None => "Undefined",
        Perimeter => "Inner wall",
        ExternalPerimeter => "Outer wall",
        OverhangPerimeter => "Overhang wall",
        InternalInfill => "Sparse infill",
        SolidInfill => "Internal solid infill",
        TopSolidInfill => "Top surface",
        BottomSurface => "Bottom surface",
        Ironing => "Ironing",
        BridgeInfill => "Bridge",
        InternalBridgeInfill => "Bridge",
        GapFill => "Gap infill",
        Skirt => "Skirt",
        Brim => "Brim",
        SupportMaterial => "Support",
        SupportMaterialInterface => "Support interface",
        SupportTransition => "Support transition",
        WipeTower => "Prime tower",
        Custom => "Custom",
        Mixed => "Multiple",
        other => panic!("{other:?} is no role of this engine"),
    }
}

/// gen.cpp `write_move`
fn write_move(m: &MoveVertex) -> String {
    let mut s = format!(
        "{} {} {} {} {} {}",
        m.gcode_id,
        m.move_type as i32,
        role_name(m.extrusion_role),
        m.extruder_id,
        m.cp_color_id,
        m.move_path_type as i32,
    );
    let [x, y, z] = m.position;
    let [cx, cy, cz] = m.arc_center_position;
    for v in [
        x, y, z, m.delta_extruder, m.feedrate, m.width, m.height, m.mm3_per_mm, m.fan_speed, m.temperature, m.time[0], m.layer_duration, cx,
        cy, cz,
    ] {
        write!(s, " {:08x}", v.to_bits()).unwrap();
    }
    if m.is_arc_move() {
        for p in &m.interpolation_points {
            write!(s, " {:08x}{:08x}{:08x}", p[0].to_bits(), p[1].to_bits(), p[2].to_bits()).unwrap();
        }
    }
    s
}

/// gen.cpp `write_result`, with the moves themselves when `every` is set
fn write_result(res: &GCodeProcessorResult, every: bool) -> String {
    let mut o = String::new();
    let st = &res.print_statistics;
    macro_rules! line { ($($arg:tt)*) => { writeln!(o, $($arg)*).unwrap() } }
    for (m, roles_times) in st.modes.iter().zip(&res.roles_times) {
        line!("s time {:08x} {:08x}", m.time.to_bits(), m.prepare_time.to_bits());
        for (ty, times) in &m.custom_gcode_times {
            line!("s custom {} {:08x} {:08x}", *ty as i32, times.0.to_bits(), times.1.to_bits());
        }
        for (ty, time) in &m.moves_times {
            line!("s move {} {:08x}", *ty as i32, time.to_bits());
        }
        for (role, time) in roles_times {
            line!("s role {} {:08x}", role.to_str(), time.to_bits());
        }
        for time in &m.layers_times {
            line!("s layer {:08x}", time.to_bits());
        }
    }
    for v in &st.volumes_per_color_change {
        line!("s color {:016x}", v.to_bits());
    }
    for (name, volumes) in [
        ("model", &st.model_volumes_per_extruder),
        ("tower", &st.wipe_tower_volumes_per_extruder),
        ("support", &st.support_volumes_per_extruder),
        ("flush", &st.flush_per_filament),
        ("total", &st.total_volumes_per_extruder),
    ] {
        for (id, v) in volumes {
            line!("s {name} {id} {:016x}", v.to_bits());
        }
    }
    for (role, (m, g)) in &res.used_filaments_per_role {
        line!("s used {} {:016x} {:016x}", role.to_str(), m.to_bits(), g.to_bits());
    }
    line!("s changes {}", st.total_filament_changes);
    for i in &res.custom_gcode_per_print_z {
        line!("s item {:016x} {} {} {}|{}", i.print_z.to_bits(), i.gcode_type as i32, i.extruder, i.color, i.extra);
    }
    for (z, (first, last)) in &res.spiral_vase_layers {
        line!("s spiral {:08x} {first} {last}", z.to_bits());
    }
    for w in &res.warnings {
        line!("s slice_warning {} {} {}{}", w.level, w.msg, w.error_code, w.params.iter().map(|p| format!(" {p}")).collect::<String>());
    }
    let sum = res.lines_ends.iter().fold(0u64, |sum, &p| sum.wrapping_mul(1099511628211).wrapping_add(p as u64));
    line!("s lines_ends {} {sum:016x}", res.lines_ends.len());
    line!("s colors{}", res.extruder_colors.iter().map(|c| format!(" {c}")).collect::<String>());
    line!(
        "s result {} {} {} {} {} {:08x}",
        res.filaments_count,
        i32::from(res.backtrace_enabled),
        res.nozzle_hrc,
        res.nozzle_type,
        res.bed_type,
        res.printable_height.to_bits()
    );
    line!("s area{}", res.printable_area.iter().chain(&res.bed_exclude_area).map(|p| format!(" {}x{}", p.0, p.1)).collect::<String>());
    line!("s ids {}|{}|{}", res.settings_ids.print, res.settings_ids.filament.join(";"), res.settings_ids.printer);
    for (i, moves) in res.moves.chunks(64).enumerate() {
        let mut hash = 14695981039346656037u64;
        for (j, m) in moves.iter().enumerate() {
            let s = write_move(m) + "\n";
            if every {
                write!(o, "M {} {s}", i * 64 + j).unwrap();
            }
            hash = s.bytes().fold(hash, |h, c| (h ^ c as u64).wrapping_mul(1099511628211));
        }
        line!("m {} {hash:016x}", moves.len());
    }
    o
}

/// The result of `case` in the form of the vectors, from its line "in" on.
fn run_case(name: &str, file: bool, bbl: bool, settings: &[(&str, &str)], gcode: &str, every: bool) -> String {
    let mut processor = GCodeProcessor::new(bbl);
    let mut o = String::new();
    if file {
        let mut text = format!("; HEADER_BLOCK_START\n; generated by Snapmaker Orca 2.4.1\n; HEADER_BLOCK_END\n{gcode}; CONFIG_BLOCK_START\n");
        let defaults = static_print_config_defaults("FullPrintConfig");
        for key in defaults.keys() {
            use libslic3r::config::{ConfigOptionResolver, ConfigOptionType::*};
            let option = defaults.option(&key).expect("a key of its own");
            if matches!(option.r#type(), CoFloat | CoInt | CoBool) {
                let value = settings.iter().find(|(name, _)| *name == key).map(|(_, value)| value.to_string());
                writeln!(text, "; {key} = {}", value.unwrap_or_else(|| option.serialize().expect("a number"))).unwrap();
            }
        }
        for (key, value) in settings {
            writeln!(text, "; {key} = {value}").unwrap();
        }
        text.push_str("; CONFIG_BLOCK_END\n");
        let path = std::env::temp_dir().join(format!("g_code_processor-{}-{name}.gcode", std::process::id()));
        std::fs::write(&path, text).expect("a temporary file");
        processor.process_file(path.to_str().expect("a path")).expect("the settings of the file");
        std::fs::remove_file(&path).expect("the temporary file");
    } else {
        let mut config = DynamicPrintConfig::new();
        config.apply(static_print_config_defaults("FullPrintConfig"), false).expect("the defaults");
        for (key, value) in settings {
            if *key == "silent_mode" {
                let option = config.option_mut("silent_mode", false).expect("an option").expect("a default");
                option.as_any_mut().downcast_mut::<ConfigOptionBool>().expect("a switch").value = *value == "1";
            } else {
                config.set_deserialize_strict(key, value, false).unwrap_or_else(|e| panic!("{key} = {value}: {e}"));
            }
        }
        let silent = settings.contains(&("silent_mode", "1"))
            && settings.iter().any(|(key, value)| *key == "gcode_flavor" && ["marlin", "marlin2"].contains(value));
        processor.initialize("case.gcode");
        processor.reset();
        processor.apply_config(&config);
        processor.enable_stealth_time_estimator(silent);
        let mut rest = gcode;
        while !rest.is_empty() {
            let end = rest.get(3000..).and_then(|tail| tail.find('\n')).map_or(rest.len(), |pos| 3000 + pos + 1);
            processor.process_buffer(&rest[..end]);
            rest = &rest[end..];
        }
        let written = processor.finalize(Some(gcode)).expect("the new G-code");
        writeln!(o, "out {}", written.matches('\n').count()).unwrap();
        o.push_str(&written);
        // Print keeps one of several equal warnings (PrintBase.hpp `active_step_add_warning`).
        let warnings = &processor.print_warnings;
        for (_, warning) in warnings.iter().enumerate().filter(|(i, warning)| !warnings[..*i].contains(warning)) {
            writeln!(o, "warning {}", warning.replace('\n', "\\n")).unwrap();
        }
    }
    o + &write_result(processor.get_result(), every)
}

/// `G_CODE_PROCESSOR_VECTORS` is a file of vectors to read instead, such as one written with GEN_MOVES=1.
#[test]
fn agrees_with_the_cpp_over_every_flavor() {
    libslic3r_snapmaker::install().expect("one engine per process");
    let vectors = match std::env::var("G_CODE_PROCESSOR_VECTORS") {
        Ok(path) => std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}")),
        Err(_) => pin_vectors::read_pin_vectors("g_code_processor/g_code_processor.txt.gz"),
    };
    let every = vectors.contains("\nM 0 ");
    let mut lines = vectors.split_inclusive('\n').peekable();
    let (mut cases, mut failed) = (0, 0);
    while let Some(head) = lines.next() {
        let (name, mode) = head.trim_end().strip_prefix("case ").and_then(|case| case.split_once(' ')).expect("a case");
        let mut settings = Vec::new();
        while let Some(setting) = lines.next_if(|line| line.starts_with("cfg ")) {
            settings.push(setting[4..].trim_end_matches('\n').split_once(' ').expect("a setting"));
        }
        let bbl = lines.next_if(|line| *line == "bbl\n").is_some();
        let count = lines.next().and_then(|line| line.trim_end().strip_prefix("in ")).expect("the G-code").parse().expect("a count");
        let gcode: String = lines.by_ref().take(count).collect();
        let expected: Vec<&str> = lines.by_ref().take_while(|line| *line != "end\n").collect();

        let got = run_case(name, mode == "file", bbl, &settings, &gcode, every);
        let got: Vec<&str> = got.split_inclusive('\n').collect();
        cases += 1;
        let different = expected.iter().zip(&got).filter(|(a, b)| a != b).count() + expected.len().abs_diff(got.len());
        if different > 0 {
            failed += 1;
            println!("{name}: {different} of {} lines differ", expected.len());
            for (i, (a, b)) in expected.iter().zip(&got).enumerate().filter(|(_, (a, b))| a != b).take(4) {
                print!("  {i}\n    expected {a}    written  {b}");
            }
        }
    }
    assert!(cases > 20, "only {cases} cases");
    assert_eq!(failed, 0, "of {cases} cases");
}
