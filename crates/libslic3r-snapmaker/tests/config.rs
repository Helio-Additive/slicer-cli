//! Settings files and the functions over a whole configuration, against the C++ at the pin: `ConfigBase::load_from_json`
//! and `load_from_gcode_file` (Config.cpp), `DynamicPrintConfig::handle_legacy_composite`, `normalize_fdm*`,
//! `set_num_extruders`, `set_num_filaments` and the definitions of the custom G-code's variables (PrintConfig.cpp).
//!
//! `tests/data/config/config.txt.gz` is the output of `gen.cpp` beside it, whose header describes its lines. The Rust
//! has to return the same numbers, messages and key values, and leave the same options with the same text.
//!
//! SNAP_CONFIG_VECTORS names another file to read.

use libslic3r::config::*;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::print_config::{self as snapmaker, slicing_states};
use std::collections::BTreeMap;
use std::io::Read;

fn read_vectors() -> String {
    if let Ok(path) = std::env::var("SNAP_CONFIG_VECTORS") {
        return std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    }
    let path = format!("{}/tests/data/config/config.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

/// gen.cpp `load`
fn load(config: &mut DynamicPrintConfig, path: &str, out: &mut Vec<String>) {
    let mut context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut key_values = BTreeMap::new();
    let mut reason = String::new();
    let ret = config.load_from_json_with_context(path, &mut context, false, &mut key_values, &mut reason);
    out.push(format!("ret {ret} {}", escape_string_cstyle(&reason)));
    out.extend(key_values.iter().map(|(key, value)| format!("key {key} {}", escape_string_cstyle(value))));
    out.extend(context.unrecogized_keys.iter().map(|key| format!("unrecognized {key}")));
}

fn run(what: &[&str], path: &str, config: &mut DynamicPrintConfig, out: &mut Vec<String>) -> CfgResult<()> {
    let number = |i: usize| what[i].parse::<i32>().expect("a number");
    if what[0] == "gcode" {
        return config.load_from_gcode_file(path, ForwardCompatibilitySubstitutionRule::EnableSilent).map(|_| ());
    }
    load(config, path, out);
    match what[0] {
        "load" => Ok(()),
        "normalize_fdm" => snapmaker::normalize_fdm(config, number(1)),
        "normalize_fdm_1" => config.normalize_fdm_1(),
        "normalize_fdm_2" => config.normalize_fdm_2(number(1), number(2), None).map(|keys| {
            out.push(keys.iter().fold("changed".to_string(), |line, key| line + " " + key));
        }),
        "set_num_extruders" => config.set_num_extruders(number(1) as u32),
        "set_num_filaments" => config.set_num_filaments(number(1) as u32),
        other => panic!("{other}"),
    }
}

#[test]
fn custom_gcode_variables_are_the_cpps() {
    libslic3r_snapmaker::install().expect("install");
    let vectors = read_vectors();
    let expected: Vec<&str> = vectors.lines().take_while(|line| !line.starts_with("case ")).collect();
    let mut got = Vec::new();
    for (name, def) in [
        ("read_only_slicing_states", slicing_states::read_only_slicing_states_config_def()),
        ("read_write_slicing_states", slicing_states::read_write_slicing_states_config_def()),
        ("other_slicing_states", slicing_states::other_slicing_states_config_def()),
        ("print_statistics", slicing_states::print_statistics_config_def()),
        ("objects_info", slicing_states::objects_info_config_def()),
        ("dimensions", slicing_states::dimensions_config_def()),
        ("temperatures", slicing_states::temperatures_config_def()),
        ("timestamps", slicing_states::timestamps_config_def()),
        ("other_presets", slicing_states::other_presets_config_def()),
        ("custom_gcode_specific", slicing_states::custom_gcode_specific_config_def()),
    ] {
        for (key, option) in &def.options {
            let (label, tooltip) = (escape_string_cstyle(&option.label), escape_string_cstyle(&option.tooltip));
            got.push(format!("def {name} {key} {} {label} {tooltip}", option.r#type as i32));
        }
    }
    for (option, keys) in slicing_states::custom_gcode_specific_placeholders() {
        got.push(keys.iter().fold(format!("placeholders {option}"), |line, key| line + " " + key));
    }
    assert!(expected.len() > 60, "{} lines", expected.len());
    for (i, line) in expected.iter().enumerate() {
        assert_eq!(got.get(i).map(String::as_str), Some(*line), "line {}", i + 1);
    }
    assert_eq!(got.len(), expected.len());
}

#[test]
fn configurations_like_the_cpp() {
    libslic3r_snapmaker::install().expect("install");
    let vectors = read_vectors();
    let directory = temporary_directory();
    let (mut cases, mut wrong) = (0, 0);
    for case in vectors.split("\ncase ").skip(1) {
        let mut lines = case.lines();
        let what = lines.next().expect("what");
        let mut text = String::new();
        assert!(unescape_string_cstyle(lines.next().expect("in").strip_prefix("in ").expect("in"), &mut text));
        let expected: Vec<&str> = lines.take_while(|line| *line != "end").collect();
        let words: Vec<&str> = what.split(' ').collect();
        let path = directory.join(if words[0] == "gcode" { "case.gcode" } else { "case.json" });
        std::fs::write(&path, &text).expect("write");
        let mut config = DynamicPrintConfig::new();
        let mut got = Vec::new();
        if let Err(e) = run(&words, path.to_str().expect("path"), &mut config, &mut got) {
            got.push(format!("throw {}", escape_string_cstyle(&e.to_string())));
        }
        for key in config.keys() {
            let value = config.opt_serialize(&key).unwrap_or_else(|e| format!("throws {e}"));
            got.push(format!("o {key} {}", escape_string_cstyle(&value)));
        }
        cases += 1;
        if got != expected {
            wrong += 1;
            if wrong <= 12 {
                println!("case {cases} {what}");
                for line in expected.iter().filter(|line| !got.iter().any(|g| g == *line)).take(8) {
                    println!("  C++  {line}");
                }
                for line in got.iter().filter(|line| !expected.contains(&line.as_str())).take(8) {
                    println!("  Rust {line}");
                }
            }
        }
    }
    std::fs::remove_dir_all(&directory).expect("remove");
    assert!(cases > 500, "{cases} cases");
    assert_eq!(wrong, 0, "cases that differ, of {cases}");
}

fn temporary_directory() -> std::path::PathBuf {
    let directory = std::env::temp_dir().join(format!("snapmaker-config-{}", std::process::id()));
    std::fs::create_dir_all(&directory).expect("create");
    directory
}
