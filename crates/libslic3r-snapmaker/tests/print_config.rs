//! This crate's table of settings against the one Snapmaker Orca's own C++ builds.
//!
//! tests/data/print_config_def.txt.gz is what crates/libslic3r/tests/data/engine_print_config/gen.cpp writes
//! when it is linked with the engine at the pin; its header describes the lines.

use libslic3r::print_config::config_def::print_config_def;
use std::io::Read;

#[path = "../../libslic3r/tests/print_config_def_lines/mod.rs"]
mod print_config_def_lines;
use print_config_def_lines::{compare, def_lines, static_class_lines, Numbers};

#[test]
fn every_option_and_static_class_is_the_cpp_engines() {
    libslic3r_snapmaker::install().expect("install");
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/print_config_def.txt.gz")).expect("the dump");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let lines = |of: &dyn Fn(&str) -> bool| -> Vec<String> { text.lines().filter(|l| of(l)).map(str::to_string).collect() };
    let expected = lines(&|l| !l.starts_with("exact ") && !l.starts_with("static "));
    assert_eq!(expected.iter().filter(|l| l.starts_with("def ")).count(), 699);
    compare("print_config_def", &expected, &def_lines(print_config_def(), &Numbers::bambu()));
    let expected = lines(&|l| l.starts_with("static "));
    assert_eq!(expected.len(), 11);
    compare("static classes", &expected, &static_class_lines());
}

/// `DynamicPrintConfig::validate(bool under_cli)` (PrintConfig.cpp:8107-8435) against the engine's own:
/// tests/data/print_config_validate/vectors.txt is what
/// crates/libslic3r/tests/data/print_config_validate/gen.cpp, linked with the engine at the pin, wrote for
/// scenarios.txt beside it (its log line left out).
#[test]
fn validate_is_the_cpp_engines() {
    use libslic3r::config::{ConfigBase, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
    use libslic3r::print_config::config_def::DynamicPrintConfig;
    libslic3r_snapmaker::install().expect("install");
    let mut got = Vec::new();
    let mut cases = 0;
    let mut under_cli = false;
    let mut config = DynamicPrintConfig::new();
    for line in include_str!("data/print_config_validate/scenarios.txt").lines() {
        if let Some(rest) = line.strip_prefix("CASE ") {
            config = DynamicPrintConfig::new();
            under_cli = rest == "1";
        } else if let Some(rest) = line.strip_prefix("SET ") {
            let (key, value) = rest.split_once('\t').expect("SET <key>\\t<value>");
            let mut ctxt = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable);
            config.set_deserialize(key, value, &mut ctxt, false).unwrap_or_else(|e| panic!("{key}={value}: {e:?}"));
        } else if line == "END" {
            let found = config.validate(under_cli).expect("DynamicPrintConfig::validate");
            got.push(format!("CASE {cases}"));
            got.extend(found.iter().map(|(key, why)| format!("E {key}\t{why}")));
            got.push(format!("N {}", found.len()));
            cases += 1;
        }
    }
    let want: Vec<String> = include_str!("data/print_config_validate/vectors.txt").lines().map(str::to_string).collect();
    compare("validate", &want, &got);
    assert_eq!(cases, 26);
}
