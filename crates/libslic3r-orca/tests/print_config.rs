//! This crate's table of settings against the one OrcaSlicer's own C++ builds.
//!
//! tests/data/print_config_def.txt.gz is what crates/libslic3r/tests/data/engine_print_config/gen.cpp writes
//! when it is linked with the engine at the pin; its header describes the lines.

use libslic3r::config::{ConfigOptionMode::*, GUIType::*};
use libslic3r::print_config::config_def::print_config_def;
use std::io::Read;

#[path = "../../libslic3r/tests/print_config_def_lines/mod.rs"]
mod print_config_def_lines;
use print_config_def_lines::{compare, def_lines, static_class_lines_of, Numbers};

#[test]
fn every_option_and_static_class_is_the_cpp_engines() {
    libslic3r_orca::install().expect("install");
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/print_config_def.txt.gz")).expect("the dump");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let lines = |of: &dyn Fn(&str) -> bool| -> Vec<String> { text.lines().filter(|l| of(l)).map(str::to_string).collect() };
    let expected = lines(&|l| !l.starts_with("exact ") && !l.starts_with("static "));
    assert_eq!(expected.iter().filter(|l| l.starts_with("def ")).count(), 925);
    // Config.hpp:221-226 and 2318-2339.
    let numbers = Numbers {
        modes: vec![ComSimple, ComAdvanced, ComExpert, ComDevelop],
        gui_types: vec![
            Undefined, IEnumOpen, FEnumOpen, Color, SelectOpen, Slider, Legend, OneString, PluginPicker, PluginConfig,
            PrinterAgentSelect,
        ],
    };
    compare("print_config_def", &expected, &def_lines(print_config_def(), &numbers));
    let expected = lines(&|l| l.starts_with("static "));
    assert_eq!(expected.len(), 12);
    // PelletConfig: libslic3r/orcaslicer-pellet.
    let classes = [
        "PrintObjectConfig", "PrintRegionConfig", "MachineEnvelopeConfig", "GCodeConfig", "PelletConfig", "PrintConfig", "FullPrintConfig",
        "SLAPrintConfig", "SLAPrintObjectConfig", "SLAMaterialConfig", "SLAPrinterConfig", "SLAFullPrintConfig",
    ];
    compare("static classes", &expected, &static_class_lines_of(&classes));
}
