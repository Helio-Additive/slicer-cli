//! Config.hpp / Config.cpp accessors against the pin (tests/data/config_access: gen.cpp runs them on a DynamicPrintConfig
//! and a bare DynamicConfig): ConfigOptionResolver::option, ConfigBase::option_throw and its typed form,
//! DynamicConfig::optptr with and without create (Config.cpp 1693-1714), DynamicConfig::def; the option serialized or
//! the exception's what(); DynamicConfig::opt<T> with create and of a wrong type.

use libslic3r::config::{ConfigBase, ConfigOption, ConfigOptionFloat, ConfigOptionInt, ConfigOptionResolver, ConfigOptionResolverTyped, DynamicConfig};
use libslic3r::print_config::config_def::DynamicPrintConfig;

#[test]
fn config_accessors_match_the_pin() {
    let want: Vec<String> = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/config_access/vectors.txt"))
        .expect("vectors")
        .lines()
        .map(str::to_owned)
        .collect();
    let mut cfg = DynamicPrintConfig::new();
    cfg.set_deserialize_strict("layer_height", "0.2", false).unwrap();
    cfg.set_deserialize_strict("wall_loops", "3", false).unwrap();
    let mut got = Vec::new();
    for key in ["layer_height", "wall_loops", "no_such_key", "sparse_infill_density"] {
        let opt = ConfigOptionResolver::option(&cfg, key);
        got.push(format!("option {} {}", key, opt.map_or("-".to_owned(), |o| o.serialize().unwrap())));
    }
    for key in ["layer_height", "no_such_key", "sparse_infill_density"] {
        match cfg.option_throw(key) {
            Ok(opt) => got.push(format!("option_throw {} {}", key, opt.serialize().unwrap())),
            Err(e) => got.push(format!("option_throw {} ! {}", key, e.what())),
        }
    }
    match cfg.option_throw_typed::<ConfigOptionFloat>("layer_height") {
        Ok(o) => got.push(format!("option_throw_float layer_height {}", o.serialize().unwrap())),
        Err(e) => got.push(format!("option_throw_float layer_height ! {}", e.what())),
    }
    match cfg.option_throw_typed::<ConfigOptionInt>("layer_height") {
        Ok(o) => got.push(format!("option_throw_int layer_height {}", o.serialize().unwrap())),
        Err(e) => got.push(format!("option_throw_int layer_height ! {}", e.what())),
    }
    for key in ["top_shell_layers", "no_such_key", "wall_loops"] {
        let opt = cfg.optptr_mut(key, true).unwrap();
        got.push(format!("optptr_create {} {}", key, opt.map_or("-".to_owned(), |o| o.serialize().unwrap())));
    }
    got.push(format!("keys {}", cfg.keys().len()));
    let def_print = cfg.def().is_some_and(|d| std::ptr::eq(d, &libslic3r::print_config::config_def::print_config_def().base));
    got.push(format!("def_print {}", def_print as i32));
    let mut bare = DynamicConfig::new();
    got.push(format!("def_bare {}", bare.def().is_none() as i32));
    got.push(format!("optptr_bare_nocreate {}", if bare.optptr_mut("layer_height", false).unwrap().is_some() { "found" } else { "-" }));
    match bare.optptr_mut("layer_height", true) {
        Ok(_) => got.push("optptr_bare_create ok".to_owned()),
        Err(e) => got.push(format!("optptr_bare_create ! {}", e.what())),
    }
    for key in ["wall_loops", "no_such_key", "brim_width"] {
        match cfg.option_throw_mut(key, true) {
            Ok(opt) => got.push(format!("option_throw_create {} {}", key, opt.serialize().unwrap())),
            Err(e) => got.push(format!("option_throw_create {} ! {}", key, e.what())),
        }
    }
    match cfg.option_throw_mut("skirt_loops", false) {
        Ok(opt) => got.push(format!("option_throw_nocreate skirt_loops {}", opt.serialize().unwrap())),
        Err(e) => got.push(format!("option_throw_nocreate skirt_loops ! {}", e.what())),
    }
    let bottom = cfg.opt_mut::<ConfigOptionInt>("bottom_shell_layers", true).unwrap();
    got.push(format!("opt_create bottom_shell_layers {}", bottom.map_or("-".to_owned(), |o| o.serialize().unwrap())));
    got.push(format!("opt_wrong_type {}", if cfg.opt::<ConfigOptionInt>("layer_height").is_some() { "found" } else { "-" }));
    assert_eq!(got, want);
}
