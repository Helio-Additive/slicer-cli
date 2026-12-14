//! Native parity of the print config definitions' defaults: every option of
//! `DynamicPrintConfig::full_print_config()` with its serialized default, against the pin's
//! (PrintConfig.cpp PrintConfigDef; `tests/data/print_config_defaults/vectors.txt` is the output of
//! `gen.cpp` beside it, which says how it is built). Enum options are written through their
//! definition's key map, as the generator writes them.

use libslic3r::config::{ConfigBase, ConfigOptionResolver, ConfigOptionType};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::collections::BTreeMap;

fn port_defaults() -> BTreeMap<String, String> {
    let config = DynamicPrintConfig::full_print_config();
    let def = config.def().expect("the print config definitions");
    let mut out = BTreeMap::new();
    for key in config.keys() {
        let Some(opt) = config.option(&key) else { continue };
        let value = if matches!(opt.r#type(), ConfigOptionType::CoEnum | ConfigOptionType::CoEnums) {
            match def.get(&key).and_then(|d| d.enum_keys_map) {
                Some(map) => {
                    let values: Vec<i32> = if opt.is_scalar() {
                        vec![opt.get_int().unwrap_or(0)]
                    } else {
                        let any = opt.as_any();
                        any.downcast_ref::<libslic3r::config::ConfigOptionEnumsGeneric>()
                            .map(|o| o.values.clone())
                            .or_else(|| any.downcast_ref::<libslic3r::config::ConfigOptionEnumsGenericNullable>().map(|o| o.values.clone()))
                            .unwrap_or_default()
                    };
                    values
                        .iter()
                        .map(|v| map.iter().find(|(_, x)| **x == *v).map(|(k, _)| k.to_string()).unwrap_or_default())
                        .collect::<Vec<_>>()
                        .join(",")
                }
                None => "?".to_string(),
            }
        } else {
            config.opt_serialize(&key).unwrap_or_else(|_| "<error>".to_string()).replace(['\n', '\t'], " ")
        };
        out.insert(key, value);
    }
    out
}

#[test]
fn print_config_defaults_match_the_pin() {
    let path = format!("{}/tests/data/print_config_defaults/vectors.txt", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let pin: BTreeMap<String, String> = text
        .lines()
        .filter_map(|l| l.split_once('\t'))
        .map(|(k, v)| (k.to_string(), v.to_string()))
        .collect();
    let port = port_defaults();
    let mut bad = Vec::new();
    for (key, value) in &pin {
        match port.get(key) {
            None => bad.push(format!("missing {key} = {value}")),
            Some(v) if v != value => bad.push(format!("{key}: port {v} / pin {value}")),
            _ => {}
        }
    }
    for key in port.keys().filter(|k| !pin.contains_key(*k)) {
        bad.push(format!("port only {key}"));
    }
    for line in &bad {
        println!("{line}");
    }
    println!("{} pin keys, {} port keys, {} differ", pin.len(), port.len(), bad.len());
    assert!(bad.is_empty());
}
