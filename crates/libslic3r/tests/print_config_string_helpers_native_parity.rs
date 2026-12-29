//! PrintConfig.cpp's anonymous-namespace and file-local helpers against the pin (R1048):
//! SplitStringAndRemoveDuplicateElement (PrintConfig.cpp:27-46), ReplaceString (:48-57), the template
//! trim_option_values (:1494-1505) for Strings, Ints, Floats and Bools, and is_filament_extruder_override_key
//! (:95-99) over every key of print_config_def, enum_names_from_keys_map (:504-515) and
//! assign_printer_technology_to_unknown (:1487-1492), and DynamicPrintConfig::handle_legacy (PrintConfig.hpp:726-727)
//! over every string literal of PrintConfigDef::handle_legacy and every key of the definition.
//!
//! `tests/data/print_config_string_helpers/vectors.txt.gz` is the output of `gen.cpp` beside it (gzip -9n),
//! which compiles the pin's PrintConfig.cpp into itself and links the engine's libslic3r.
use std::io::Read;

use std::collections::BTreeMap;

use libslic3r::config::{t_optiondef_map, ConfigBase, ConfigOptionDef, PrinterTechnology};
use libslic3r::print_config::config_def::{
    assign_printer_technology_to_unknown, is_filament_extruder_override_key, trim_option_values, DynamicPrintConfig,
};
use libslic3r::print_config::{enum_names_from_keys_map, replace_string, split_string_and_remove_duplicate_element};

const TECHNOLOGIES: [PrinterTechnology; 4] =
    [PrinterTechnology::PtFFF, PrinterTechnology::PtSLA, PrinterTechnology::PtUnknown, PrinterTechnology::PtAny];

fn read_vectors() -> String {
    let path = format!("{}/tests/data/print_config_string_helpers/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(path).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

fn unhex(s: &str) -> String {
    if s == "-" {
        return String::new();
    }
    let bytes: Vec<u8> = (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect();
    String::from_utf8(bytes).unwrap()
}

/// `n v1 .. vn` from `t`, each value parsed by `f`.
fn take<'a, T>(t: &mut impl Iterator<Item = &'a str>, f: impl Fn(&str) -> T) -> Vec<T> {
    let n: usize = t.next().unwrap().parse().unwrap();
    (0..n).map(|_| f(t.next().unwrap())).collect()
}

fn check_trim<T: libslic3r::config::ConfigValue + std::fmt::Debug>(
    line: &str,
    t: &mut std::str::SplitWhitespace<'_>,
    f: impl Fn(&str) -> T + Copy,
) {
    let mut values = take(t, f);
    let indices = take(t, |s| s.parse::<i32>().unwrap());
    assert_eq!(t.next(), Some("->"));
    let want = take(t, f);
    trim_option_values(&mut values, &indices);
    assert_eq!(values, want, "{line}");
}

#[test]
fn print_config_string_helpers_match_the_pin() {
    let text = read_vectors();
    let mut counts = [0usize; 7];
    let legacy_config = DynamicPrintConfig::new();
    for line in text.lines() {
        let mut t = line.split_whitespace();
        match t.next().unwrap() {
            "split" => {
                let str = unhex(t.next().unwrap());
                let sep = unhex(t.next().unwrap());
                let want = take(&mut t, unhex);
                let got: Vec<String> = split_string_and_remove_duplicate_element(&str, &sep).into_iter().collect();
                assert_eq!(got, want, "{line}");
                counts[0] += 1;
            }
            "repl" => {
                let mut s = unhex(t.next().unwrap());
                let old_str = unhex(t.next().unwrap());
                let new_str = unhex(t.next().unwrap());
                replace_string(&mut s, &old_str, &new_str);
                assert_eq!(s, unhex(t.next().unwrap()), "{line}");
                counts[1] += 1;
            }
            "trim" => {
                match t.next().unwrap() {
                    "s" => check_trim(line, &mut t, unhex),
                    "i" => check_trim(line, &mut t, |s| s.parse::<i32>().unwrap()),
                    "f" => check_trim(line, &mut t, |s| f64::from_bits(u64::from_str_radix(s, 16).unwrap())),
                    "b" => check_trim(line, &mut t, |s| s.parse::<u8>().unwrap()),
                    other => panic!("trim type {other}"),
                }
                counts[2] += 1;
            }
            "key" => {
                let key = unhex(t.next().unwrap());
                let want = t.next().unwrap() == "1";
                assert_eq!(is_filament_extruder_override_key(&key), want, "{line}");
                counts[3] += 1;
            }
            "enum" => {
                let n: usize = t.next().unwrap().parse().unwrap();
                let keys: BTreeMap<String, i32> =
                    (0..n).map(|_| (unhex(t.next().unwrap()), t.next().unwrap().parse().unwrap())).collect();
                assert_eq!(t.next(), Some("->"));
                let want = take(&mut t, unhex);
                assert_eq!(enum_names_from_keys_map(&keys), want, "{line}");
                counts[4] += 1;
            }
            "tech" => {
                let tech = TECHNOLOGIES[t.next().unwrap().parse::<usize>().unwrap()];
                let n: usize = t.next().unwrap().parse().unwrap();
                let mut options = t_optiondef_map::new();
                for i in 0..n {
                    let mut def = ConfigOptionDef::default();
                    def.printer_technology = TECHNOLOGIES[t.next().unwrap().parse::<usize>().unwrap()];
                    options.insert(format!("o{i}"), def);
                }
                assert_eq!(t.next(), Some("->"));
                assign_printer_technology_to_unknown(&mut options, tech);
                let want: Vec<PrinterTechnology> =
                    t.map(|v| TECHNOLOGIES[v.parse::<usize>().unwrap()]).collect();
                let got: Vec<PrinterTechnology> = options.values().map(|d| d.printer_technology).collect();
                assert_eq!(got, want, "{line}");
                counts[5] += 1;
            }
            "legacy" => {
                let mut key = unhex(t.next().unwrap());
                let mut value = unhex(t.next().unwrap());
                assert_eq!(t.next(), Some("->"));
                legacy_config.handle_legacy(&mut key, &mut value);
                assert_eq!((key, value), (unhex(t.next().unwrap()), unhex(t.next().unwrap())), "{line}");
                counts[6] += 1;
            }
            other => panic!("unknown line kind {other}"),
        }
    }
    assert_eq!(counts, [416, 409, 480, 739, 150, 100, 1531]);
}
