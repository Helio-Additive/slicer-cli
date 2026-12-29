//! The lines gen.cpp writes for a `PrintConfigDef` (tests/data/print_config/gen.cpp describes them), made
//! from the Rust table. The tests of the engine crates include this file by its path.
#![allow(dead_code)]

use libslic3r::config::*;
use libslic3r::print_config::config_def::{static_print_config_defaults, DynamicPrintConfig, PrintConfigDef};
use std::collections::BTreeMap;

pub fn hex(s: &str) -> String {
    if s.is_empty() {
        return "-".to_string();
    }
    let mut o = String::with_capacity(s.len() * 2);
    for c in s.as_bytes() {
        o.push_str(&format!("{:02x}", c));
    }
    o
}
pub fn unhex(t: &str) -> String {
    if t == "-" {
        return String::new();
    }
    let b: Vec<u8> = (0..t.len() / 2).map(|i| u8::from_str_radix(&t[2 * i..2 * i + 2], 16).expect("hex")).collect();
    String::from_utf8(b).expect("the vectors are UTF-8")
}
pub fn dbl(v: f64) -> String {
    format!("{:016x}", v.to_bits())
}
pub fn b(v: bool) -> String {
    (v as i32).to_string()
}
pub fn push_list(l: &mut Vec<String>, v: &[String]) {
    l.push(v.len().to_string());
    for s in v {
        l.push(hex(s));
    }
}

/// gen.cpp class_name()
pub fn class_name(o: &dyn ConfigOption) -> &'static str {
    let a = o.as_any();
    if a.is::<ConfigOptionEnumsGeneric>() {
        return "EnumsGeneric";
    }
    if a.is::<ConfigOptionEnumsGenericNullable>() {
        return "EnumsGenericNullable";
    }
    if a.is::<ConfigOptionEnumGeneric>() {
        return "EnumGeneric";
    }
    if o.r#type() == ConfigOptionType::CoEnum {
        return "Enum";
    }
    macro_rules! classes {
        ($($t:ty => $n:expr),* $(,)?) => {
            $(if a.is::<$t>() { return $n; })*
        };
    }
    classes! {
        ConfigOptionFloatOrPercent => "FloatOrPercent",
        ConfigOptionPercent => "Percent",
        ConfigOptionFloat => "Float",
        ConfigOptionPercents => "Percents",
        ConfigOptionPercentsNullable => "PercentsNullable",
        ConfigOptionFloats => "Floats",
        ConfigOptionFloatsNullable => "FloatsNullable",
        ConfigOptionInt => "Int",
        ConfigOptionInts => "Ints",
        ConfigOptionIntsNullable => "IntsNullable",
        ConfigOptionString => "String",
        ConfigOptionStrings => "Strings",
        ConfigOptionFloatsOrPercents => "FloatsOrPercents",
        ConfigOptionFloatsOrPercentsNullable => "FloatsOrPercentsNullable",
        ConfigOptionPoint => "Point",
        ConfigOptionPoints => "Points",
        ConfigOptionPoint3 => "Point3",
        ConfigOptionPointsGroups => "PointsGroups",
        ConfigOptionIntsGroups => "IntsGroups",
        ConfigOptionBool => "Bool",
        ConfigOptionBools => "Bools",
        ConfigOptionBoolsNullable => "BoolsNullable",
    }
    "?"
}

/// Compares the lines; prints up to 20 that differ and fails when one does.
pub fn compare(what: &str, expected: &[String], got: &[String]) {
    let mut bad = 0usize;
    for (i, (e, g)) in expected.iter().zip(got.iter()).enumerate() {
        if e != g {
            bad += 1;
            if bad <= 20 {
                eprintln!("{what} line {i}:\n  C++:  {e}\n  Rust: {g}");
            }
        }
    }
    assert_eq!(expected.len(), got.len(), "{what}: number of lines");
    assert_eq!(bad, 0, "{what}: {bad} of {} lines differ", expected.len());
}

/// The enumerators of Config.hpp in the engine's order, whose places are the numbers the C++ writes.
pub struct Numbers {
    pub modes: Vec<ConfigOptionMode>,
    pub gui_types: Vec<GUIType>,
}

impl Numbers {
    /// Config.hpp:204-208 and 2236-2253 of Bambu Studio.
    pub fn bambu() -> Self {
        use {ConfigOptionMode::*, GUIType::*};
        Numbers {
            modes: vec![ComSimple, ComAdvanced, ComDevelop],
            gui_types: vec![Undefined, IEnumOpen, FEnumOpen, Color, SelectOpen, Slider, Legend, OneString, MultiVariant],
        }
    }
}

fn place<T: PartialEq + std::fmt::Debug>(all: &[T], v: &T) -> String {
    all.iter().position(|x| x == v).unwrap_or_else(|| panic!("the engine has no {v:?}")).to_string()
}

pub fn def_lines(d: &PrintConfigDef, numbers: &Numbers) -> Vec<String> {
    let mut out = Vec::new();
    let mut rank: BTreeMap<usize, usize> = BTreeMap::new();
    {
        let mut l = vec!["ordinals".to_string(), d.by_serialization_key_ordinal.len().to_string()];
        for (i, (ordinal, key)) in d.by_serialization_key_ordinal.iter().enumerate() {
            rank.insert(*ordinal, i);
            l.push(hex(key));
        }
        out.push(l.join(" "));
    }
    for (key, def) in &d.options {
        let mut l = vec![
            "def".to_string(),
            hex(key),
            (def.r#type as i32).to_string(),
            b(def.nullable),
            place(&numbers.gui_types, &def.gui_type),
            hex(&def.gui_flags),
            hex(&def.label),
            hex(&def.full_label),
            (def.printer_technology as i32).to_string(),
            hex(&def.category),
            hex(&def.tooltip),
            hex(&def.sidetext),
            hex(&def.cli),
            hex(&def.cli_params),
            hex(&def.ratio_over),
            b(def.multiline),
            b(def.full_width),
            b(def.is_code),
            b(def.readonly),
            def.height.to_string(),
            def.width.to_string(),
            dbl(def.min),
            dbl(def.max),
            dbl(def.max_literal),
            place(&numbers.modes, &def.mode),
        ];
        push_list(&mut l, &def.aliases);
        push_list(&mut l, &def.shortcut);
        push_list(&mut l, &def.enum_values);
        push_list(&mut l, &def.enum_labels);
        match def.enum_keys_map {
            None => l.push("-".to_string()),
            Some(m) => {
                l.push(m.len().to_string());
                for (k, v) in m {
                    l.push(hex(k));
                    l.push(v.to_string());
                }
            }
        }
        l.push(rank[&def.serialization_key_ordinal].to_string());
        match &def.default_value {
            None => l.push("-".to_string()),
            Some(dv) => {
                let cls = class_name(&**dv);
                l.push(cls.to_string());
                l.push((dv.r#type() as i32).to_string());
                l.push(b(dv.nullable()));
                l.push(b(dv.is_nil()));
                if cls == "EnumsGeneric" || cls == "EnumsGenericNullable" {
                    let v = dv.vector_values_any().and_then(|v| v.downcast_ref::<Vec<i32>>()).expect("ints");
                    l.push(v.len().to_string());
                    for x in v {
                        l.push(x.to_string());
                    }
                } else {
                    l.push(hex(&dv.serialize().expect("serialize")));
                }
            }
        }
        if (def.r#type == ConfigOptionType::CoEnum || def.r#type == ConfigOptionType::CoEnums) && def.enum_keys_map.is_none() {
            l.push("-".to_string());
        } else {
            let created = def.create_default_option().expect("create_default_option");
            l.push(class_name(&*created).to_string());
            l.push(hex(&created.serialize().expect("serialize")));
        }
        out.push(l.join(" "));
    }
    for (which, keys) in [
        ("extruder_option_keys", d.extruder_option_keys()),
        ("extruder_retract_keys", d.extruder_retract_keys()),
        ("filament_option_keys", d.filament_option_keys()),
        ("filament_retract_keys", d.filament_retract_keys()),
    ] {
        let mut l = vec!["keys".to_string(), which.to_string()];
        push_list(&mut l, keys);
        out.push(l.join(" "));
    }
    out
}

/// gen.cpp push_config_classes()
pub fn push_config_classes(l: &mut Vec<String>, cfg: &DynamicPrintConfig) {
    let keys = cfg.keys();
    l.push(keys.len().to_string());
    for k in &keys {
        let o = cfg.option(k).unwrap();
        let cls = class_name(o);
        l.push(hex(k));
        l.push(cls.to_string());
        let no_map = match cls {
            "EnumsGeneric" => o.as_any().downcast_ref::<ConfigOptionEnumsGeneric>().unwrap().keys_map.is_none(),
            "EnumsGenericNullable" => o.as_any().downcast_ref::<ConfigOptionEnumsGenericNullable>().unwrap().keys_map.is_none(),
            _ => false,
        };
        if no_map {
            let v = o.vector_values_any().and_then(|v| v.downcast_ref::<Vec<i32>>()).unwrap();
            let mut e = format!("*{}", v.len());
            for x in v {
                e += &format!(",{}", x);
            }
            l.push(e);
        } else {
            match o.serialize() {
                Ok(s) => l.push(hex(&s)),
                Err(e) => l.push(format!("!{}", hex(e.what()))),
            }
        }
    }
}

/// gen.cpp gen_static(), over every static configuration class of the engines.
pub fn static_class_lines() -> Vec<String> {
    static_class_lines_of(&[
        "PrintObjectConfig", "PrintRegionConfig", "MachineEnvelopeConfig", "GCodeConfig", "PrintConfig", "FullPrintConfig",
        "SLAPrintConfig", "SLAPrintObjectConfig", "SLAMaterialConfig", "SLAPrinterConfig", "SLAFullPrintConfig",
    ])
}

/// The same for the classes `names`, for an engine that has one of its own.
pub fn static_class_lines_of(names: &[&str]) -> Vec<String> {
    names.iter()
    .map(|name| {
        let mut l = vec!["static".to_string(), name.to_string()];
        push_config_classes(&mut l, static_print_config_defaults(name));
        l.join(" ")
    })
    .collect()
}
