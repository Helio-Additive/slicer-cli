//! Snapmaker Orca's custom G-code language (`PlaceholderParser.cpp`) against the C++ at the pin.
//!
//! `tests/data/placeholder_parser/placeholder_parser.txt.gz` is the output of `gen.cpp` beside it, which links the
//! pin's PlaceholderParser.cpp; the header of gen.cpp describes its lines. It has two environments, a synthetic
//! configuration with options of every type and the U1's profiles with the variables GCode.cpp sets, and runs
//! templates through `PlaceholderParser::process` and `evaluate_boolean_expression`: the custom G-code of every
//! profile of the engine, templates over the grammar with their errors, and every operator and assignment over a set
//! of operands. The Rust has to give the same text byte for byte, or an exception of the same class with the same
//! `what()`, and leave the same output and global variables.

use libslic3r::config::*;
use libslic3r::placeholder_parser::*;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::collections::BTreeMap;
use std::io::Read;

fn read_vectors() -> String {
    let path = format!("{}/tests/data/placeholder_parser/placeholder_parser.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

fn hex(s: &[u8]) -> String {
    if s.is_empty() {
        return "-".to_string();
    }
    let mut o = String::with_capacity(s.len() * 2);
    for c in s {
        o.push_str(&format!("{:02x}", c));
    }
    o
}

fn unhex(t: &str) -> String {
    if t == "-" {
        return String::new();
    }
    let b: Vec<u8> = (0..t.len() / 2).map(|i| u8::from_str_radix(&t[2 * i..2 * i + 2], 16).expect("hex")).collect();
    String::from_utf8(b).expect("the vectors are UTF-8")
}

/// gen.cpp `make_opt`
fn make_opt(ty: &str) -> Box<dyn ConfigOption> {
    match ty {
        "i" => Box::new(ConfigOptionInt::new()),
        "f" => Box::new(ConfigOptionFloat::new()),
        "s" => Box::new(ConfigOptionString::new()),
        "b" => Box::new(ConfigOptionBool::new()),
        "p" => Box::new(ConfigOptionPercent::new()),
        "fp" => Box::new(ConfigOptionFloatOrPercent::new()),
        "pt" => Box::new(ConfigOptionPoint::new()),
        "is" => Box::new(ConfigOptionInts::new()),
        "isn" => Box::new(ConfigOptionIntsNullable::new()),
        "fs" => Box::new(ConfigOptionFloats::new()),
        "fsn" => Box::new(ConfigOptionFloatsNullable::new()),
        "ss" => Box::new(ConfigOptionStrings::new()),
        "bs" => Box::new(ConfigOptionBools::new()),
        "ps" => Box::new(ConfigOptionPercents::new()),
        "fps" => Box::new(ConfigOptionFloatsOrPercents::new()),
        "pts" => Box::new(ConfigOptionPoints::new()),
        _ => panic!("bad type {ty}"),
    }
}

fn typed_opt(ty: &str, text: &str) -> Box<dyn ConfigOption> {
    let mut opt = make_opt(ty);
    opt.deserialize(text, false).expect("deserialize");
    opt
}

struct Env {
    ext: DynamicPrintConfig,
    ppv: Vec<(String, String, String)>,
    ovr: DynamicConfig,
    out: Vec<(String, String, String)>,
}

fn class_of(e: &PlaceholderParserException) -> &'static str {
    match e {
        PlaceholderParserException::PlaceholderParserError(_) => "PPE",
        PlaceholderParserException::FlowErrorMissingVariable(_) => "FEMV",
        PlaceholderParserException::RuntimeError(_) => "RE",
        PlaceholderParserException::ConfigurationError(_) => "CE",
        PlaceholderParserException::LengthError(_) => "EX",
    }
}

const CLOCK_KEYS: [&str; 7] = ["timestamp", "year", "month", "day", "hour", "minute", "second"];

/// gen.cpp `dump_config`
fn dump_config(name: &str, c: &DynamicConfig) -> String {
    let keys = ConfigBase::keys(c);
    let mut s = format!("api {} {}", name, keys.len());
    for k in &keys {
        let opt = c.option(k).unwrap();
        if CLOCK_KEYS.contains(&k.as_str()) {
            s.push_str(&format!(" {} {} CLOCK", hex(k.as_bytes()), opt.r#type() as i32));
            continue;
        }
        s.push_str(&format!(" {} {} {}", hex(k.as_bytes()), opt.r#type() as i32, hex(opt.serialize().unwrap().as_bytes())));
    }
    s
}

/// gen.cpp `dump_keys`
fn dump_keys(name: &str, keys: &[String]) -> String {
    let mut s = format!("api {} {}", name, keys.len());
    for k in keys {
        s.push_str(&format!(" {}", hex(k.as_bytes())));
    }
    s
}

fn opt_text(o: Option<&dyn ConfigOption>) -> String {
    match o {
        Some(o) => hex(o.serialize().unwrap().as_bytes()),
        None => "null".to_string(),
    }
}

/// gen.cpp `gen_api`
fn gen_api() -> Vec<String> {
    let mut out = Vec::new();
    let mut pp = PlaceholderParser::new(None);
    out.push(dump_config("ctor", pp.config()));
    out.push(format!("api external {}", if pp.external_config().is_none() { 0 } else { 1 }));
    pp.clear_config();
    out.push(dump_config("clear", pp.config()));
    let mut a = DynamicPrintConfig::new();
    a.set_deserialize_strict("layer_height", "0.2", false).unwrap();
    a.set_deserialize_strict("wall_loops", "3", false).unwrap();
    a.set_deserialize_strict("filament_type", "PLA;PETG", false).unwrap();
    a.set_deserialize_strict("nozzle_diameter", "0.4,0.6", false).unwrap();
    out.push(dump_keys("diff1", &pp.config_diff(&a).unwrap()));
    out.push(format!("api apply1 {}", pp.apply_config(&a).unwrap() as i32));
    out.push(dump_config("after_apply1", pp.config()));
    out.push(dump_keys("diff2", &pp.config_diff(&a).unwrap()));
    out.push(format!("api apply2 {}", pp.apply_config(&a).unwrap() as i32));
    let mut b = DynamicPrintConfig::new();
    for k in ConfigBase::keys(&a) {
        b.set_key_value(&k, ConfigOption::clone(a.option(&k).unwrap()));
    }
    b.set_deserialize_strict("layer_height", "0.3", false).unwrap();
    b.set_deserialize_strict("wall_loops", "4", false).unwrap();
    b.set_deserialize_strict("top_shell_layers", "5", false).unwrap();
    out.push(dump_keys("diff3", &pp.config_diff(&b).unwrap()));
    pp.apply_only(&b, &["layer_height".to_string(), "top_shell_layers".to_string()]);
    out.push(dump_config("after_apply_only", pp.config()));
    pp.set("s", "str".to_string());
    pp.set("i", 5i32);
    pp.set("u", 7u32);
    pp.set("bo", true);
    pp.set("d", 2.5f64);
    pp.set("v", vec!["x".to_string(), "y z".to_string()]);
    pp.set("o", Box::new(ConfigOptionPercent::with_value(12.5)) as Box<dyn ConfigOption>);
    out.push(dump_config("after_set", pp.config()));
    let mut c = DynamicPrintConfig::new();
    c.set_deserialize_strict("z_hop", "0.4,0.6", false).unwrap();
    c.set_deserialize_strict("wall_loops", "9", false).unwrap();
    pp.apply_config_move(c);
    out.push(dump_config("after_apply_move", pp.config()));
    out.push(format!("api option_i {}", opt_text(pp.option("i"))));
    out.push(format!("api option_nope {}", opt_text(pp.option("nope"))));
    pp.update_timestamp();
    out.push(dump_config("after_timestamp", pp.config()));
    let ts = pp.config().option("timestamp").and_then(|o| o.as_any().downcast_ref::<ConfigOptionString>()).map(|o| o.value.len());
    out.push(format!("api timestamp_len {}", ts.unwrap_or(0)));
    let mut tc = DynamicConfig::new();
    PlaceholderParser::update_timestamp_of(&mut tc);
    out.push(dump_config("static_timestamp", &tc));
    out.push(format!("api env {}", opt_text(pp.option("SLIC3R_PP_TEST"))));
    let pp2 = PlaceholderParser::new(None);
    out.push(format!("api env2 {}", opt_text(pp2.option("SLIC3R_PP_TEST"))));
    out.push(format!("api env_empty {}", opt_text(pp2.option("SLIC3R_PP_EMPTY"))));
    out
}

fn result_tokens(result: Result<String, PlaceholderParserException>) -> (&'static str, String) {
    match result {
        Ok(text) => ("ok", hex(text.as_bytes())),
        Err(e) => (class_of(&e), hex(e.what().as_bytes())),
    }
}

/// gen.cpp `dump_variables`
fn dump_variables(c: &DynamicConfig) -> String {
    let variables: Vec<String> = ConfigBase::keys(c)
        .iter()
        .map(|k| {
            let opt = c.option(k).unwrap();
            let text = opt.serialize().unwrap_or_else(|e| e.what().to_string());
            format!("{}:{}:{}", hex(k.as_bytes()), opt.r#type() as i32, hex(text.as_bytes()))
        })
        .collect();
    if variables.is_empty() {
        "-".to_string()
    } else {
        variables.join(",")
    }
}

/// A line of the vectors with its text tokens readable.
fn show(line: &str) -> String {
    let t: Vec<&str> = line.split(' ').collect();
    let texts = |list: &str| list.split(',').map(|x| format!("{:?}", unhex(x))).collect::<Vec<_>>().join(", ");
    let variables = |list: &str| {
        list.split(',')
            .filter(|v| *v != "-")
            .map(|v| {
                let p: Vec<&str> = v.split(':').collect();
                format!("{}:{}={}", unhex(p[0]), p[1], unhex(p[2]))
            })
            .collect::<Vec<_>>()
            .join(" ")
    };
    match t[0] {
        "case" => format!("{} {} {} {} | {} | {} {}", t[1], t[2], t[3], t[4], texts(t[5]), t[6], texts(t[7])),
        "seq" => format!("{} {} | {} | {} {} | {} | {}", t[1], t[2], texts(t[3]), t[4], texts(t[5]), variables(t[6]), variables(t[7])),
        _ => line.chars().take(400).collect(),
    }
}

#[test]
fn placeholder_parser_matches_cpp() {
    libslic3r_snapmaker::install();
    // gen.cpp main(): the variables apply_env_variables() and update_user_name() read.
    for (name, _) in std::env::vars_os() {
        if name.to_string_lossy().starts_with("SLIC3R_") {
            std::env::remove_var(name);
        }
    }
    std::env::set_var("SLIC3R_PP_TEST", "  hello world");
    std::env::set_var("SLIC3R_PP_EMPTY", "");
    std::env::set_var("USER", "someone");

    let text = match std::env::var_os("PP_VECTORS") {
        Some(path) => std::fs::read_to_string(path).unwrap(),
        None => read_vectors(),
    };
    let lines: Vec<&str> = text.lines().collect();

    let mut envs: BTreeMap<String, Env> = BTreeMap::new();
    let mut current = String::new();
    for l in &lines {
        let t: Vec<&str> = l.split(' ').collect();
        if t[0] == "env" {
            current = t[1].to_string();
            envs.insert(current.clone(), Env { ext: DynamicPrintConfig::new(), ppv: Vec::new(), ovr: DynamicConfig::new(), out: Vec::new() });
        } else if matches!(t[0], "ext" | "ppv" | "ovr" | "out") {
            let e = envs.get_mut(&current).unwrap();
            match t[0] {
                "ext" => {
                    e.ext.set_deserialize_strict(t[1], &unhex(t[2]), false).unwrap_or_else(|err| panic!("ext {}: {}", t[1], err.what()));
                }
                "ovr" => {
                    e.ovr.set_key_value(t[1], typed_opt(t[2], &unhex(t[3])));
                }
                list => {
                    let entry = (t[1].to_string(), t[2].to_string(), unhex(t[3]));
                    if list == "ppv" { &mut e.ppv } else { &mut e.out }.push(entry);
                }
            }
        }
    }
    let mut parsers: BTreeMap<String, PlaceholderParser> = BTreeMap::new();
    for (name, e) in &envs {
        let mut pp = PlaceholderParser::new(Some(&e.ext.base));
        for (k, ty, text) in &e.ppv {
            pp.set(k, typed_opt(ty, text));
        }
        parsers.insert(name.clone(), pp);
    }

    let mut api = gen_api().into_iter();
    let mut per_kind: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    let mut bad = 0usize;
    for l in &lines {
        let t: Vec<&str> = l.split(' ').collect();
        let got = match t[0] {
            "api" => api.next().unwrap_or_default(),
            "case" => {
                let templ = unhex(t[5]);
                let (e, pp) = (&envs[t[1]], &parsers[t[1]]);
                let extruder: u32 = t[3].parse().unwrap();
                let ovr = (t[4] == "1").then_some(&e.ovr);
                let result = match t[2] {
                    "B" => PlaceholderParser::evaluate_boolean_expression(&templ, &e.ext.base, ovr).map(|b| b.to_string()),
                    "R" => pp.process(&templ, extruder, ovr, Some(&mut ContextData::default())),
                    _ => pp.process(&templ, extruder, ovr, None),
                };
                let (class, text) = result_tokens(result);
                format!("case {} {} {} {} {} {} {}", t[1], t[2], t[3], t[4], t[5], class, text)
            }
            "seq" => {
                let (e, pp) = (&envs[t[1]], &parsers[t[1]]);
                let extruder: u32 = t[2].parse().unwrap();
                let mut outputs = DynamicConfig::new();
                for (k, ty, text) in &e.out {
                    outputs.set_key_value(k, typed_opt(ty, text));
                }
                let mut globals = DynamicConfig::new();
                let mut context = ContextData::default();
                let (mut classes, mut texts) = (Vec::new(), Vec::new());
                for templ in t[3].split(',') {
                    let result =
                        pp.process_outputs(&unhex(templ), extruder, Some(&e.ovr), Some(&mut outputs), Some(&mut globals), Some(&mut context));
                    let (class, text) = result_tokens(result);
                    classes.push(class);
                    texts.push(text);
                }
                let (classes, texts) = (classes.join(","), texts.join(","));
                format!("seq {} {} {} {} {} {} {}", t[1], t[2], t[3], classes, texts, dump_variables(&outputs), dump_variables(&globals))
            }
            _ => continue,
        };
        let kind = per_kind.entry(t[..t.len().min(3)].join(" ").replace(|c: char| c.is_ascii_digit() && t[0] == "api", "")).or_default();
        kind.0 += 1;
        if got != *l {
            kind.1 += 1;
            bad += 1;
            if bad <= 40 {
                eprintln!("C++:  {}\nRust: {}\n", show(l), show(&got));
            }
        }
    }
    let cases: usize = per_kind.values().map(|k| k.0).sum();
    for (k, (n, b)) in per_kind.iter().filter(|(k, v)| !k.starts_with("api") || v.1 > 0) {
        eprintln!("{k}: {n} lines, {b} differ");
    }
    assert!(cases > 30000, "{cases} lines");
    assert_eq!(api.len(), 0, "api lines");
    assert_eq!(bad, 0, "{bad} lines differ");
}
