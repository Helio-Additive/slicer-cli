//! `support_recommended_params` against SupportRecommendedParams.cpp at the pin.
//!
//! `tests/data/support_recommended_params/vectors.txt` and `pin_table.txt` are the output of
//! `gen.cpp` beside them, which compiles the C++ file itself with nlohmann::json and Boost (the
//! header comment there says how, and describes the lines). `vectors.txt` was made from the table
//! under `tests/data/support_recommended_params/resources`, written to go through every branch of
//! the loader and of the lookup; `pin_table.txt` from the table the pin ships.
//!
//! Compared exactly: the loaded table (every key, entry and parameter; doubles by their bits),
//! `support_recommended_material_name`, and `evaluate_support_material_combination`.
//!
//! The pin 7aff212 rewrote the file (a list of entries matched by name, type or property, printer entries over
//! default ones, inherited parameter sets, a lookup over several model materials). `vectors_7aff212.txt` and
//! `pin_table_7aff212.txt` are the output of `gen_7aff212.cpp`, from the table under `resources_7aff212` and from
//! the table that pin ships. The tests named `*_7aff212` compare the functions of that pin whatever the gate
//! `PIN_7AFF212_SUPPORT_RECOMMENDED_PARAMS` says; `loaded_table_of_the_pin` and `evaluate_combination` follow the
//! gate, as the functions they call do.

use std::path::{Path, PathBuf};

use libslic3r::support_recommended_params::*;

const VECTORS: &str = include_str!("data/support_recommended_params/vectors.txt");
const PIN_TABLE: &str = include_str!("data/support_recommended_params/pin_table.txt");
const VECTORS_7AFF212: &str = include_str!("data/support_recommended_params/vectors_7aff212.txt");
const PIN_TABLE_7AFF212: &str = include_str!("data/support_recommended_params/pin_table_7aff212.txt");
const TABLE_FILE: &str = "profiles/BBL/filament/support_recommended_params.json";

/// Whether the shared code follows SupportRecommendedParams.cpp of the pin 7aff212.
fn pin_7aff212() -> bool {
    libslic3r::faithful_gate("PIN_7AFF212_SUPPORT_RECOMMENDED_PARAMS")
}

fn test_resources_7aff212() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/support_recommended_params/resources_7aff212")
}

fn test_resources() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/support_recommended_params/resources")
}

struct Tok<'a>(std::str::SplitWhitespace<'a>);

impl<'a> Tok<'a> {
    fn raw(&mut self) -> &'a str {
        self.0.next().expect("token")
    }
    fn tag(&mut self, tag: &str) {
        assert_eq!(self.raw(), tag);
    }
    fn u(&mut self) -> usize {
        self.raw().parse().expect("unsigned")
    }
    fn i(&mut self) -> i32 {
        self.raw().parse().expect("integer")
    }
    fn b(&mut self) -> bool {
        self.u() != 0
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.raw(), 16).expect("double bits"))
    }
    /// A string written as the hex of its bytes, "-" when empty.
    fn s(&mut self) -> String {
        let hex = self.raw();
        if hex == "-" {
            return String::new();
        }
        let bytes: Vec<u8> =
            (0..hex.len() / 2).map(|i| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).expect("hex")).collect();
        String::from_utf8(bytes).expect("utf-8")
    }
    fn strings(&mut self) -> Vec<String> {
        let n = self.u();
        (0..n).map(|_| self.s()).collect()
    }
}

/// The table as the dump of gen.cpp describes it, with every double as its bits.
fn table_text(table: &SupportRecommendedParamsMap) -> Vec<String> {
    let mut out = vec![format!("KEYS {}", table.len())];
    for (key, entries) in table {
        out.push(format!("KEY {key:?} {}", entries.len()));
        for e in entries {
            let mut line = format!(
                "ENTRY {:?} {:?} {} {:?} {:?} {:?}",
                e.model_material, e.model_material_type, e.priority, e.support_material_type, e.support_material_list, e.printer_models
            );
            for (key, value) in &e.params.params {
                line += &match value {
                    ParamValue::Double(v) => format!(" {key:?}=0:{:x}", v.to_bits()),
                    ParamValue::Bool(v) => format!(" {key:?}=1:{v}"),
                    ParamValue::String(v) => format!(" {key:?}=2:{v:?}"),
                    ParamValue::VecDouble(v) => {
                        format!(" {key:?}=3:{:?}", v.iter().map(|d| format!("{:x}", d.to_bits())).collect::<Vec<_>>())
                    }
                };
            }
            out.push(line);
        }
    }
    out
}

/// Reads the dump of gen.cpp and returns it in the form of `table_text`.
fn read_table(t: &mut Tok) -> (Vec<String>, usize) {
    t.tag("KEYS");
    let keys = t.u();
    let mut out = vec![format!("KEYS {keys}")];
    let mut entries = 0;
    for _ in 0..keys {
        t.tag("KEY");
        let key = t.s();
        let n = t.u();
        out.push(format!("KEY {key:?} {n}"));
        for _ in 0..n {
            t.tag("ENTRY");
            let (model_material, model_material_type, priority, support_material_type) = (t.s(), t.s(), t.i(), t.s());
            let (support_material_list, printer_models) = (t.strings(), t.strings());
            let mut line = format!(
                "ENTRY {model_material:?} {model_material_type:?} {priority} {support_material_type:?} {support_material_list:?} {printer_models:?}"
            );
            for _ in 0..t.u() {
                let key = t.s();
                line += &match t.u() {
                    0 => format!(" {key:?}=0:{:x}", t.d().to_bits()),
                    1 => format!(" {key:?}=1:{}", t.b()),
                    2 => format!(" {key:?}=2:{:?}", t.s()),
                    3 => {
                        let n = t.u();
                        format!(" {key:?}=3:{:?}", (0..n).map(|_| format!("{:x}", t.d().to_bits())).collect::<Vec<_>>())
                    }
                    kind => panic!("kind {kind}"),
                };
            }
            out.push(line);
            entries += 1;
        }
    }
    (out, entries)
}

#[test]
fn loaded_table() {
    let mut t = Tok(VECTORS.split_whitespace());
    let (want, entries) = read_table(&mut t);
    assert_eq!(entries, 34);
    let got = load_support_recommended_params_map(&test_resources().join(TABLE_FILE));
    assert_eq!(table_text(&got), want);
}

#[test]
fn loaded_table_of_the_pin() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../references/BambuStudio/resources").join(TABLE_FILE);
    assert!(
        path.exists(),
        "{} is missing: run `git submodule update --init references/BambuStudio`",
        path.display()
    );
    if pin_7aff212() {
        let mut t = Tok(PIN_TABLE_7AFF212.split_whitespace());
        let want = read_table_7aff212(&mut t);
        assert!(t.0.next().is_none());
        assert_eq!(want.len(), 1 + 18);
        assert_eq!(table_text_7aff212(&load_support_recommended_params_table(&path)), want);
        return;
    }
    let mut t = Tok(PIN_TABLE.split_whitespace());
    let (want, entries) = read_table(&mut t);
    assert!(t.0.next().is_none());
    assert_eq!(entries, 18);
    assert_eq!(table_text(&load_support_recommended_params_map(&path)), want);
}

#[test]
fn files_that_do_not_load() {
    let dir = std::env::temp_dir().join(format!("support_recommended_params_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // No file: SupportRecommendedParams.cpp:44-47.
    assert!(load_support_recommended_params_map(&dir.join("missing.json")).is_empty());
    // A file that does not parse, a document that is not an object, "combinations" that is not an
    // array: SupportRecommendedParams.cpp:59, 158-160.
    for (name, text) in [
        ("broken.json", "{ \"combinations\": [ "),
        ("empty.json", ""),
        ("array.json", "[1, 2]"),
        ("not_array.json", "{ \"combinations\": { \"model_material\": \"PLA\" } }"),
        ("overflow.json", "{ \"combinations\": [], \"x\": 1e999 }"),
    ] {
        let path = dir.join(name);
        std::fs::write(&path, text).unwrap();
        assert!(load_support_recommended_params_map(&path).is_empty(), "{name}");
    }
    // A byte order mark is skipped.
    let path = dir.join("bom.json");
    std::fs::write(
        &path,
        "\u{feff}{ \"combinations\": [ { \"model_material\": \"A\", \"support_material_list\": [\"B\"], \"printer_models\": [\"C\"], \"recommended_params\": { \"k\": 1 } } ] }",
    )
    .unwrap();
    let table = load_support_recommended_params_map(&path);
    assert_eq!(table.len(), 1);
    assert_eq!(table["B|A|C"][0].params.get::<f64>("k"), Some(1.0));
    // get<T>() answers only for the alternative held.
    assert_eq!(table["B|A|C"][0].params.get::<bool>("k"), None);
    assert_eq!(table["B|A|C"][0].params.get::<f64>("missing"), None);
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn material_name() {
    let mut t = Tok(VECTORS.split_whitespace());
    read_table(&mut t);
    t.tag("NAME");
    let n = t.u();
    assert_eq!(n, 300);
    let mut changed = 0;
    for _ in 0..n {
        let name = t.s();
        t.tag("->");
        let want = t.s();
        changed += usize::from(want != name);
        assert_eq!(support_recommended_material_name(name.clone()), want, "{name:?}");
    }
    assert!(changed > 100);
}

#[test]
fn evaluate_combination() {
    if pin_7aff212() {
        // The functions of the pin 7aff212 over the table of the resources directory.
        libslic3r::utils::set_resources_dir(test_resources_7aff212().to_str().unwrap());
        load_support_recommended_params();
        evaluate_cases_7aff212(
            &|support, model, printer| evaluate_support_material_combination(support, model, printer),
            &|support, models, printer, model_index| evaluate_support_material_combination_of_materials(support, models, printer, model_index),
            &|entry| {
                let table = load_support_recommended_params_table(&test_resources_7aff212().join(TABLE_FILE));
                table.iter().position(|e| e == entry).expect("an entry of the table") as i32
            },
        );
        return;
    }
    // The table is loaded once per process, from the resources directory: point it at the test table
    // before the first lookup. No other test of this file reads the resources directory.
    libslic3r::utils::set_resources_dir(test_resources().to_str().unwrap());
    load_support_recommended_params();

    let mut t = Tok(VECTORS.split_whitespace());
    read_table(&mut t);
    t.tag("NAME");
    for _ in 0..t.u() {
        t.s();
        t.tag("->");
        t.s();
    }
    t.tag("EVAL");
    let n = t.u();
    assert_eq!(n, 3000);
    let mut found = std::collections::BTreeSet::new();
    for case in 0..n {
        let mut material =
            |t: &mut Tok| SupportMaterialProperties { name: t.s(), r#type: t.s(), soluble: t.b(), support: t.b() };
        let support = material(&mut t);
        let model = material(&mut t);
        let printer = t.s();
        t.tag("->");
        let got = evaluate_support_material_combination(&support, &model, &printer);
        let id = match got.recommended_params {
            None => -1,
            Some(entry) => entry.params.get::<f64>("id").unwrap_or(-2.0) as i32,
        };
        let rule = match got.built_in_rule {
            BuiltInSupportMaterialRule::None => 0,
            BuiltInSupportMaterialRule::Soluble => 1,
            BuiltInSupportMaterialRule::DedicatedSupport => 2,
            BuiltInSupportMaterialRule::PetgForPla => 3,
            BuiltInSupportMaterialRule::PlaForPetg => 4,
            BuiltInSupportMaterialRule::PlaForTpu => 5,
        };
        assert_eq!(
            (id, rule, got.zero_top, got.zero_bottom),
            (t.i(), t.i(), t.b(), t.b()),
            "case {case}: support {support:?} model {model:?} printer {printer:?}"
        );
        found.insert(id);
    }
    assert!(t.0.next().is_none(), "tokens left over");
    assert!(found.len() >= 15, "entries found: {found:?}");
}

/// The table of the pin 7aff212 as the dump of gen_7aff212.cpp describes it, with every double as its bits.
fn table_text_7aff212(table: &[SupportRecommendedParams]) -> Vec<String> {
    let mut out = vec![format!("ENTRIES {}", table.len())];
    for e in table {
        let mut line = format!(
            "ENTRY {:?} {:?} {} {} {:?} {:?} {:?}",
            e.model_material_type,
            e.support_material_type,
            e.priority,
            e.use_as_support_base,
            e.model_material_list,
            e.support_material_list,
            e.printer_models
        );
        for (key, value) in &e.params.params {
            line += &match value {
                ParamValue::Double(v) => format!(" {key:?}=0:{:x}", v.to_bits()),
                ParamValue::Bool(v) => format!(" {key:?}=1:{v}"),
                ParamValue::String(v) => format!(" {key:?}=2:{v:?}"),
                ParamValue::VecDouble(v) => {
                    format!(" {key:?}=3:{:?}", v.iter().map(|d| format!("{:x}", d.to_bits())).collect::<Vec<_>>())
                }
            };
        }
        out.push(line);
    }
    out
}

/// Reads the dump of gen_7aff212.cpp and returns it in the form of `table_text_7aff212`.
fn read_table_7aff212(t: &mut Tok) -> Vec<String> {
    t.tag("ENTRIES");
    let entries = t.u();
    let mut out = vec![format!("ENTRIES {entries}")];
    for _ in 0..entries {
        t.tag("ENTRY");
        let (model_material_type, support_material_type, priority, use_as_support_base) = (t.s(), t.s(), t.i(), t.b());
        let (model_material_list, support_material_list, printer_models) = (t.strings(), t.strings(), t.strings());
        let mut line = format!(
            "ENTRY {model_material_type:?} {support_material_type:?} {priority} {use_as_support_base} {model_material_list:?} {support_material_list:?} {printer_models:?}"
        );
        for _ in 0..t.u() {
            let key = t.s();
            line += &match t.u() {
                0 => format!(" {key:?}=0:{:x}", t.d().to_bits()),
                1 => format!(" {key:?}=1:{}", t.b()),
                2 => format!(" {key:?}=2:{:?}", t.s()),
                3 => {
                    let n = t.u();
                    format!(" {key:?}=3:{:?}", (0..n).map(|_| format!("{:x}", t.d().to_bits())).collect::<Vec<_>>())
                }
                kind => panic!("kind {kind}"),
            };
        }
        out.push(line);
    }
    out
}

#[test]
fn loaded_table_7aff212() {
    let mut t = Tok(VECTORS_7AFF212.split_whitespace());
    let want = read_table_7aff212(&mut t);
    // Of the 35 items of the test table, 26 are entries: the others have no materials to compare or no parameters.
    assert_eq!(want.len(), 1 + 26);
    let got = load_support_recommended_params_table(&test_resources_7aff212().join(TABLE_FILE));
    assert_eq!(table_text_7aff212(&got), want);
}

#[test]
fn loaded_table_of_the_pin_7aff212() {
    // The table the pin 7aff212 ships, when the checkout has that pin (the gate says so).
    if !pin_7aff212() {
        return;
    }
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../references/BambuStudio/resources").join(TABLE_FILE);
    let mut t = Tok(PIN_TABLE_7AFF212.split_whitespace());
    let want = read_table_7aff212(&mut t);
    assert_eq!(table_text_7aff212(&load_support_recommended_params_table(&path)), want);
}

#[test]
fn files_that_do_not_load_7aff212() {
    let dir = std::env::temp_dir().join(format!("support_recommended_params_7aff212_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // No file: SupportRecommendedParams.cpp 115-118.
    assert!(load_support_recommended_params_table(&dir.join("missing.json")).is_empty());
    // A file that does not parse, a document that is not an object, "combinations" that is not an array:
    // SupportRecommendedParams.cpp 127-128, 134, 174-176.
    for (name, text) in [
        ("broken.json", "{ \"combinations\": [ "),
        ("empty.json", ""),
        ("array.json", "[1, 2]"),
        ("not_array.json", "{ \"combinations\": { \"model_material\": \"PLA\" } }"),
        ("overflow.json", "{ \"combinations\": [], \"x\": 1e999 }"),
    ] {
        let path = dir.join(name);
        std::fs::write(&path, text).unwrap();
        assert!(load_support_recommended_params_table(&path).is_empty(), "{name}");
    }
    // A byte order mark is skipped; "param_sets" that is not an object is no set at all.
    let path = dir.join("bom.json");
    std::fs::write(
        &path,
        "\u{feff}{ \"param_sets\": [], \"combinations\": [ { \"model_material\": \"A\", \"support_material_list\": [\"B\"], \"inherits\": \"x\", \"recommended_params\": { \"k\": 1 } } ] }",
    )
    .unwrap();
    let table = load_support_recommended_params_table(&path);
    assert_eq!(table.len(), 1);
    assert_eq!(table[0].model_material_list, ["A"]);
    assert_eq!(table[0].params.get::<f64>("k"), Some(1.0));
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The EVAL and EVALN cases of vectors_7aff212.txt through the two lookups given; `index_of` says which entry of the
/// test table a result points at.
fn evaluate_cases_7aff212(
    evaluate: &dyn Fn(&SupportMaterialProperties, &SupportMaterialProperties, &str) -> SupportMaterialCombination,
    evaluate_of_materials: &dyn Fn(&SupportMaterialProperties, &[SupportMaterialProperties], &str, Option<&mut usize>) -> SupportMaterialCombination,
    index_of: &dyn Fn(&SupportRecommendedParams) -> i32,
) {
    let mut t = Tok(VECTORS_7AFF212.split_whitespace());
    read_table_7aff212(&mut t);
    let material = |t: &mut Tok| SupportMaterialProperties { name: t.s(), r#type: t.s(), soluble: t.b(), support: t.b() };
    let entry = |c: &SupportMaterialCombination| match c.recommended_params {
        None => -1,
        Some(entry) => index_of(entry),
    };

    t.tag("EVAL");
    let n = t.u();
    assert_eq!(n, 2500);
    let mut found = std::collections::BTreeSet::new();
    for case in 0..n {
        let support = material(&mut t);
        let model = material(&mut t);
        let printer = t.s();
        t.tag("->");
        let got = evaluate(&support, &model, &printer);
        assert_eq!(got.built_in_rule, BuiltInSupportMaterialRule::None);
        assert_eq!(
            (entry(&got), got.zero_top, got.zero_bottom, got.use_as_support_base),
            (t.i(), t.b(), t.b(), t.b()),
            "case {case}: support {support:?} model {model:?} printer {printer:?}"
        );
        found.insert(entry(&got));
    }
    assert!(found.len() >= 20, "entries found: {found:?}");

    t.tag("EVALN");
    let n = t.u();
    assert_eq!(n, 1200);
    let mut indices = std::collections::BTreeSet::new();
    for case in 0..n {
        let support = material(&mut t);
        let count = t.u();
        let models: Vec<SupportMaterialProperties> = (0..count).map(|_| material(&mut t)).collect();
        let printer = t.s();
        t.tag("->");
        // `size_t model_index = size_t(-1)` of the generator, written only when an entry was chosen.
        let mut model_index = usize::MAX;
        let got = evaluate_of_materials(&support, &models, &printer, Some(&mut model_index));
        let model_index = if model_index == usize::MAX { -1 } else { model_index as i32 };
        assert_eq!(
            (entry(&got), got.zero_top, got.zero_bottom, got.use_as_support_base, model_index),
            (t.i(), t.b(), t.b(), t.b(), t.i()),
            "list {case}: support {support:?} models {models:?} printer {printer:?}"
        );
        // Without the index asked for, the same answer.
        assert_eq!(evaluate_of_materials(&support, &models, &printer, None), got);
        indices.insert(model_index);
    }
    assert!(t.0.next().is_none(), "tokens left over");
    assert_eq!(indices.len(), 4, "model indices: {indices:?}");
}

#[test]
fn evaluate_combination_7aff212() {
    // The lookups of the pin 7aff212 over a table that is handed to them, so that the test does not depend on the
    // gate or on the resources directory of the process.
    let table: &'static [SupportRecommendedParams] =
        Box::leak(load_support_recommended_params_table(&test_resources_7aff212().join(TABLE_FILE)).into_boxed_slice());
    evaluate_cases_7aff212(
        &|support, model, printer| evaluate_support_material_combination_in_table(table, support, model, printer),
        &|support, models, printer, model_index| {
            evaluate_support_material_combination_of_materials_in_table(table, support, models, printer, model_index)
        },
        &|entry| table.iter().position(|e| std::ptr::eq(e, entry)).expect("an entry of the table") as i32,
    );
}
