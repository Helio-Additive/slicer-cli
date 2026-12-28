//! Run files (`--config run.json`) against the command line that says the same, for one engine per test program: an engine is
//! installed once in a process.
use serde_json::{json, Map, Value};
use slicer_cli_rust::{engine_choice, engine_cli, run_config};
use std::path::Path;

/// Keys whose rules hold between values: what the schema takes for one value alone is refused with a sentence.
fn needs_more_than_itself(message: &str) -> bool {
    ["Params in command line error", "must come in pairs", "two different filament numbers", "the official pipe exists on Linux only"].iter().any(|words| message.contains(words))
}

/// Values a schema takes, a few of each kind it allows.
fn samples(schema: &Value) -> Vec<Value> {
    if let Some(names) = schema["enum"].as_array() {
        return names.clone();
    }
    let kinds: Vec<&str> = match &schema["type"] {
        Value::Array(kinds) => kinds.iter().filter_map(Value::as_str).collect(),
        kind => kind.as_str().into_iter().collect(),
    };
    let pattern = schema["pattern"].as_str().map(|pattern| regex::Regex::new(pattern).unwrap());
    let mut out: Vec<Value> = schema.get("default").cloned().into_iter().collect();
    for kind in kinds {
        let bounds = ["minimum", "maximum"].into_iter().filter_map(|key| schema.get(key).cloned());
        match kind {
            "boolean" => out.extend([json!(true), json!(false)]),
            "null" => out.push(Value::Null),
            "integer" => out.extend(bounds.chain([json!(1), json!(2.0)])),
            "number" => out.extend(bounds.chain([json!(1), json!(0.25), json!(33.125), json!(2.0)])),
            "string" => out.extend(["1", "0", "0.25", "15%", "2,3", "0.4,0.6", "1x2", "1x2,3x4", "1x2,3x4#5x6,7x8", "1,2#3", "nil", "a b", "a;b", "x\\n"].map(Value::from)),
            "array" => {
                let items = samples(&schema["items"]);
                out.extend(items.iter().map(|item| json!([item])));
                out.push(items.iter().take(3).cloned().collect());
                out.push(json!([]));
            }
            other => panic!("{other}"),
        }
    }
    let in_range = |value: &Value| -> bool { pattern.as_ref().is_none_or(|p| value.as_str().is_none_or(|text| p.is_match(text))) };
    let validator = jsonschema::validator_for(schema).unwrap();
    out.retain(|value| in_range(value) && validator.is_valid(value));
    out
}

/// The words of the command line that say the value of the file.
fn words(key: &str, value: &Value, schema: &Value) -> Vec<String> {
    let flag = format!("--{}", key.replace('_', "-"));
    let text = |value: &Value| match value {
        Value::Null => "nil".to_owned(),
        Value::Bool(on) => u8::from(*on).to_string(),
        Value::String(text) => text.clone(),
        value if value.as_f64().is_some_and(|v| v.fract() == 0.) => format!("{:.0}", value.as_f64().unwrap()),
        value => value.to_string(),
    };
    match value {
        Value::Bool(on) if schema["type"] == "boolean" => vec![if *on { flag } else { format!("{flag}=0") }],
        Value::Array(items) if key == "simplify_objects" => vec![format!("{flag}={}", items.iter().map(text).collect::<Vec<_>>().join(","))],
        Value::Array(items) if is_official(key) && items.iter().any(|item| item.as_str().is_some_and(|item| item.contains([';', '\\', ' ']) || item.is_empty())) => {
            items.iter().map(|item| format!("{flag}={}", quoted(&text(item)))).collect()
        }
        Value::Array(items) => items.iter().map(|item| format!("{flag}={}", text(item))).collect(),
        value => vec![format!("{flag}={}", text(value))],
    }
}

fn quoted(text: &str) -> String {
    format!("\"{}\"", text.replace('\\', "\\\\").replace('"', "\\\"").replace('\n', "\\n"))
}

fn run_file(folder: &Path, engine: &str, body: Value) -> String {
    let mut file = json!({"$schema": format!("https://example.com/run-config.{engine}.schema.json")});
    file.as_object_mut().unwrap().extend(body.as_object().unwrap().clone());
    let path = folder.join("run.json");
    std::fs::write(&path, file.to_string()).unwrap();
    path.to_string_lossy().into_owned()
}

fn state(args: &[String]) -> Result<std::collections::BTreeMap<String, String>, String> {
    engine_cli::options_state(args)
}

/// Every option and every setting: the file and the words give the same options, or the same refusal.
pub fn every_value_says_the_same(engine: &str) {
    engine_choice::EngineChoice::named(engine).unwrap().install().unwrap();
    let folder = tempfile::tempdir().unwrap();
    let schema = run_config::schema();
    let whole = jsonschema::draft202012::new(&schema).unwrap();
    let (mut equal, mut refused, mut problems) = (0, 0, Vec::new());
    for section in ["options", "settings"] {
        for (key, entry) in schema["properties"][section]["properties"].as_object().unwrap() {
            for value in samples(entry) {
                let body = json!({section: Map::from_iter([(key.clone(), value.clone())])});
                let path = run_file(folder.path(), engine, body);
                let document: Value = serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
                let mut document = document;
                document["$schema"] = schema["$id"].clone();
                assert!(whole.is_valid(&document), "{key} {value}: not what the schema takes");
                let from_file = state(&["--config".into(), path.clone()]);
                // A switch that is off is not given.
                let own_switch = value == false && section == "options" && !is_official(key) && key != "allow_mix_temp";
                let from_words = state(&if own_switch { Vec::new() } else { words(key, &value, entry) });
                let paths = entry["description"].as_str().is_some_and(|text| text.contains("relative path"));
                match (&from_file, &from_words) {
                    // No words say an empty list.
                    (file, _) if value == json!([]) => {
                        if file.as_ref().is_err_and(|message| !needs_more_than_itself(message)) {
                            problems.push(format!("{key} []: {:?}", file.as_ref().err()));
                        }
                    }
                    (Ok(file), Ok(words)) if paths => {
                        // The file's folder stands before the file's paths.
                        let folder = format!("{}/", folder.path().display());
                        let file: std::collections::BTreeMap<_, _> = file.iter().map(|(name, text)| (name.clone(), text.replace(&folder, ""))).collect();
                        if file == *words { equal += 1 } else { problems.push(format!("{key} {value}: {:?}", difference(&file, words))) }
                    }
                    (Ok(file), Ok(words)) if file == words => equal += 1,
                    (Ok(file), Ok(words)) => problems.push(format!("{key} {value}: {:?}", difference(file, words))),
                    (Err(file), Err(words)) if file.starts_with(words.as_str()) && needs_more_than_itself(words) => {
                        refused += 1;
                        if std::env::var_os("RUN_CONFIG_SAY").is_some() {
                            println!("RULE {key} {value}: {words}");
                        }
                    }
                    (file, words) => problems.push(format!("{key} {value}: file {:?}, words {:?}", file.as_ref().err(), words.as_ref().err())),
                }
            }
        }
    }
    println!("{engine}: {equal} equal, {refused} refused by a rule between values");
    assert!(problems.is_empty(), "{} differ:\n{}", problems.len(), problems[..problems.len().min(40)].join("\n"));
}

fn is_official(key: &str) -> bool {
    libslic3r::cli_config_def::DynamicPrintAndCliConfig::def().has(key)
}

fn difference(a: &std::collections::BTreeMap<String, String>, b: &std::collections::BTreeMap<String, String>) -> Vec<String> {
    a.keys().chain(b.keys()).filter(|key| a.get(*key) != b.get(*key)).take(3).map(|key| format!("{key}: file {:?}, words {:?}", a.get(key), b.get(key))).collect()
}

/// The committed schema is what the program prints.
pub fn the_committed_schema_is_current(engine: &str) {
    engine_choice::EngineChoice::named(engine).unwrap().install().unwrap();
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("schemas/run-config.{engine}.schema.json"));
    let text = libslic3r::app_slice::json_dump_indented(&run_config::schema(), 2) + "\n";
    let committed = std::fs::read_to_string(&path).unwrap_or_default();
    assert!(committed.replace("\r\n", "\n") == text, "run: slicer_cli-rust --engine {engine} --config-schema > schemas/run-config.{engine}.schema.json");
}
