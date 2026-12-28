//! Run files: `--config run.json`, one JSON file that sets everything the command line can (not in the C++ programs).
//!
//! ```json
//! {
//!   "$schema": "https://github.com/Helio-Additive/slicer-cli/blob/main/schemas/run-config.bambu.schema.json",
//!   "engine": "bambu",
//!   "inputs": ["part.stl"],
//!   "options": {"config": "settings.json", "slice": 1, "outputdir": "out"},
//!   "settings": {"layer_height": 0.2, "enable_support": true}
//! }
//! ```
//!
//! The file is told from a settings bundle by its `$schema` alone. Its flags and settings go through the functions the words
//! of the command line go through (`cli_command_line::take_official`, `apply_own_flag`) into the same [`CliOptions`], so
//! there is one table and one set of sentences. The schema of every value ([`option_schema`], [`setting_schema`]) comes from
//! that table too, is what `--config-schema` prints ([`schema`]) and is what a value is checked against before it is taken.

use crate::cli_command_line::{
    apply_own_flag, bad_value_sentence, find_own_flag, own_flag_defs, official, refuse, split_option, take_official, takes_value, takes_value_in_every_engine,
    ParseRefusal,
};
use crate::cli_flag_support::{foreign_flag_refusal, official_flag_refusal, setting_flag_refusal};
use crate::cli_options::{CliOptions, ModeArgs};
use crate::engine_choice::{self, EngineChoice, ENGINES};
use libslic3r::cli_config_def::{cli_config_defs, DynamicPrintAndCliConfig};
use libslic3r::config::{ConfigBase, ConfigOption, ConfigOptionDef, ConfigOptionType};
use libslic3r::print_config::config_def::print_config_def;
use serde_json::{json, Map, Value};
use std::collections::BTreeSet;
use std::path::Path;

const SCHEMA_FOLDER: &str = "https://github.com/Helio-Additive/slicer-cli/blob/main/schemas/";

/// The file name of an engine's schema, which marks a run file.
pub fn schema_name(engine: &EngineChoice) -> String {
    format!("run-config.{}.schema.json", engine.name)
}

/// The engine whose run-config schema `$schema` names, as a URL or as a path.
fn engine_of_schema(schema: &str) -> Option<&'static EngineChoice> {
    let name = schema.trim_end_matches('#').rsplit(['/', '\\']).next()?;
    ENGINES.iter().find(|engine| schema_name(engine) == name)
}

/// A JSON value whose objects keep the order of the file: the transforms run in the order they are given.
#[derive(Debug, Clone, PartialEq)]
enum Node {
    Leaf(Value),
    List(Vec<Node>),
    Object(Vec<(String, Node)>),
}

impl<'de> serde::Deserialize<'de> for Node {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Visitor;
        impl<'de> serde::de::Visitor<'de> for Visitor {
            type Value = Node;
            fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                f.write_str("a JSON value")
            }
            fn visit_bool<E>(self, v: bool) -> Result<Node, E> {
                Ok(Node::Leaf(v.into()))
            }
            fn visit_i64<E>(self, v: i64) -> Result<Node, E> {
                Ok(Node::Leaf(v.into()))
            }
            fn visit_u64<E>(self, v: u64) -> Result<Node, E> {
                Ok(Node::Leaf(v.into()))
            }
            fn visit_f64<E>(self, v: f64) -> Result<Node, E> {
                Ok(Node::Leaf(v.into()))
            }
            fn visit_str<E>(self, v: &str) -> Result<Node, E> {
                Ok(Node::Leaf(v.into()))
            }
            fn visit_unit<E>(self) -> Result<Node, E> {
                Ok(Node::Leaf(Value::Null))
            }
            fn visit_seq<A: serde::de::SeqAccess<'de>>(self, mut seq: A) -> Result<Node, A::Error> {
                let mut items = Vec::new();
                while let Some(item) = seq.next_element()? {
                    items.push(item);
                }
                Ok(Node::List(items))
            }
            fn visit_map<A: serde::de::MapAccess<'de>>(self, mut map: A) -> Result<Node, A::Error> {
                let mut entries: Vec<(String, Node)> = Vec::new();
                while let Some((key, value)) = map.next_entry::<String, Node>()? {
                    if entries.iter().any(|(known, _)| *known == key) {
                        return Err(serde::de::Error::custom(format!("the key \"{key}\" is given twice")));
                    }
                    entries.push((key, value));
                }
                Ok(Node::Object(entries))
            }
        }
        deserializer.deserialize_any(Visitor)
    }
}

impl Node {
    fn value(&self) -> Value {
        match self {
            Node::Leaf(value) => value.clone(),
            Node::List(items) => items.iter().map(Node::value).collect(),
            Node::Object(entries) => entries.iter().map(|(key, value)| (key.clone(), value.value())).collect::<Map<_, _>>().into(),
        }
    }
}

/// A run file as it is written, before an engine is known.
struct RunFile {
    /// As the command line names it.
    path: String,
    entries: Vec<(String, Node)>,
    schema_engine: &'static EngineChoice,
}

impl RunFile {
    fn get(&self, key: &str) -> Option<&Node> {
        self.entries.iter().find(|(name, _)| name == key).map(|(_, value)| value)
    }

    /// The place of a value, for a sentence: the file and a JSON pointer.
    fn place(&self, pointer: &str) -> String {
        format!("{}: {pointer}", self.path)
    }

    fn refuse(&self, pointer: &str, sentence: &str) -> ParseRefusal {
        refuse(format!("{sentence} ({})", self.place(pointer)))
    }

    /// The engine the file asks for: `engine`, or the one its schema is of.
    fn engine(&self) -> Result<&'static EngineChoice, ParseRefusal> {
        let Some(asked) = self.get("engine") else { return Ok(self.schema_engine) };
        let Node::Leaf(Value::String(name)) = asked else {
            return Err(self.refuse("/engine", &format!("engine: {} is no engine; name it in quotes, such as \"bambu\"", asked.value())));
        };
        let engine = EngineChoice::named(name).map_err(|sentence| self.refuse("/engine", &format!("engine: {sentence}")))?;
        if engine.name != self.schema_engine.name {
            let sentence = format!("engine: '{name}' is not the engine of the file's $schema, which is {}; make them the same", self.schema_engine.name);
            return Err(self.refuse("/engine", &sentence));
        }
        Ok(engine)
    }

    /// A path of the file: relative ones start at the file's folder.
    fn resolve(&self, path: &str) -> String {
        let folder = Path::new(&self.path).parent().filter(|folder| !folder.as_os_str().is_empty());
        folder.filter(|_| !path.is_empty()).map_or_else(|| path.to_owned(), |folder| folder.join(path).to_string_lossy().into_owned())
    }
}

/// The file `--config` names when it is a run file, `None` for a settings bundle and for a file that is not there.
fn read_run_file(path: &str) -> Result<Option<RunFile>, ParseRefusal> {
    let Ok(bytes) = std::fs::read(path) else { return Ok(None) };
    let text = String::from_utf8_lossy(&bytes);
    let root = match serde_json::from_str::<Node>(text.trim_start_matches('\u{feff}')) {
        Ok(root) => root,
        // A broken file that names the schema of a run file is no settings bundle either.
        Err(e) if text.contains("\"$schema\"") && ENGINES.iter().any(|engine| text.contains(&schema_name(engine))) => {
            return Err(refuse(format!("{path} is a run file and cannot be read as JSON: {e}")));
        }
        Err(_) => return Ok(None),
    };
    let Node::Object(entries) = root else { return Ok(None) };
    let schema = entries.iter().find(|(key, _)| key == "$schema").map(|(_, value)| value);
    let Some(Node::Leaf(Value::String(schema))) = schema else { return Ok(None) };
    let Some(schema_engine) = engine_of_schema(schema) else { return Ok(None) };
    Ok(Some(RunFile { path: path.to_owned(), entries, schema_engine }))
}

/// The run file of a command line. One is all there is: a second `--config` beside it is refused, whatever it names.
/// `has_value` says whether the word after a flag is its value.
fn find_run_file(args: &[String], has_value: &dyn Fn(&str) -> bool) -> Result<Option<RunFile>, ParseRefusal> {
    let mut named = Vec::new();
    let mut words = args.iter();
    while let Some(word) = words.next().filter(|word| *word != "--") {
        let Some((name, inline)) = split_option(word) else { continue };
        let value = if inline.is_none() && has_value(name) { words.next().map(String::as_str) } else { inline };
        if name == "config" {
            named.extend(value);
        }
    }
    let mut found = None;
    for path in &named {
        if let Some(file) = read_run_file(path)? {
            found = Some(file);
        }
    }
    match found {
        Some(file) if named.len() > 1 => Err(refuse(format!(
            "--config names the run file {} and another file; a run file is the only --config of a run. Name a settings bundle in its /options/config",
            file.path
        ))),
        found => Ok(found),
    }
}

/// The engine a command line's run file asks for, for `engine_choice::chosen`: before an engine's table is there.
pub fn engine_of_run_file(args: &[String]) -> Result<Option<&'static EngineChoice>, ParseRefusal> {
    find_run_file(args, &takes_value_in_every_engine)?.map(|file| file.engine()).transpose()
}

/// The name a flag is known by in a run file: the official key, or slicer-cli's own long name with underscores.
fn key_of_flag(name: &str) -> Option<String> {
    let name = match name {
        "v" => "verbose",
        "o" => "output",
        name => name,
    };
    match official(name) {
        Some((key, _)) => Some(key.to_owned()),
        None => find_own_flag(name).map(|flag| flag.name.replace('-', "_")),
    }
}

/// The flags of the command line by their keys.
fn flags_of_words(args: &[String]) -> BTreeSet<String> {
    let mut keys = BTreeSet::new();
    let mut words = args.iter();
    while let Some(word) = words.next().filter(|word| *word != "--") {
        let Some((name, inline)) = split_option(word) else { continue };
        keys.extend(key_of_flag(name));
        if inline.is_none() && takes_value(name) {
            words.next();
        }
    }
    keys
}

/// The run file's flags into `o` and `m`, but for those the command line gives itself; the answer is its model files. Nothing
/// happens without a run file.
pub fn take_run_file(args: &[String], o: &mut CliOptions, m: &mut ModeArgs, order: &mut Vec<String>) -> Result<Vec<String>, ParseRefusal> {
    let Some(file) = find_run_file(args, &takes_value)? else { return Ok(Vec::new()) };
    o.run_file = Some(file.path.clone());
    let mut given = flags_of_words(args);
    // The one --config names this file.
    given.remove("config");
    let section = |key: &str| -> Result<&[(String, Node)], ParseRefusal> {
        match file.get(key) {
            None => Ok(&[]),
            Some(Node::Object(entries)) => Ok(entries),
            Some(other) => Err(file.refuse(&format!("/{key}"), &format!("{key}: {} is no object of names and values", other.value()))),
        }
    };
    let options = section("options")?;
    // What a refusal needs, before any refusal: --slice and --outputdir.
    for (key, value) in options {
        match (key.as_str(), value.value()) {
            ("slice", value) if !given.contains("slice") => {
                o.slice_given = true;
                if let Some(plate) = value.as_i64().and_then(|plate| i32::try_from(plate).ok()) {
                    (o.slice_mode, o.slice_plate) = (true, plate);
                }
            }
            ("outputdir", Value::String(dir)) if !given.contains("outputdir") => o.outputdir = file.resolve(&dir),
            _ => {}
        }
    }
    file.engine()?;
    const SECTIONS: [&str; 5] = ["$schema", "engine", "inputs", "options", "settings"];
    for (key, _) in &file.entries {
        if !SECTIONS.contains(&key.as_str()) {
            let near = nearest(key, SECTIONS.iter().map(|name| (*name).to_owned()));
            let place = if option_schema(key).is_some() {
                "it is an option and goes into /options".to_owned()
            } else if setting_schema(key).is_some() {
                "it is a print setting and goes into /settings".to_owned()
            } else {
                format!("the nearest is '{near}'")
            };
            return Err(file.refuse(&pointer("", key), &format!("'{key}' is not a part of a run file; {place}")));
        }
    }
    let mut inputs = Vec::new();
    if let Some(value) = file.get("inputs") {
        let list = value.value();
        let names = list.as_array().and_then(|names| names.iter().map(|name| name.as_str().filter(|name| !name.is_empty())).collect::<Option<Vec<_>>>());
        let names = names.ok_or_else(|| file.refuse("/inputs", &format!("inputs: {list} is no list of model files")))?;
        inputs = names.into_iter().map(|name| file.resolve(name)).collect();
    }
    let mut taken = Taken { file: &file, o, m, order };
    for (key, value) in options {
        if !given.contains(key) {
            taken.option(key, &value.value())?;
        }
    }
    for (key, value) in section("settings")? {
        if !given.contains(key) {
            taken.setting(key, &value.value())?;
        }
    }
    Ok(inputs)
}

/// `/options/a~1b` (RFC 6901).
fn pointer(section: &str, key: &str) -> String {
    format!("{section}/{}", key.replace('~', "~0").replace('/', "~1"))
}

struct Taken<'a> {
    file: &'a RunFile,
    o: &'a mut CliOptions,
    m: &'a mut ModeArgs,
    order: &'a mut Vec<String>,
}

impl Taken<'_> {
    fn option(&mut self, key: &str, value: &Value) -> Result<(), ParseRefusal> {
        let at = pointer("/options", key);
        let name = key.replace('_', "-");
        let place = |sentence: String| self.file.refuse(&at, &sentence);
        let known = name.len() > 1 && !key.contains('-');
        let own = find_own_flag(&name).filter(|flag| known && official(flag.name).is_none() && key != "input");
        let official_key = official(&name).filter(|(official, _)| *official == key && !is_setting(key));
        let Some(schema) = option_schema(key) else {
            // A flag the program refuses by name says why; any other name is none of its flags.
            let why = if known { official_key.map_or_else(|| foreign_flag_refusal(&name), |(key, _)| official_flag_refusal(key)) } else { String::new() };
            return Err(place(if !why.is_empty() {
                why
            } else if key == "input" {
                "'input' is not an option of a run file: the model files go into /inputs".into()
            } else if is_setting(key) {
                format!("'{key}' is a print setting, not an option: it goes into /settings")
            } else {
                format!("'{key}' is not an option of a run file; the nearest is '{}'", nearest(key, option_keys()))
            }));
        };
        if own.is_some_and(|flag| flag.name == "config") && value.as_str().is_some_and(|path| read_run_file(&self.file.resolve(path)).is_ok_and(|file| file.is_some())) {
            return Err(place(format!("config: {value} is a run file too; name a settings bundle here")));
        }
        self.o.places.insert(key.to_owned(), self.file.place(&at));
        if own.is_none() {
            return self.official(key, &name, value, &schema, &at);
        }
        if !matches(&schema, value) {
            // The command line's own sentence where it has one for the value.
            let (mut scratch, mut mode) = (CliOptions::default(), ModeArgs::default());
            let said = scalar_text(value).filter(|_| schema["type"] != "boolean").and_then(|text| apply_own_flag(&mut scratch, &mut mode, &mut Vec::new(), &name, &text, Some(&text)).err());
            return Err(place(said.map_or_else(|| format!("--{name}: {value} is not a value for this flag; it takes {}", described(&schema)), |refusal| refusal.message)));
        }
        let texts: Vec<String> = match (key, value) {
            ("simplify_objects", Value::Array(ids)) => vec![ids.iter().filter_map(scalar_text).collect::<Vec<_>>().join(",")],
            (_, Value::Array(items)) => items.iter().filter_map(scalar_text).collect(),
            // A switch that is off is one that is not given, but for the one that takes =0.
            (_, Value::Bool(false)) if key != "allow_mix_temp" => return Ok(()),
            (_, value) => scalar_text(value).into_iter().collect(),
        };
        for text in texts {
            let text = if is_path(key) { self.file.resolve(&text) } else { text };
            apply_own_flag(self.o, self.m, &mut Vec::new(), &name, &text, Some(&text)).map_err(|refusal| self.file.refuse(&at, &refusal.message))?;
        }
        self.o.flags.push(name);
        Ok(())
    }

    fn setting(&mut self, key: &str, value: &Value) -> Result<(), ParseRefusal> {
        let at = pointer("/settings", key);
        let Some(schema) = setting_schema(key) else {
            let why = if is_setting(key) { setting_flag_refusal(key) } else { String::new() };
            let app = engine_choice::current().app;
            return Err(self.file.refuse(&at, &if !why.is_empty() {
                why
            } else if option_schema(key).is_some() {
                format!("'{key}' is an option, not a print setting: it goes into /options")
            } else if is_setting(key) {
                format!("'{key}' is a setting the {app} engine keeps off its command line; set it in the presets or the settings bundle")
            } else {
                format!("'{key}' is not a print setting of the {app} engine; the nearest is '{}'", nearest(key, setting_keys()))
            }));
        };
        self.o.places.insert(key.to_owned(), self.file.place(&at));
        self.official(key, &key.replace('_', "-"), value, &schema, &at)
    }

    /// An official flag or a print setting: the words of the command line that say the same.
    fn official(&mut self, key: &str, name: &str, value: &Value, schema: &Value, at: &str) -> Result<(), ParseRefusal> {
        let def = &DynamicPrintAndCliConfig::def().options[key];
        let texts = texts_of(def, value);
        if !matches(schema, value) {
            let text = texts.as_ref().map_or_else(|| value.to_string(), |texts| texts.join(","));
            let mut scratch = CliOptions::default();
            let said = scalar_text(value).and_then(|text| take_official(&mut scratch, &mut Vec::new(), name, &text).err());
            let sentence = match said {
                Some(refusal) => refusal.message,
                None if key == "slice" && value.is_i64() => "--slice expects 0 (every plate) or a plate number".into(),
                None => {
                    let takes = bad_value_sentence(name, def, &text);
                    if value.is_number() && (schema.get("minimum").is_some() || schema.get("exclusiveMinimum").is_some()) {
                        format!("--{name}: {value} is not in the range of this setting; it takes {}", described(schema))
                    } else {
                        takes
                    }
                }
            };
            return Err(self.file.refuse(at, &sentence));
        }
        let texts = texts.expect("the schema takes no value without a text");
        if texts.is_empty() {
            // An empty list is given as one.
            self.order.push(key.to_owned());
            if let Some(rows) = self.o.cli.option_mut(key, true).ok().flatten().and_then(|option| option.as_vector_base_mut()) {
                rows.clear();
            }
        }
        for text in texts {
            let text = if is_path(key) { self.path_text(def, &text) } else { text };
            take_official(self.o, self.order, name, &text).map_err(|refusal| self.file.refuse(at, &refusal.message))?;
        }
        self.o.flags.push(name.to_owned());
        Ok(())
    }

    /// A path of the file as the option reads it: one of a list is quoted.
    fn path_text(&self, def: &ConfigOptionDef, text: &str) -> String {
        if !holds_strings(def) {
            return self.file.resolve(text);
        }
        let mut paths = Vec::new();
        libslic3r::config::unescape_strings_cstyle(text, &mut paths);
        let paths: Vec<String> = paths.iter().map(|path| self.file.resolve(path)).collect();
        libslic3r::config::escape_strings_cstyle(&paths)
    }
}

/// Whether the option is a list of texts. `load_slicedata` is declared one and holds a single text.
fn holds_strings(def: &ConfigOptionDef) -> bool {
    def.r#type == ConfigOptionType::CoStrings && def.default_value.as_ref().is_none_or(|default| default.r#type() == ConfigOptionType::CoStrings)
}

/// The text of a single value, as it is typed on the command line.
fn scalar_text(value: &Value) -> Option<String> {
    match value {
        Value::Null => Some("nil".into()),
        Value::Bool(on) => Some(u8::from(*on).to_string()),
        Value::String(text) => Some(text.clone()),
        // 2.0 is the whole number 2 (JSON Schema's integer).
        Value::Number(number) => Some(match number.as_f64().filter(|v| number.is_f64() && v.fract() == 0. && v.abs() < 9e15) {
            Some(whole) => (whole as i64).to_string(),
            None => number.to_string(),
        }),
        _ => None,
    }
}

/// The values of the flag that say `value`: one for each row of a list. `None` for an object or a list in a list.
fn texts_of(def: &ConfigOptionDef, value: &Value) -> Option<Vec<String>> {
    match value {
        Value::Array(rows) if holds_strings(def) => {
            rows.iter().map(|row| Some(libslic3r::config::escape_strings_cstyle(&[scalar_text(row)?]))).collect()
        }
        Value::Array(rows) => rows.iter().map(scalar_text).collect(),
        value => scalar_text(value).map(|text| vec![text]),
    }
}

fn is_setting(key: &str) -> bool {
    print_config_def().has(key)
}

/// The options whose value is a file or a folder: a relative one starts at the run file's folder. `--export-3mf` names a
/// file inside `--outputdir`.
fn is_path(key: &str) -> bool {
    matches!(
        key,
        "output" | "machine" | "filament" | "process" | "config" | "layout" | "user_presets" | "engine_info" | "load_settings" | "load_filaments"
            | "uptodate_settings" | "uptodate_filaments" | "downward_settings" | "load_assemble_list" | "load_custom_gcodes" | "import_positions"
            | "outputdir" | "datadir" | "export_slicedata" | "load_slicedata" | "export_stls" | "export_settings" | "pipe"
    )
}

/// The known name nearest to a misspelt one: the fewest letters changed, added or left out.
fn nearest(name: &str, known: impl Iterator<Item = String>) -> String {
    let distance = |other: &str| {
        let (a, b): (Vec<char>, Vec<char>) = (name.chars().collect(), other.chars().collect());
        let mut row: Vec<usize> = (0..=b.len()).collect();
        for (i, x) in a.iter().enumerate() {
            let mut last = row[0];
            row[0] = i + 1;
            for (j, y) in b.iter().enumerate() {
                let changed = last + usize::from(x != y);
                last = row[j + 1];
                row[j + 1] = changed.min(last + 1).min(row[j] + 1);
            }
        }
        row[b.len()]
    };
    known.min_by_key(|other| distance(other)).unwrap_or_default()
}

// ── The schema ──────────────────────────────────────────────────────────

const NUMBER: &str = r"[+-]?([0-9]+(\.[0-9]*)?|\.[0-9]+)([eE][+-]?[0-9]+)?";
const WHOLE: &str = r"[+-]?[0-9]{1,9}";

/// The keys `/options` takes: every flag this engine's program does not refuse by name, but for the print settings, the
/// model files and `--engine`, which have their own places.
fn option_keys() -> impl Iterator<Item = String> {
    let defs = cli_config_defs();
    let mut keys: BTreeSet<String> = own_flag_defs().filter(|flag| official(flag.name).is_none()).map(|flag| flag.name.replace('-', "_")).collect();
    for key in ["v", "o", "input"] {
        keys.remove(key);
    }
    keys.extend([&defs.actions, &defs.transforms, &defs.misc].into_iter().flat_map(|def| def.options.keys().cloned()));
    // The pipe is refused by the system the program runs on, not by the engine.
    keys.into_iter().filter(|key| key == "pipe" || official_flag_refusal(key).is_empty())
}

/// The keys `/settings` takes: every print setting that is a flag.
fn setting_keys() -> impl Iterator<Item = String> {
    let is_flag = |key: &String| official(&key.replace('_', "-")).is_some_and(|(of_name, _)| of_name == key) && setting_flag_refusal(key).is_empty();
    print_config_def().options.keys().filter(move |key| is_flag(key)).cloned()
}

/// The schema of one option's value, `None` for a name that is no option of a run file.
fn option_schema(key: &str) -> Option<Value> {
    option_keys().any(|known| known == key).then(|| {
        let name = key.replace('_', "-");
        if let Some((_, def)) = official(&name) {
            return official_option_schema(key, def);
        }
        let flag = find_own_flag(&name).expect("the key is in the table");
        let text = || json!({"type": "string", "minLength": 1});
        match key {
            _ if !flag.takes_value() => json!({"type": "boolean"}),
            "infill" | "perimeters" | "temp" | "bed_temp" | "calib_extruder_id" => whole(None),
            "plate" => whole(Some(0)),
            "simplify_triangles" => whole(Some(1)),
            "nozzle" | "calib_start" | "calib_end" | "calib_step" => json!({"type": "number"}),
            "simplify_ratio" => json!({"type": "number", "exclusiveMinimum": 0, "exclusiveMaximum": 100}),
            "simplify" => json!({"enum": ["extra-high", "high", "medium", "low", "extra-low"]}),
            "calib_mode" => json!({"enum": ["temp_tower", "retraction_tower", "pressure_advance_line", "pressure_advance_pattern", "pressure_advance_tower"]}),
            "simplify_objects" => json!({"type": "array", "minItems": 1, "items": whole(None)}),
            "replace_filament" => json!({"type": "array", "minItems": 1, "items": {"type": "string", "pattern": "^[1-9][0-9]{0,3}:[1-9][0-9]{0,3}$"}}),
            "filament_preset" | "user_presets" => json!({"type": "array", "minItems": 1, "items": text()}),
            _ => text(),
        }
    })
}

fn whole(least: Option<i32>) -> Value {
    json!({"type": "integer", "minimum": least.unwrap_or(i32::MIN), "maximum": i32::MAX})
}

/// An option of the engine's command line: a switch, a number, a text or a list of them.
fn official_option_schema(key: &str, def: &ConfigOptionDef) -> Value {
    use ConfigOptionType::*;
    match def.r#type {
        CoBool => json!({"type": "boolean"}),
        CoInt => whole((key == "slice").then_some(0)),
        CoInts => json!({"type": "array", "minItems": 1, "items": whole(None)}),
        CoFloat => json!({"type": "number"}),
        CoStrings if holds_strings(def) => json!({"type": "array", "minItems": 1, "items": {"type": "string", "minLength": 1}}),
        _ => json!({"type": "string"}),
    }
}

/// The schema of one print setting's value, `None` for a name that is no print setting a flag sets. A value has the form it
/// has in a settings bundle: numbers and switches as such or as text, a list as a list or as the text the flag takes.
fn setting_schema(key: &str) -> Option<Value> {
    use ConfigOptionType::*;
    if !setting_keys().any(|known| known == key) {
        return None;
    }
    let def = &print_config_def().options[key];
    let list = def.r#type as i32 & CoVectorType as i32 != 0;
    let point = format!("{NUMBER}x{NUMBER}");
    // One value: its JSON types, the text it is written as, and what joins several in one text.
    let (types, text, joint) = match def.r#type {
        CoInt | CoInts => (vec!["integer", "string"], WHOLE.to_owned(), ","),
        CoFloat | CoFloats => (vec!["number", "string"], NUMBER.to_owned(), ","),
        CoPercent | CoPercents | CoFloatOrPercent | CoFloatsOrPercents => (vec!["number", "string"], format!("{NUMBER}%?"), ","),
        CoBool | CoBools => (vec!["boolean", "integer", "string"], "[01]".to_owned(), ","),
        CoPoint => (vec!["string"], format!("{NUMBER}[x,]{NUMBER}"), ","),
        CoPoints => (vec!["string"], point, ","),
        CoPointsGroups => (vec!["string"], format!("{point}(,{point})*"), "#"),
        CoIntsGroups => (vec!["string"], format!("{WHOLE}(,{WHOLE})*"), "#"),
        CoEnum | CoEnums => {
            let mut names = def.enum_values.clone();
            names.extend((key == "filament_map_mode").then(|| "Auto For Quality".to_owned()));
            // The engines list a name or two that the flag does not take.
            let flag = key.replace('_', "-");
            names.retain(|name| take_official(&mut CliOptions::default(), &mut Vec::new(), &flag, name).is_ok());
            if !list {
                return Some(json!({"enum": names}));
            }
            let names: Vec<String> = names.iter().map(|name| escaped(name)).collect();
            (vec!["string"], format!("({})", names.join("|")), ",")
        }
        // A quote starts a quoted text in a list of the command line: lists with one are written as lists.
        CoStrings if holds_strings(def) => return Some(json!({"type": ["array", "string"], "items": {"type": "string"}, "pattern": "^[^\"]*$"})),
        _ => return Some(json!({"type": "string"})),
    };
    let (mut types, text) = if def.nullable && list && taken_alone(key, "nil") { ([types, vec!["null"]].concat(), format!("({text}|nil)")) } else { (types, text) };
    let mut one = json!({"type": types, "pattern": format!("^{text}$")});
    match def.r#type {
        CoBool | CoBools => (one["minimum"], one["maximum"]) = (0.into(), 1.into()),
        CoInt | CoInts => {
            let within = |bound: f64| Value::from(bound.clamp(i32::MIN.into(), i32::MAX.into()) as i64);
            (one["minimum"], one["maximum"]) = (within(def.min), within(def.max));
        }
        CoFloat | CoFloats | CoPercent | CoPercents | CoFloatOrPercent => {
            if def.min > -f64::from(f32::MAX) {
                one["minimum"] = def.min.into();
            }
            if def.max < f32::MAX.into() {
                one["maximum"] = def.max.into();
            }
        }
        _ => {}
    }
    // Some settings refuse their own lower bound: a line height or a flow of 0.
    if let Some(least) = one.get("minimum").and_then(|least| scalar_text(least)).filter(|least| !taken_alone(key, least)) {
        let least = one.as_object_mut().and_then(|rules| rules.remove("minimum")).unwrap_or(Value::from(least));
        one["exclusiveMinimum"] = least;
    }
    if !list {
        return Some(one);
    }
    let mut several = one.clone();
    types.retain(|kind| *kind != "null");
    types.insert(0, "array");
    several["type"] = types.into();
    several["pattern"] = format!("^{text}({joint}{text})*$").into();
    several["items"] = one;
    // An empty list is a value of the settings that have none by default.
    if def.default_value.as_ref().and_then(|default| default.as_vector_base()).is_none_or(|rows| !rows.empty()) {
        several["minItems"] = 1.into();
    }
    Some(several)
}

/// Whether the engine takes the value of a setting when nothing else is given.
fn taken_alone(key: &str, text: &str) -> bool {
    let mut scratch = CliOptions::default();
    take_official(&mut scratch, &mut Vec::new(), &key.replace('_', "-"), text).is_ok() && scratch.cli.validate(true).is_ok_and(|findings| !findings.contains_key(key))
}

/// A name in a regular expression.
fn escaped(name: &str) -> String {
    name.chars().flat_map(|c| ".*+?^${}()|[]\\/".contains(c).then_some('\\').into_iter().chain([c])).collect()
}

/// Whether a value is one a schema of this module takes: the keywords the functions above write.
fn matches(schema: &Value, value: &Value) -> bool {
    let is_whole = |number: &serde_json::Number| number.is_i64() || number.is_u64() || number.as_f64().is_some_and(|v| v.fract() == 0.);
    let is_type = |kind: &Value| match (kind.as_str().unwrap_or_default(), value) {
        ("array", Value::Array(_)) | ("string", Value::String(_)) | ("boolean", Value::Bool(_)) | ("null", Value::Null) | ("number", Value::Number(_)) => true,
        ("integer", Value::Number(number)) => is_whole(number),
        _ => false,
    };
    let all = |(keyword, rule): (&String, &Value)| match keyword.as_str() {
        "type" => rule.as_array().map_or_else(|| is_type(rule), |kinds| kinds.iter().any(is_type)),
        "enum" => rule.as_array().is_some_and(|names| names.contains(value)),
        "pattern" => value.as_str().is_none_or(|text| regex::Regex::new(rule.as_str().unwrap_or_default()).is_ok_and(|pattern| pattern.is_match(text))),
        "minLength" => value.as_str().is_none_or(|text| text.chars().count() as u64 >= rule.as_u64().unwrap_or_default()),
        "minItems" => value.as_array().is_none_or(|items| items.len() as u64 >= rule.as_u64().unwrap_or_default()),
        "items" => value.as_array().is_none_or(|items| items.iter().all(|item| matches(rule, item))),
        "minimum" => value.as_f64().is_none_or(|v| v >= rule.as_f64().unwrap_or(f64::MIN)),
        "maximum" => value.as_f64().is_none_or(|v| v <= rule.as_f64().unwrap_or(f64::MAX)),
        "exclusiveMinimum" => value.as_f64().is_none_or(|v| v > rule.as_f64().unwrap_or(f64::MIN)),
        "exclusiveMaximum" => value.as_f64().is_none_or(|v| v < rule.as_f64().unwrap_or(f64::MAX)),
        other => unreachable!("the schemas of the run file have no keyword {other}"),
    };
    schema.as_object().is_some_and(|rules| rules.iter().all(all))
}

/// What a schema takes, in words.
fn described(schema: &Value) -> String {
    if let Some(names) = schema["enum"].as_array() {
        return format!("one of: {}", names.iter().filter_map(Value::as_str).collect::<Vec<_>>().join(", "));
    }
    let kind = schema["type"].as_str().or_else(|| schema["type"].as_array()?.iter().find_map(|kind| kind.as_str().filter(|kind| *kind != "array")));
    let mut text = match kind.unwrap_or_default() {
        "boolean" => "true or false".to_owned(),
        "integer" => "a whole number".to_owned(),
        "number" => "a number".to_owned(),
        "array" => format!("a list; each entry is {}", described(&schema["items"])),
        _ => "a text".to_owned(),
    };
    for (keyword, words) in [("minimum", "from"), ("exclusiveMinimum", "above"), ("maximum", "to"), ("exclusiveMaximum", "below")] {
        let bound = schema.get(keyword).filter(|bound| !matches!(bound.as_i64(), Some(v) if v == i64::from(i32::MIN) || v == i64::from(i32::MAX)));
        if let Some(bound) = bound {
            text += &format!(" {words} {bound}");
        }
    }
    text
}

/// The default of a print setting, in the form a run file has it.
fn default_value(def: &ConfigOptionDef) -> Option<Value> {
    use libslic3r::config::{ConfigOptionFloatOrPercent, FloatOrPercent};
    use ConfigOptionType::*;
    let default = def.default_value.as_deref()?;
    let any = default.as_any();
    let number = |v: f64| if v.is_nan() { Value::Null } else { v.into() };
    let part = |v: f64, percent: bool| if percent { format!("{v}%").into() } else { number(v) };
    if let Some(either) = any.downcast_ref::<ConfigOptionFloatOrPercent>() {
        return Some(part(either.value, either.percent));
    }
    let rows = default.vector_values_any();
    Some(match def.r#type {
        CoBool => (default.serialize().ok()? == "1").into(),
        CoInt => default.get_int().ok()?.into(),
        CoFloat => number(default.get_float().ok()?),
        CoPercent => part(default.get_float().ok()?, true),
        CoFloats => rows?.downcast_ref::<Vec<f64>>()?.iter().map(|v| number(*v)).collect(),
        CoPercents => rows?.downcast_ref::<Vec<f64>>()?.iter().map(|v| if v.is_nan() { Value::Null } else { part(*v, true) }).collect(),
        CoFloatsOrPercents => rows?.downcast_ref::<Vec<FloatOrPercent>>()?.iter().map(|v| if v.value.is_nan() { Value::Null } else { part(v.value, v.percent) }).collect(),
        CoInts | CoBools => {
            let rows = default.as_vector_base()?.vserialize().ok()?;
            let one = |text: &String| match (text.as_str(), def.r#type) {
                ("nil", _) => Some(Value::Null),
                (text, CoBools) => Some((text == "1").into()),
                (text, _) => text.parse::<i32>().ok().map(Value::from),
            };
            rows.iter().map(one).collect::<Option<Vec<_>>>()?.into()
        }
        CoStrings => rows?.downcast_ref::<Vec<String>>()?.clone().into(),
        CoString => any.downcast_ref::<libslic3r::config::ConfigOptionString>()?.value.clone().into(),
        CoEnum if crate::cli_list_settings::default_is_writable(def) => default.serialize().ok()?.into(),
        CoEnums if crate::cli_list_settings::default_is_writable(def) => default.as_vector_base()?.vserialize().ok()?.into(),
        CoPoints | CoPoint => default.serialize().ok()?.into(),
        _ => return None,
    })
}

/// The JSON Schema of this engine's run files, which `--config-schema` prints.
pub fn schema() -> Value {
    let engine = engine_choice::current();
    let mut options = Map::new();
    for key in option_keys() {
        let name = key.replace('_', "-");
        let mut entry = option_schema(&key).expect("the key is one of the options");
        let help = match official(&name) {
            Some((_, def)) => def.tooltip.trim_end().to_owned(),
            None => find_own_flag(&name).map(|flag| flag.help.to_owned()).unwrap_or_default(),
        };
        let path = if is_path(&key) { " A relative path starts at the folder of this file." } else { "" };
        entry["description"] = format!("--{name}: {}{path}", if help.is_empty() || help.ends_with(['.', ')']) { help } else { help + "." }).into();
        options.insert(key, entry);
    }
    let mut settings = Map::new();
    for key in setting_keys() {
        let def = &print_config_def().options[&key];
        let mut entry = setting_schema(&key).expect("the key is one of the settings");
        if let Some(default) = default_value(def).filter(|default| matches(&entry, default)) {
            entry["default"] = default;
        }
        let label = if def.full_label.is_empty() { &def.label } else { &def.full_label };
        for (keyword, text) in [("title", label.clone()), ("description", def.tooltip.clone())] {
            if !text.is_empty() {
                entry[keyword] = text.into();
            }
        }
        settings.insert(key, entry);
    }
    let object = |description: &str, properties: Map<String, Value>| json!({"type": "object", "description": description, "additionalProperties": false, "properties": properties});
    let name = schema_name(engine);
    json!({
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "$id": format!("{SCHEMA_FOLDER}{name}"),
        "title": format!("slicer_cli-rust run file, {} engine", engine.app),
        "description": format!(
            "A whole run of slicer_cli-rust in one file: slicer_cli-rust --config run.json. Written by slicer_cli-rust --engine {} --config-schema from the \
             flags and the settings of the engine; do not edit. A flag of the command line wins over the file. Some rules hold between values \
             or for a number written as text, and a schema cannot say them: the program refuses such a file with the place of the value.",
            engine.name
        ),
        "type": "object",
        "required": ["$schema"],
        "additionalProperties": false,
        "properties": {
            "$schema": {"type": "string", "pattern": format!("(^|[/\\\\]){}#?$", escaped(&name)), "description": "What marks the file as a run file: this schema, by its URL or by a path."},
            "engine": {"enum": [engine.name], "description": "The engine to slice as (--engine); without it the engine of the schema."},
            "inputs": {"type": "array", "items": {"type": "string", "minLength": 1}, "description": "The model files or the project, in the order of the command line. A relative path starts at the folder of this file."},
            "options": object("The flags of the command line that are no print settings, by their long names with underscores. Transforms run in the order they are written here.", options),
            "settings": object("Print settings, by the names --list-settings gives, with the values a settings bundle has. They win over the settings of the project, the presets and the settings bundle, as their flags do.", settings),
        },
    })
}
