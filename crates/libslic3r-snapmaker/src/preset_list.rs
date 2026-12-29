//! What the lists of presets ask of every preset the engine ships: the printers and processes it suits, its material and
//! its printer model. `PresetCollection` holds the C++ in memory whole; here only these few settings of every file are
//! read, over the parents as the vendor loader lays them, and a preset is loaded whole when it is used.

use crate::preset::{text, Type};
use crate::preset_bundle::read_json;
use libslic3r::config::{unescape_strings_cstyle, ConfigBase, ConfigOptionInt, ConfigOptionResolver, ConfigOptionString};
use libslic3r::placeholder_parser::PlaceholderParser;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::collections::{BTreeSet, HashMap};
use std::path::PathBuf;

/// The settings a list reads.
const KEYS: [&str; 7] = [
    "compatible_printers", "compatible_printers_condition", "compatible_prints", "compatible_prints_condition", "filament_type",
    "printer_model", "nozzle_diameter",
];

/// `PresetBundle::ORCA_FILAMENT_LIBRARY`
pub const ORCA_FILAMENT_LIBRARY: &str = "OrcaFilamentLibrary";

/// One preset of a list.
#[derive(Clone, Default)]
pub struct ListedPreset {
    pub name: String,
    /// The vendor that ships it; empty for a preset of the person's own.
    pub vendor: String,
    /// The logical name: the name up to the '@' (PresetBundle.cpp 8181-8190 of OrcaSlicer, 3651-3665 of Snapmaker Orca).
    pub alias: String,
    pub is_system: bool,
    pub is_compatible: bool,
    pub compatible_printers: Vec<String>,
    pub compatible_printers_condition: String,
    pub compatible_prints: Vec<String>,
    pub compatible_prints_condition: String,
    pub filament_type: String,
    pub printer_model: String,
    pub nozzle_diameter: String,
    /// `Preset::m_excluded_from`
    pub excluded_from: BTreeSet<String>,
}

/// The printer or the process the others have to suit.
#[derive(Clone, Copy)]
pub struct EditedPreset<'a> {
    pub name: &'a str,
    pub is_system: bool,
    pub config: &'a DynamicPrintConfig,
}

/// What a file states of `KEYS` and of its place among the others.
struct Stated {
    inherits: String,
    includes: Vec<String>,
    instantiated: bool,
    values: HashMap<&'static str, Vec<String>>,
}

/// The files of one kind of preset, by vendor and name.
pub struct StatedPresets(HashMap<String, HashMap<String, Stated>>);

fn values(value: &serde_json::Value, list: bool) -> Vec<String> {
    match value {
        serde_json::Value::Array(values) => values.iter().map(|v| v.as_str().map_or_else(|| v.to_string(), str::to_owned)).collect(),
        serde_json::Value::String(text) if list => {
            let mut out = Vec::new();
            unescape_strings_cstyle(text, &mut out);
            out
        }
        value => vec![value.as_str().map_or_else(|| value.to_string(), str::to_owned)],
    }
}

impl StatedPresets {
    /// `files`: the vendor, the name and the file of each preset.
    pub fn read(files: impl Iterator<Item = (String, String, PathBuf)>) -> Self {
        let mut vendors: HashMap<String, HashMap<String, Stated>> = HashMap::new();
        for (vendor, name, path) in files {
            let Some(root) = read_json(&path) else { continue };
            let word = |key: &str| root.get(key).and_then(|value| value.as_str()).unwrap_or_default();
            let stated = Stated {
                inherits: word("inherits").to_owned(),
                includes: root.get("include").map(|includes| values(includes, false)).unwrap_or_default(),
                instantiated: word("instantiation") != "false" || vendor == "Template",
                values: KEYS.iter().filter_map(|&key| Some((key, values(root.get(key)?, !key.ends_with("condition") && key != "printer_model")))).collect(),
            };
            vendors.entry(vendor).or_default().insert(name, stated);
        }
        Self(vendors)
    }

    pub fn instantiated(&self, name: &str) -> bool {
        self.0.values().any(|presets| presets.get(name).is_some_and(|preset| preset.instantiated))
    }

    /// The value of a setting: the file's own, else one an included file states other than the default, else the parent's.
    fn value(&self, vendor: &str, name: &str, key: &str, depth: usize) -> Option<&Vec<String>> {
        // A parent in the vendor's own list, else one of the filament library.
        let preset = self.0.get(vendor)?.get(name).or_else(|| self.0.get(ORCA_FILAMENT_LIBRARY)?.get(name).filter(|_| depth > 0))?;
        if let Some(value) = preset.values.get(key) {
            return Some(value);
        }
        if depth > 32 {
            return None;
        }
        let states = |value: &&Vec<String>| value.iter().any(|value| !value.is_empty()) && !(key == "filament_type" && value[..] == ["PLA"]);
        let included = preset.includes.iter().rev().find_map(|name| self.value(vendor, name, key, depth + 1).filter(states));
        included.or_else(|| (!preset.inherits.is_empty()).then(|| self.value(vendor, &preset.inherits, key, depth + 1)).flatten())
    }

    /// The presets in the order of the collection: by name, and of filaments the generic ones first where the engine sorts
    /// them so. `present_name` follows a printer or process that was renamed to its name now.
    pub fn list(&self, r#type: Type, generic_first: bool, present_name: &dyn Fn(Type, &str) -> String) -> Vec<ListedPreset> {
        let mut list = Vec::new();
        for (vendor, presets) in &self.0 {
            for name in presets.iter().filter(|(_, preset)| preset.instantiated).map(|(name, _)| name) {
                let all = |key: &str| self.value(vendor, name, key, 0).cloned().unwrap_or_default();
                let first = |key: &str| all(key).into_iter().next().unwrap_or_default();
                let present = |of: Type, key: &str| all(key).iter().map(|name| present_name(of, name)).collect();
                list.push(ListedPreset {
                    name: name.clone(),
                    vendor: vendor.clone(),
                    alias: alias_of(name),
                    is_system: true,
                    is_compatible: true,
                    compatible_printers: if r#type == Type::Printer { Vec::new() } else { present(Type::Printer, "compatible_printers") },
                    compatible_printers_condition: first("compatible_printers_condition"),
                    compatible_prints: if r#type == Type::Filament { present(Type::Print, "compatible_prints") } else { Vec::new() },
                    compatible_prints_condition: first("compatible_prints_condition"),
                    filament_type: self.value(vendor, name, "filament_type", 0).and_then(|types| types.first().cloned()).unwrap_or_else(|| "PLA".to_owned()),
                    printer_model: first("printer_model"),
                    nozzle_diameter: first("nozzle_diameter"),
                    excluded_from: BTreeSet::new(),
                });
            }
        }
        sort(&mut list, generic_first && r#type == Type::Filament);
        list
    }
}

/// Preset.hpp `sort_presets`
pub fn sort(list: &mut [ListedPreset], generic_first: bool) {
    list.sort_by(|a, b| (!(generic_first && a.name.starts_with("Generic ")), &a.name).cmp(&(!(generic_first && b.name.starts_with("Generic ")), &b.name)));
}

/// The profile's logical name, derived from the preset's: no shipped preset states an alias.
pub fn alias_of(name: &str) -> String {
    name.split_once('@').map_or(name, |(alias, _)| alias.trim_end()).to_owned()
}

impl ListedPreset {
    /// A preset that is no system one, from its settings.
    pub fn of_config(name: &str, is_system: bool, config: &DynamicPrintConfig) -> Self {
        let strings = |key: &str| {
            let list = config.option(key).and_then(|opt| opt.vector_values_any()?.downcast_ref::<Vec<String>>());
            list.cloned().unwrap_or_default()
        };
        Self {
            name: name.to_owned(),
            alias: name.to_owned(),
            is_system,
            is_compatible: true,
            compatible_printers: strings("compatible_printers"),
            compatible_printers_condition: text(config, "compatible_printers_condition"),
            compatible_prints: strings("compatible_prints"),
            compatible_prints_condition: text(config, "compatible_prints_condition"),
            filament_type: strings("filament_type").into_iter().next().unwrap_or_default(),
            printer_model: text(config, "printer_model"),
            nozzle_diameter: config
                .option("nozzle_diameter")
                .and_then(|opt| opt.as_vector_base()?.vserialize().ok()?.into_iter().next())
                .unwrap_or_default(),
            ..Self::default()
        }
    }
}

/// Preset.cpp `PresetCollection::update_library_profile_excluded_from`: a filament of the library without printers of its own
/// is not offered for a printer that a preset of the same logical name is made for. `library_supersedes`: such a preset of the
/// library itself counts too (OrcaSlicer 4458-4460; Snapmaker Orca passes over the library).
pub fn update_library_profile_excluded_from(list: &mut [ListedPreset], library_supersedes: bool) {
    let mut excluded: HashMap<String, BTreeSet<String>> = HashMap::new();
    for preset in list.iter().filter(|preset| preset.is_system && !preset.compatible_printers.is_empty()) {
        if library_supersedes || preset.vendor != ORCA_FILAMENT_LIBRARY {
            excluded.entry(preset.alias.clone()).or_default().extend(preset.compatible_printers.iter().cloned());
        }
    }
    // Of several library filaments of one logical name the last takes the printers (`excluded_froms[preset.alias]`).
    let mut taken = BTreeSet::new();
    for preset in list.iter_mut().rev().filter(|preset| preset.vendor == ORCA_FILAMENT_LIBRARY && preset.compatible_printers.is_empty()) {
        if taken.insert(preset.alias.clone()) {
            preset.excluded_from = excluded.get(&preset.alias).cloned().unwrap_or_default();
        }
    }
}

/// Preset.cpp `PresetCollection::update_compatible_internal`: marks what suits the printer and, for filaments, the process.
/// `parent_excludes`: a filament of the library is also not for a printer whose parent is one it is excluded from (OrcaSlicer).
pub fn update_compatible(list: &mut [ListedPreset], printer: EditedPreset, print: Option<EditedPreset>, parent_excludes: bool) {
    let parent = text(printer.config, "inherits");
    let mut extra = DynamicPrintConfig::new();
    extra.set_key_value("printer_preset", Box::new(ConfigOptionString::with_value(printer.name.to_owned())));
    if let Some(nozzles) = printer.config.option("nozzle_diameter").and_then(|opt| opt.as_vector_base()) {
        extra.set_key_value("num_extruders", Box::new(ConfigOptionInt::with_value(nozzles.size() as i32)));
    }
    // In case of an error, return "compatible with everything".
    let holds = |condition: &str, config: &DynamicPrintConfig, extra: Option<&DynamicPrintConfig>| {
        PlaceholderParser::evaluate_boolean_expression(condition, &config.base, extra.map(|extra| &extra.base)).unwrap_or(true)
    };
    for preset in list {
        let excluded = preset.excluded_from.contains(printer.name) || (parent_excludes && preset.excluded_from.contains(&parent));
        let suits_printer = if preset.compatible_printers.is_empty() {
            preset.compatible_printers_condition.is_empty() || holds(&preset.compatible_printers_condition, &printer.config, Some(&extra))
        } else {
            printer.name.is_empty() || preset.compatible_printers.iter().any(|name| name == printer.name) || (!printer.is_system && preset.compatible_printers.contains(&parent))
        };
        let suits_print = print.is_none_or(|print| {
            if preset.compatible_prints.is_empty() {
                preset.compatible_prints_condition.is_empty() || holds(&preset.compatible_prints_condition, &print.config, None)
            } else {
                print.name.is_empty() || preset.compatible_prints.iter().any(|name| name == print.name)
            }
        });
        preset.is_compatible = !excluded && suits_printer && suits_print;
    }
}
