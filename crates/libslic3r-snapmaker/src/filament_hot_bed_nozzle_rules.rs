//! FilamentHotBedNozzleRules.cpp: which filaments suit a plate and a nozzle, from the profiles' filament_hot_bed_nozzles.json.

use crate::config_access::ConfigAccess;
use crate::print_config::enums::{BedType, NozzleType};
use libslic3r::config::{ConfigOptionResolver, ConfigOptionStrings};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use serde_json::Value;
use std::collections::{HashMap, HashSet};
use std::path::Path;

/// FilamentHotBedNozzleRules.hpp:17-22 `struct NozzleFilamentRuleMismatch`, of a filament that has one.
#[derive(Debug, PartialEq)]
pub struct NozzleFilamentRuleMismatch {
    /// The number without "mm"
    pub nozzle_diameter_mm: String,
    pub nozzle_type_key: &'static str,
    pub filament_preset_name: String,
}

/// What `Print::filament_rule_mismatch_flags` (Print.cpp:1014-1032) finds.
#[derive(Debug, Default, PartialEq)]
pub struct FilamentRuleMismatch {
    pub nozzle: Option<NozzleFilamentRuleMismatch>,
    pub graphic_effect_plate: bool,
    pub pei_not_pla: bool,
    pub pei_tpu: bool,
}

/// `struct NozzleForbiddenBand`. Its forbidden filaments are read by nothing (`is_nozzle_filament_forbidden` says no to all).
#[derive(Default)]
struct NozzleBand {
    applies_to_all_nozzle_types: bool,
    nozzle_types: HashSet<String>,
    forbidden: HashSet<String>,
    warning: HashSet<String>,
}

#[derive(Default)]
pub struct FilamentHotBedNozzleRules {
    bed_support: HashMap<String, HashSet<String>>,
    bed_warning: HashMap<String, HashSet<String>>,
    nozzle_bands: HashMap<String, Vec<NozzleBand>>,
}

const BED_KEY_PEI: &str = "btPEI";
const BED_KEY_GESP: &str = "btGESP";

/// PrintConfig.hpp:309-314 `NozzleTypeEumnToStr`
fn nozzle_type_key(nozzle_type: i32) -> &'static str {
    const NAMES: [(NozzleType, &str); 4] = [
        (NozzleType::NtUndefine, "undefine"),
        (NozzleType::NtHardenedSteel, "hardened_steel"),
        (NozzleType::NtStainlessSteel, "stainless_steel"),
        (NozzleType::NtBrass, "brass"),
    ];
    NAMES.iter().find(|(kind, _)| *kind as i32 == nozzle_type).map_or("undefine", |(_, name)| name)
}

fn is_typed_nozzle_map_key(key: &str) -> bool {
    ["all", "undefine", "hardened_steel", "stainless_steel", "brass"].contains(&key)
}

/// `boost::trim_copy`, the white space of the C locale
fn trim(text: &str) -> &str {
    text.trim_matches(|c: char| matches!(c, ' ' | '\t'..='\r'))
}

fn contains_token_ci(text: &str, token: &str) -> bool {
    !token.is_empty() && text.to_ascii_uppercase().contains(&token.to_ascii_uppercase())
}

fn match_any_rule_token_ci(tokens: Option<&HashSet<String>>, value: &str) -> bool {
    tokens.is_some_and(|tokens| tokens.iter().any(|token| contains_token_ci(value, token)))
}

/// The base name of a preset: what stands before " @Vendor / machine".
fn filament_preset_base_name_for_nozzle_rule(preset_name: &str) -> &str {
    let name = trim(preset_name);
    name.find(" @").map_or(name, |pos| trim(&name[..pos]))
}

/// The data of a leaf of boost's property tree, which keeps every scalar as text.
fn leaf(value: &Value) -> String {
    match value {
        Value::String(text) => text.clone(),
        Value::Null => "null".to_owned(),
        Value::Bool(_) | Value::Number(_) => value.to_string(),
        Value::Array(_) | Value::Object(_) => String::new(),
    }
}

/// `ptree_key_is_array_element`: the elements of an array, and the members of an object that a number or nothing names.
fn elements(value: &Value) -> Vec<&Value> {
    match value {
        Value::Array(items) => items.iter().collect(),
        Value::Object(members) => members.iter().filter(|(key, _)| key.bytes().all(|c| c.is_ascii_digit())).map(|(_, item)| item).collect(),
        _ => Vec::new(),
    }
}

/// `parse_forbidden_from_array_tree`, `parse_warning_from_array_tree`
fn names(list: Option<&Value>) -> HashSet<String> {
    list.map(elements).into_iter().flatten().map(|item| trim(&leaf(item)).to_owned()).filter(|name| !name.is_empty()).collect()
}

/// `parse_nozzle_rule_type_field`
fn nozzle_types(rule: &Value) -> (bool, HashSet<String>) {
    let Some(kind) = rule.get("type") else { return (true, HashSet::new()) };
    let scalar = trim(&leaf(kind)).to_ascii_lowercase();
    if !scalar.is_empty() {
        return if scalar == "all" { (true, HashSet::new()) } else { (false, HashSet::from([scalar])) };
    }
    let types: HashSet<String> = elements(kind).into_iter().map(|item| trim(&leaf(item)).to_ascii_lowercase()).filter(|name| !name.is_empty()).collect();
    (types.is_empty(), types)
}

/// `append_nozzle_bands_from_json` with `append_bands_from_typed_nozzle_map`
fn nozzle_bands(rule: &Value) -> Vec<NozzleBand> {
    let states = |rule: &Value| ["forbidden", "type", "warning"].iter().any(|key| rule.get(key).is_some());
    let plain_band = |rule: &Value| {
        let (applies_to_all_nozzle_types, nozzle_types) = nozzle_types(rule);
        NozzleBand { applies_to_all_nozzle_types, nozzle_types, forbidden: names(rule.get("forbidden")), warning: names(rule.get("warning")) }
    };
    let mut bands = Vec::new();
    if states(rule) {
        bands.push(plain_band(rule));
    }
    let typed: Vec<(String, &Value)> = rule
        .as_object()
        .into_iter()
        .flatten()
        .map(|(key, value)| (trim(key).to_ascii_lowercase(), value))
        .filter(|(key, _)| is_typed_nozzle_map_key(key))
        .collect();
    if typed.is_empty() {
        bands.extend(elements(rule).into_iter().filter(|element| states(element)).map(plain_band));
    }
    for (key, value) in typed {
        let (forbidden, warning) = (value.get("forbidden"), value.get("warning"));
        let applies_to_all_nozzle_types = key == "all";
        bands.push(NozzleBand {
            applies_to_all_nozzle_types,
            nozzle_types: if applies_to_all_nozzle_types { HashSet::new() } else { HashSet::from([key]) },
            forbidden: names(if forbidden.is_none() && warning.is_none() { Some(value) } else { forbidden }),
            warning: names(warning),
        });
    }
    bands.retain(|band| !band.forbidden.is_empty() || !band.warning.is_empty());
    bands
}

/// `nozzle_diameter_mm_display`: two decimals without the zeros at the end.
fn nozzle_diameter_mm_display(nozzle_diameter_mm: f64) -> String {
    format!("{nozzle_diameter_mm:.2}").trim_end_matches('0').trim_end_matches('.').to_owned()
}

impl FilamentHotBedNozzleRules {
    /// `load()`: no rules at all without the file, or with one that is no JSON.
    pub fn load(resources: &Path) -> Option<Self> {
        let path = resources.join("profiles/Snapmaker/filament/filament_hot_bed_nozzles.json");
        Some(Self::from_json(&serde_json::from_slice(&std::fs::read(path).ok()?).ok()?))
    }

    fn from_json(root: &Value) -> Self {
        let mut rules = Self::default();
        for (key, rule) in root.as_object().into_iter().flatten() {
            let rule_key = trim(key).to_owned();
            if rule_key.ends_with("mm") {
                rules.nozzle_bands.entry(rule_key).or_default().extend(nozzle_bands(rule));
                continue;
            }
            let list = |name: &str| -> Vec<String> {
                let items = rule.get(name);
                items.and_then(Value::as_array).into_iter().flatten().map(leaf).collect()
            };
            rules.bed_support.entry(rule_key.clone()).or_default().extend(list("support"));
            rules.bed_warning.entry(rule_key).or_default().extend(list("warning"));
        }
        rules
    }

    /// Those of the second degree count as supported too.
    fn is_bed_filament_supported(&self, bed_key: &str, filament_type: &str) -> bool {
        let support = self.bed_support.get(bed_key);
        support.is_none_or(|support| support.is_empty()) || match_any_rule_token_ci(support, filament_type) || self.is_bed_filament_warning(bed_key, filament_type)
    }

    fn is_bed_filament_warning(&self, bed_key: &str, filament_type: &str) -> bool {
        match_any_rule_token_ci(self.bed_warning.get(bed_key), filament_type)
    }

    fn is_nozzle_filament_warning(&self, nozzle_key: &str, filament_preset_name: &str, nozzle_type: i32) -> bool {
        let current = nozzle_type_key(nozzle_type);
        let base = filament_preset_base_name_for_nozzle_rule(filament_preset_name);
        self.nozzle_bands.get(nozzle_key).into_iter().flatten().any(|band| {
            (band.applies_to_all_nozzle_types || band.nozzle_types.contains(current)) && band.warning.iter().any(|token| trim(token).eq_ignore_ascii_case(base))
        })
    }

    /// `evaluate_nozzle_filament_mismatch_detail` without a bundle of presets, which the command line has not got: the first
    /// filament whose preset the rules name for its nozzle.
    fn nozzle_filament_mismatch(&self, config: &DynamicPrintConfig, used: &[u32]) -> Option<NozzleFilamentRuleMismatch> {
        let nozzles = config.floats("nozzle_diameter");
        let presets = config.optptr("filament_settings_id").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
        let nozzle_type = config.int("nozzle_type");
        used.iter().find_map(|&filament| {
            let diameter = *nozzles.get((filament as usize).min(nozzles.len().checked_sub(1)?))?;
            let display = nozzle_diameter_mm_display(diameter);
            let preset = presets.and_then(|presets| presets.values.get(filament as usize)).map_or("", |name| trim(name));
            self.is_nozzle_filament_warning(&format!("{display}mm"), preset, nozzle_type).then(|| NozzleFilamentRuleMismatch {
                nozzle_diameter_mm: display,
                nozzle_type_key: nozzle_type_key(nozzle_type),
                filament_preset_name: preset.to_owned(),
            })
        })
    }

    /// `Print::filament_rule_mismatch_flags`; `used` are the print's filaments, from 0.
    pub fn filament_rule_mismatch(&self, config: &DynamicPrintConfig, used: &[u32]) -> FilamentRuleMismatch {
        let types = config.strings("filament_type");
        let plate = config.int("curr_bed_type");
        // The materials of the used filaments on this plate; `get_at` reads the first one past the end.
        let on_plate = |bed_type: BedType| -> Vec<&str> {
            if plate != bed_type as i32 {
                return Vec::new();
            }
            used.iter().filter_map(|&filament| types.get(filament as usize).or(types.first())).map(String::as_str).filter(|kind| !kind.is_empty()).collect()
        };
        let pei = on_plate(BedType::BtPEI);
        FilamentRuleMismatch {
            nozzle: self.nozzle_filament_mismatch(config, used),
            graphic_effect_plate: on_plate(BedType::BtGESP)
                .iter()
                .any(|kind| !self.is_bed_filament_supported(BED_KEY_GESP, kind) || self.is_bed_filament_warning(BED_KEY_GESP, kind)),
            pei_not_pla: pei.iter().any(|kind| !contains_token_ci(kind, "PLA")),
            pei_tpu: pei.iter().any(|kind| contains_token_ci(kind, "TPU") && self.is_bed_filament_warning(BED_KEY_PEI, kind)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use libslic3r::config::ConfigBase;
    use serde_json::json;

    fn config(values: &[(&str, &str)]) -> DynamicPrintConfig {
        let _ = libslic3r::engine::install(&crate::ENGINE);
        let mut config = DynamicPrintConfig::full_print_config();
        for (key, value) in values {
            config.set_deserialize_strict(key, value, false).unwrap();
        }
        config
    }

    #[test]
    fn plates_and_their_filaments() {
        let rules = FilamentHotBedNozzleRules::from_json(&json!({"btPEI": {"support": ["PLA"], "warning": ["TPU"]}, "btGESP": {"support": ["PLA", "TPU"]}}));
        let of = |plate: &str, types: &str, used: &[u32]| rules.filament_rule_mismatch(&config(&[("curr_bed_type", plate), ("filament_type", types)]), used);
        assert_eq!(of("High Temp Plate", "PLA", &[0]), FilamentRuleMismatch::default());
        assert!(of("High Temp Plate", "PLA;PETG", &[0, 1]).pei_not_pla);
        assert!(!of("High Temp Plate", "PLA;PETG", &[0]).pei_not_pla);
        let tpu = of("High Temp Plate", "TPU", &[0]);
        assert!(tpu.pei_tpu && tpu.pei_not_pla);
        assert!(!of("Textured PEI Plate", "TPU", &[0]).pei_tpu);
    }

    #[test]
    fn nozzles_and_their_presets() {
        let rules = FilamentHotBedNozzleRules::from_json(&json!({
            "0.2mm": {"all": {"warning": ["Generic PLA"]}, "brass": ["Generic ABS"]},
            "0.4mm": [{"type": ["Brass"], "warning": ["Generic TPU"]}],
            "0.6mm": {"type": "brass", "warning": ["Generic PA"]},
        }));
        assert!(rules.is_nozzle_filament_warning("0.2mm", "generic pla @U1 0.2 nozzle", NozzleType::NtUndefine as i32));
        assert!(!rules.is_nozzle_filament_warning("0.2mm", "Generic PLA Silk", NozzleType::NtUndefine as i32));
        assert!(!rules.is_nozzle_filament_warning("0.2mm", "Generic ABS", NozzleType::NtBrass as i32));
        assert!(rules.is_nozzle_filament_warning("0.4mm", "Generic TPU", NozzleType::NtBrass as i32));
        assert!(!rules.is_nozzle_filament_warning("0.4mm", "Generic TPU", NozzleType::NtUndefine as i32));
        assert!(rules.is_nozzle_filament_warning("0.6mm", "Generic PA", NozzleType::NtBrass as i32));
        assert_eq!(nozzle_diameter_mm_display(0.4), "0.4");
        assert_eq!(nozzle_diameter_mm_display(1.), "1");
    }
}
