//! PresetBundle.cpp: the engine's own presets and how a project's settings are laid over them.

mod import_presets;

use crate::preset::{
    default_config, extend_default_config_length, is_compatible_with_printer, normalize, remove_invalid_keys, Preset, PresetCollection,
};
use crate::print_config::resize_mixed_filament_metadata;
use crate::print_config::variants::{FILAMENT_DEV_OPTIONS, FILAMENT_OPTIONS_WITH_VARIANT};
use libslic3r::config::{
    escape_strings_cstyle, unescape_strings_cstyle, CfgResult, ConfigBase, ConfigOption, ConfigOptionInt, ConfigOptionInts, ConfigOptionResolver,
    ConfigOptionStrings, ConfigOptionVectorBase, ConfigSubstitutionContext, ConfigurationError, ForwardCompatibilitySubstitutionRule,
};
use libslic3r::print_config::config_def::{static_print_config_defaults, DynamicPrintConfig};
use libslic3r::print_config::{get_extruder_ams_count, save_extruder_ams_count_to_string};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::preset::{diff, string_mut, strings_mut, text, Type};
use libslic3r_snapmaker::preset_bundle::read_json;
use libslic3r_snapmaker::preset_list::{self, ListedPreset, StatedPresets};
use std::cell::OnceCell;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::rc::Rc;

/// PresetBundle.cpp:327-371 `s_project_options`
pub const PROJECT_OPTIONS: [&str; 25] = [
    "flush_volumes_vector", "flush_volumes_matrix", "filament_colour", "filament_colour_type", "filament_multi_colour", "wipe_tower_x",
    "wipe_tower_y", "curr_bed_type", "flush_multiplier", "flush_multiplier_fast", "prime_volume_mode", "nozzle_volume_type",
    "filament_map_mode", "filament_map", "filament_volume_map", "filament_nozzle_map", "has_filament_switcher",
    "enable_filament_dynamic_map", "filament_is_mixed", "filament_mixed_components", "filament_mixed_sublayer_ratios",
    "filament_mixed_gradient", "filament_mixed_gradient_range", "filament_mixed_gradient_curve", "filament_mixed_gradient_per_part",
];

/// `ignore_settings_list`
const IGNORE_SETTINGS_LIST: [&str; 4] = ["inherits", "print_settings_id", "filament_settings_id", "printer_settings_id"];

/// Preset.cpp:947-955: a filament of the library is not for a printer whose parent it is excluded from either.
const PARENT_EXCLUDES: bool = true;

/// `PresetBundle::ORCA_FILAMENT_LIBRARY`
const ORCA_FILAMENT_LIBRARY: &str = "OrcaFilamentLibrary";

/// PresetBundle.cpp:104: how many values each filament owns of the settings of a varying number of values.
const FILAMENT_DEV_VALUE_COUNT_KEY: &str = "filament_dev_value_count";

/// PresetBundle.cpp:6225-6232 `filament_preset_convert`: some filament presets split from one to separate ones.
const FILAMENT_PRESET_CONVERT: [(&str, &str, &str); 5] = [
    ("Bambu Lab H2D 0.6 nozzle", "Bambu PLA Basic @BBL H2D", "Bambu PLA Basic @BBL H2D 0.6 nozzle"),
    ("Bambu Lab H2D 0.6 nozzle", "Bambu PLA Matte @BBL H2D", "Bambu PLA Matte @BBL H2D 0.6 nozzle"),
    ("Bambu Lab H2D 0.6 nozzle", "Bambu ABS @BBL H2D", "Bambu ABS @BBL H2D 0.6 nozzle"),
    ("Bambu Lab H2D 0.8 nozzle", "Bambu PETG HF @BBL H2D 0.6 nozzle", "Bambu PETG HF @BBL H2D 0.8 nozzle"),
    ("Bambu Lab H2D 0.8 nozzle", "Bambu ASA @BBL H2D 0.6 nozzle", "Bambu ASA @BBL H2D 0.8 nozzle"),
];

/// `static void convert_filament_preset_name(const std::string &machine_name, std::string &filament_name)`
fn convert_filament_preset_name(machine_name: &str, filament_name: &mut String) {
    if let Some((.., present)) = FILAMENT_PRESET_CONVERT.iter().find(|(machine, former, _)| *machine == machine_name && former == filament_name) {
        *filament_name = (*present).to_owned();
    }
}

/// The names a vendor's `<vendor>.json` lists, with their files, for each kind of preset.
struct VendorProfile {
    name: String,
    files: HashMap<Type, HashMap<String, String>>,
}

/// The presets the engine ships (`PresetBundle::load_system_presets_from_json`), read as they are asked for.
///
/// The C++ loads every vendor. In the profiles the engine ships a name belongs to one preset of its kind and every vendor
/// loads whole, so neither the order of the vendors nor a vendor left out for a mistake in it can change a preset.
pub struct SystemPresets {
    dir: PathBuf,
    vendors: Vec<VendorProfile>,
    /// `m_map_system_profile_renamed` of each kind of preset.
    renamed: [OnceCell<HashMap<String, String>>; 3],
}

/// What `resolve_vendor_preset` makes of one file.
struct Installed {
    config: DynamicPrintConfig,
    filament_id: String,
    /// `instantiation`: without it a preset is only the parent of others.
    instantiated: bool,
    /// What a base states, for the presets that include it.
    included: DynamicPrintConfig,
}

impl SystemPresets {
    /// The lists of the vendors in `dir`.
    pub fn new(dir: &Path) -> std::io::Result<Self> {
        let mut vendors = Vec::new();
        for entry in std::fs::read_dir(dir)? {
            let path = entry?.path();
            let Some(name) = path.file_stem().and_then(|stem| stem.to_str()).filter(|&stem| stem != "blacklist") else { continue };
            if path.extension().is_none_or(|extension| extension != "json") {
                continue;
            }
            let Some(root) = read_json(&path) else { continue };
            let files = [(Type::Print, "process_list"), (Type::Filament, "filament_list"), (Type::Printer, "machine_list")].map(|(r#type, list)| {
                let entries = root.get(list).and_then(|list| list.as_array()).into_iter().flatten();
                let file = |entry: &serde_json::Value| Some((entry.get("name")?.as_str()?.to_owned(), entry.get("sub_path")?.as_str()?.to_owned()));
                (r#type, entries.filter_map(file).collect())
            });
            vendors.push(VendorProfile { name: name.to_owned(), files: files.into_iter().collect() });
        }
        Ok(Self { dir: dir.to_owned(), vendors, renamed: [const { OnceCell::new() }; 3] })
    }

    /// Every preset of a kind that is no parent of others alone, in the order of the collection.
    pub fn list(&self, r#type: Type) -> Vec<ListedPreset> {
        let stated = |r#type: Type| {
            let files = self.vendors.iter().flat_map(move |vendor| {
                let file = move |(name, file): (&String, &String)| (vendor.name.clone(), name.clone(), self.dir.join(&vendor.name).join(file));
                vendor.files[&r#type].iter().map(file)
            });
            StatedPresets::read(files)
        };
        // The printers and processes a filament or a process names, to follow the renamed ones.
        let targets = [(Type::Print, Type::Filament), (Type::Printer, Type::Printer)].map(|(target, first)| {
            (r#type != Type::Printer && (first == Type::Printer || first == r#type)).then(|| stated(target))
        });
        // PresetBundle.cpp:8924-8936 `normalize_compatible_field`
        let present_name = |target: Type, name: &str| {
            let Some(presets) = &targets[usize::from(target == Type::Printer)] else { return name.to_owned() };
            let mut present = name.to_owned();
            while !present.is_empty() && !presets.instantiated(&present) {
                match self.renamed(target, &present) {
                    Some(renamed) => present = renamed,
                    None => return name.to_owned(),
                }
            }
            present
        };
        stated(r#type).list(r#type, crate::preset::GENERIC_FIRST, &present_name)
    }

    /// The vendor that lists a name.
    fn vendor_of(&self, r#type: Type, name: &str) -> Option<&VendorProfile> {
        self.vendors.iter().find(|vendor| vendor.files[&r#type].contains_key(name))
    }

    fn json_of(&self, r#type: Type, vendor: &VendorProfile, name: &str) -> Option<serde_json::Value> {
        read_json(&self.dir.join(&vendor.name).join(&vendor.files[&r#type][name]))
    }

    /// The preset of a name; `None` where the engine has none, or only a parent of others.
    pub fn load(&self, r#type: Type, name: &str) -> CfgResult<Option<Preset>> {
        let Some(vendor) = self.vendor_of(r#type, name).filter(|_| !name.is_empty()) else { return Ok(None) };
        let mut installed = self.resolve_vendor_preset(r#type, vendor, name)?;
        if !installed.instantiated {
            return Ok(None);
        }
        // PresetBundle.cpp:8920-8963 `normalize_compatible_presets`: a renamed printer takes its present name.
        if r#type != Type::Printer {
            self.normalize_compatible_field(&mut installed.config, "compatible_printers", Type::Printer)?;
        }
        if r#type == Type::Filament {
            self.normalize_compatible_field(&mut installed.config, "compatible_prints", Type::Print)?;
        }
        Ok(Some(Preset {
            name: name.to_owned(),
            config: installed.config,
            filament_id: installed.filament_id,
            is_default: false,
            is_system: true,
            is_external: false,
            is_project_embedded: false,
        }))
    }

    /// PresetBundle.cpp:8924-8936 `static void normalize_compatible_field(Preset &preset, const char *field_key, PresetCollection &target)`
    fn normalize_compatible_field(&self, config: &mut DynamicPrintConfig, field_key: &str, target: Type) -> CfgResult<()> {
        if !config.has(field_key) {
            return Ok(());
        }
        for name in strings_mut(config, field_key)?.iter_mut().filter(|name| !name.is_empty()) {
            let mut present = name.clone();
            while !self.instantiated(target, &present) {
                match self.renamed(target, &present) {
                    Some(renamed) => present = renamed,
                    None => break,
                }
            }
            if present != *name && self.instantiated(target, &present) {
                *name = present;
            }
        }
        Ok(())
    }

    fn instantiated(&self, r#type: Type, name: &str) -> bool {
        self.vendor_of(r#type, name)
            .and_then(|vendor| self.json_of(r#type, vendor, name))
            .is_some_and(|root| root.get("instantiation").and_then(|value| value.as_str()) != Some("false"))
    }

    /// PresetBundle.cpp:8025-8199 `PresetInstall PresetBundle::resolve_vendor_preset(const CachedPreset& entry, const VendorInstall& install) const`
    fn resolve_vendor_preset(&self, r#type: Type, vendor: &VendorProfile, name: &str) -> CfgResult<Installed> {
        let path = self.dir.join(&vendor.name).join(&vendor.files[&r#type][name]);
        let failed = |reason: String| ConfigurationError::new(format!("Failed loading configuration file {}: {reason}", path.display()));
        let mut substitutions = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
        let mut key_values = BTreeMap::new();
        let mut reason = String::new();
        let mut config_src = DynamicPrintConfig::new();
        config_src.load_from_json_with_context(&path.to_string_lossy(), &mut substitutions, false, &mut key_values, &mut reason);
        if !reason.is_empty() {
            return Err(failed(reason));
        }
        let value = |key: &str| key_values.get(key).cloned().unwrap_or_default();
        let instantiated = value("instantiation") != "false";
        let mut filament_id = value("filament_id");
        let collection_default = default_config(r#type)?;

        // check whether it inherits other preset or not
        let inherits = value("inherits");
        let parent_config = if inherits.is_empty() {
            collection_default.clone()
        } else {
            // A parent in the vendor's own list, else one of the filament library.
            let library = || self.vendors.iter().find(|vendor| vendor.name == ORCA_FILAMENT_LIBRARY && vendor.files[&Type::Filament].contains_key(&inherits));
            let parent = if vendor.files[&r#type].contains_key(&inherits) {
                self.resolve_vendor_preset(r#type, vendor, &inherits)?
            } else {
                let library = library().ok_or_else(|| failed(format!("Can not find inherits: {inherits}")))?;
                self.resolve_vendor_preset(Type::Filament, library, &inherits)?
            };
            if filament_id.is_empty() && r#type == Type::Filament {
                filament_id = parent.filament_id;
            }
            parent.config
        };
        let mut config = parent_config.clone();
        // Layer each included preset's own keys over the parent, in the order listed;
        // this preset's own keys go on top.
        let includes: Vec<String> = key_values.get("include").and_then(|includes| serde_json::from_str(includes).ok()).unwrap_or_default();
        for include in includes.iter().filter(|include| vendor.files[&r#type].contains_key(*include)) {
            let base = self.resolve_vendor_preset(r#type, vendor, include)?;
            if !base.instantiated {
                config.apply(&base.included, false)?;
            }
        }
        config.apply(&config_src, false)?;
        // Record what a base states, its diff against the default, for the presets
        // that include it. It is taken before extend_default_config_length pads every
        // per-variant key to the base's variant count.
        let mut included = DynamicPrintConfig::new();
        if !instantiated {
            included.apply_only(&config, &diff(&config, &collection_default)?, false)?;
        }
        extend_default_config_length(&mut config, true, &parent_config)?;
        // Configuration fields, which are misplaced into a wrong group.
        remove_invalid_keys(&mut config, &parent_config, &config_src);
        if instantiated || vendor.name == "Template" {
            normalize(&mut config)?;
        }
        Ok(Installed { config, filament_id, instantiated: instantiated || vendor.name == "Template", included })
    }

    /// `m_map_system_profile_renamed`: the preset that had `old_name` before. A preset without `renamed_from` whose name has an
    /// '@' had the name without it (PresetBundle.cpp:8180-8191). Of several, the first in the order of the collection.
    pub fn renamed(&self, r#type: Type, old_name: &str) -> Option<String> {
        if old_name.is_empty() {
            return None;
        }
        let renamed = self.renamed[r#type as usize].get_or_init(|| {
            let mut names: Vec<(&VendorProfile, &String)> =
                self.vendors.iter().flat_map(|vendor| vendor.files[&r#type].keys().map(move |name| (vendor, name))).collect();
            // Preset.cpp `sort_presets`: the generic filaments first.
            names.sort_by_key(|(_, name)| (!(r#type == Type::Filament && name.starts_with("Generic ")), *name));
            let mut renamed = HashMap::new();
            for (vendor, name) in names {
                let Some(root) = self.json_of(r#type, vendor, name) else { continue };
                if root.get("instantiation").and_then(|value| value.as_str()) == Some("false") {
                    continue;
                }
                let mut renamed_from = Vec::new();
                if let Some(stated) = root.get("renamed_from").and_then(|value| value.as_str()) {
                    unescape_strings_cstyle(stated, &mut renamed_from);
                }
                if let Some((alias, rest)) = name.split_once('@').filter(|_| renamed_from.is_empty()) {
                    renamed_from.push(format!("{alias}{rest}"));
                }
                for old_name in renamed_from {
                    renamed.entry(old_name).or_insert_with(|| name.clone());
                }
            }
            renamed
        });
        renamed.get(old_name).cloned()
    }
}

/// PresetBundle.cpp:107-116 `void fill_empty_filament_dev_options(DynamicPrintConfig &filament)`: an empty device option
/// contributes its registered default when the filament slots are joined.
fn fill_empty_filament_dev_options(filament: &mut DynamicPrintConfig) -> CfgResult<()> {
    let defaults = static_print_config_defaults("FullPrintConfig");
    for &key in FILAMENT_DEV_OPTIONS.iter() {
        let opt = filament.option_mut(key, true)?.and_then(|opt| opt.as_vector_base_mut()).ok_or_else(|| ConfigurationError::new(key.to_owned()))?;
        if let Some(default) = defaults.option(key).filter(|_| opt.empty()) {
            opt.set(default)?;
        }
    }
    Ok(())
}

fn vector_of<'a>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a dyn ConfigOptionVectorBase> {
    config.option(key).and_then(|opt| opt.as_vector_base())
}

/// PresetBundle.cpp:124-141 `void store_filament_dev_value_counts(DynamicPrintConfig &out, const std::vector<DynamicPrintConfig> &filament_configs)`
fn store_filament_dev_value_counts(out: &mut DynamicPrintConfig, filament_configs: &[DynamicPrintConfig]) {
    let entries = FILAMENT_DEV_OPTIONS.iter().filter_map(|key| {
        let counts: Option<Vec<String>> = filament_configs.iter().map(|config| Some(vector_of(config, key)?.size().to_string())).collect();
        Some(format!("{key}:{}", counts?.join(",")))
    });
    out.set_key_value(FILAMENT_DEV_VALUE_COUNT_KEY, Box::new(ConfigOptionStrings::from_values(entries.collect())));
}

/// PresetBundle.cpp:148-165 `std::vector<size_t> parse_filament_dev_value_counts(std::string_view text)`: empty if the text is
/// malformed or holds a zero.
fn parse_filament_dev_value_counts(text: &str) -> Vec<usize> {
    let count = |text: &str| text.bytes().all(|c| c.is_ascii_digit()).then(|| text.parse().ok()).flatten().filter(|&count: &usize| count != 0);
    text.split(',').map(count).collect::<Option<Vec<_>>>().unwrap_or_default()
}

/// PresetBundle.cpp:168-176 `bool filament_dev_counts_match(const std::vector<size_t> &counts, size_t total)`
fn filament_dev_counts_match(counts: &[usize], total: usize) -> bool {
    counts.iter().try_fold(total, |rest, &count| rest.checked_sub(count)) == Some(0)
}

/// PresetBundle.cpp:188-215 `guess_filament_dev_value_counts`: each filament's count of a joined option from the filaments'
/// local presets; the filaments without one share the remaining values evenly. Empty if they cannot add up to `total`.
fn guess_filament_dev_value_counts(key: &str, total: usize, slot_presets: &[Option<DynamicPrintConfig>]) -> Vec<usize> {
    let mut counts: Vec<usize> = slot_presets.iter().map(|preset| preset.as_ref().and_then(|preset| vector_of(preset, key)).map_or(0, |opt| opt.size())).collect();
    let known: usize = counts.iter().sum();
    let unknown = counts.iter().filter(|&&count| count == 0).count();
    let Some(rest) = total.checked_sub(known) else { return Vec::new() };
    if unknown == 0 {
        return if rest == 0 { counts } else { Vec::new() };
    }
    if rest == 0 || rest % unknown != 0 {
        return Vec::new();
    }
    for count in counts.iter_mut().filter(|count| **count == 0) {
        *count = rest / unknown;
    }
    counts
}

/// PresetBundle.cpp:224-318 `class FilamentDevValueSplitter`: the joined settings of a varying number of values split back into
/// each filament's. An option no guess adds up for stays unresolved.
struct FilamentDevValueSplitter {
    /// Per option key: start of each filament's values, followed by the joined length.
    offsets: BTreeMap<&'static str, Vec<usize>>,
}

impl FilamentDevValueSplitter {
    /// The saved counts are removed from the configuration.
    fn new(config: &mut DynamicPrintConfig, slot_presets: &[Option<DynamicPrintConfig>]) -> Self {
        let num_filaments = slot_presets.len();
        let mut saved_counts = HashMap::new();
        if let Some(opt) = config.option(FILAMENT_DEV_VALUE_COUNT_KEY).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>()) {
            for (key, counts) in opt.values.iter().filter_map(|entry| entry.split_once(':')) {
                saved_counts.insert(key.to_owned(), parse_filament_dev_value_counts(counts));
            }
        }
        config.erase(FILAMENT_DEV_VALUE_COUNT_KEY);
        let no_presets = vec![None; num_filaments];
        let mut offsets = BTreeMap::new();
        for &key in FILAMENT_DEV_OPTIONS.iter() {
            let Some(total) = vector_of(config, key).map(|joined| joined.size()) else { continue };
            let saved = saved_counts.get(key).filter(|counts| counts.len() == num_filaments && filament_dev_counts_match(counts, total)).cloned();
            let counts = saved
                .or_else(|| Some(guess_filament_dev_value_counts(key, total, slot_presets)).filter(|counts| !counts.is_empty()))
                .unwrap_or_else(|| guess_filament_dev_value_counts(key, total, &no_presets));
            if counts.is_empty() {
                continue;
            }
            let mut starts = vec![0];
            for count in counts {
                starts.push(starts[starts.len() - 1] + count);
            }
            offsets.insert(key, starts);
        }
        Self { offsets }
    }

    /// Copies one filament's values; false if the key is no resolved option of a varying number of values.
    fn split(&self, key: &str, joined: &dyn ConfigOption, filament_index: usize, dst: &mut dyn ConfigOptionVectorBase) -> CfgResult<bool> {
        let Some(range) = self.offsets.get(key).and_then(|starts| starts.get(filament_index..filament_index + 2)) else { return Ok(false) };
        dst.set_range(joined, range[0], range[1] - range[0])?;
        Ok(true)
    }
}

/// PresetBundle.cpp:5735-5742 `std::set<std::string> PresetBundle::project_different_keys(const std::string &different_settings)`
fn project_different_keys(different_settings: &str) -> BTreeSet<String> {
    let mut keys = Vec::new();
    unescape_strings_cstyle(different_settings, &mut keys);
    keys.into_iter().chain(IGNORE_SETTINGS_LIST.map(str::to_owned)).collect()
}

/// PresetBundle.hpp `class PresetBundle`, what the load of a project uses of it.
pub struct PresetBundle {
    pub prints: PresetCollection,
    pub filaments: PresetCollection,
    pub printers: PresetCollection,
    pub filament_presets: Vec<String>,
    project_config: DynamicPrintConfig,
    extruder_ams_counts: Vec<BTreeMap<i32, i32>>,
}

impl PresetBundle {
    /// The bundle after `load_presets`. The presets that `load_selections` picks for a program without a configuration of its
    /// own do not count: a project's replace them.
    pub fn new(profiles_dir: &Path) -> CfgResult<Self> {
        let system = SystemPresets::new(profiles_dir).map_err(|e| ConfigurationError::new(format!("{}: {e}", profiles_dir.display())))?;
        let system = Rc::new(system);
        let mut project_config = DynamicPrintConfig::new();
        project_config.apply_only(static_print_config_defaults("FullPrintConfig"), &PROJECT_OPTIONS.map(str::to_owned), false)?;
        // PresetBundle.cpp:4309-4335 (`load_selections`): the colours of the one filament selected without a configuration,
        // which stay when the project states none.
        for (key, value) in [("filament_colour", "#26A69A"), ("filament_multi_colour", "#26A69A"), ("filament_colour_type", "1")] {
            *strings_mut(&mut project_config, key)? = vec![value.to_owned()];
        }
        // PresetBundle.cpp:4334-4335: the option's own default is 1.
        project_config.set_key_value("filament_nozzle_map", Box::new(ConfigOptionInts::from_values(vec![0])));
        Ok(Self {
            prints: PresetCollection::new(Type::Print, system.clone())?,
            filaments: PresetCollection::new(Type::Filament, system.clone())?,
            printers: PresetCollection::new(Type::Printer, system)?,
            filament_presets: Vec::new(),
            project_config,
            extruder_ams_counts: Vec::new(),
        })
    }

    /// PresetBundle.cpp:6386-6704 `void PresetBundle::load_config_file_config(name_or_path, is_external = true, config, file_version)`,
    /// which `load_config_model` calls.
    pub fn load_config_model(&mut self, path: &str, mut config: DynamicPrintConfig) -> CfgResult<()> {
        let invalid = || ConfigurationError::new(format!("Invalid configuration file: {path}"));
        let clear_compatible_printers = |config: &mut DynamicPrintConfig| -> CfgResult<()> {
            if config.has("compatible_printers") {
                strings_mut(config, "compatible_printers")?.clear();
            }
            Ok(())
        };
        clear_compatible_printers(&mut config)?;
        // Dynamic per-nozzle filament mapping reflects live device state, not a stored setting.
        config.erase("enable_filament_dynamic_map");

        // BBS: use filament_colour insteadof filament_settings_id, filament_settings_id sometimes is not generated
        let num_filaments = vector_of(&config, "filament_colour").map_or(0, |opt| opt.size());
        if num_filaments == 0 {
            return Err(invalid());
        }
        // These values will be distributed into their particular presets when loading.
        let mut taken = |key: &str, size: usize| -> CfgResult<Vec<String>> {
            let mut values = std::mem::take(strings_mut(&mut config, key)?);
            values.resize(size, String::new());
            Ok(values)
        };
        let compatible_printers_condition_values = taken("compatible_machine_expression_group", num_filaments + 2)?;
        let compatible_prints_condition_values = taken("compatible_process_expression_group", num_filaments)?;
        let mut inherits_values = taken("inherits_group", num_filaments + 2)?;
        let filament_ids = taken("filament_ids", num_filaments)?;
        let different_values = taken("different_settings_to_system", num_filaments + 2)?;
        let print_compatible_printers = std::mem::take(strings_mut(&mut config, "print_compatible_printers")?);
        for key in ["compatible_printers_condition", "compatible_prints_condition", "inherits", "default_print_profile"] {
            string_mut(&mut config, key)?;
        }
        strings_mut(&mut config, "default_filament_profile")?;

        // A config loaded over the full defaults has a one-entry index even when the file has none.
        config.option_mut("filament_self_index", true)?;
        let mut filament_self_indice = config.ints("filament_self_index").to_vec();
        if filament_self_indice.len() < num_filaments {
            filament_self_indice = (1..=num_filaments as i32).collect();
        }
        config.set_key_value("filament_self_index", Box::new(ConfigOptionInts::from_values(Vec::new())));
        // ORCA: Initialize filament_extruder_variant for backward compatibility with old 3mf files
        // that don't have this option saved or have it with default single-element value
        let filament_extruder_variant = strings_mut(&mut config, "filament_extruder_variant")?;
        if filament_extruder_variant.len() < num_filaments {
            filament_extruder_variant.resize(num_filaments, "Direct Drive Standard".to_owned());
        }
        let extruder_variant_count = filament_extruder_variant.len();
        let mut filament_variant_index = Vec::new();
        if config.has("extruder_variant_list") {
            // 3mf support multiple extruder logic
            if extruder_variant_count != filament_self_indice.len() || extruder_variant_count < num_filaments {
                return Err(invalid());
            }
            if num_filaments != extruder_variant_count {
                filament_variant_index = vec![0; num_filaments];
                let mut cur_filament_id = 1;
                for (index, &filament) in filament_self_indice.iter().enumerate() {
                    if filament as usize == cur_filament_id {
                        filament_variant_index[cur_filament_id - 1] = index;
                        cur_filament_id += 1;
                        if cur_filament_id > num_filaments {
                            break;
                        }
                    }
                }
            }
        }
        let process_multi_extruder = !filament_variant_index.is_empty();
        let extruder_ams_count = std::mem::take(strings_mut(&mut config, "extruder_ams_count")?);
        config.erase("extruder_ams_count");
        // Local presets of the slots, used to split the variable-length options of files saved without their counts.
        let slot_names = if config.has("filament_settings_id") { config.strings("filament_settings_id").to_vec() } else { Vec::new() };
        let mut slot_presets = Vec::with_capacity(num_filaments);
        for i in 0..num_filaments {
            let mut preset = slot_names.get(i).map_or(Ok(None), |name| self.filaments.find_preset(name, true))?;
            if preset.is_none() && !inherits_values[i + 1].is_empty() {
                preset = self.filaments.find_preset(&inherits_values[i + 1], true)?;
            }
            slot_presets.push(preset.map(|preset| preset.config));
        }
        let filament_dev_splitter = FilamentDevValueSplitter::new(&mut config, &slot_presets);
        if self.extruder_ams_counts.is_empty() {
            self.extruder_ams_counts = get_extruder_ams_count(&extruder_ams_count);
        }

        // First load the print and printer presets.
        let split = |config: &mut DynamicPrintConfig, inherits_values: &[String], idx: usize| -> CfgResult<()> {
            // Split the "compatible_printers_condition" and "inherits" values one by one from a single vector to the presets.
            string_mut(config, "inherits")?.clone_from(&inherits_values[idx]);
            string_mut(config, "compatible_printers_condition")?.clone_from(&compatible_printers_condition_values[idx]);
            if let Some(condition) = idx.checked_sub(1).and_then(|idx| compatible_prints_condition_values.get(idx)) {
                string_mut(config, "compatible_prints_condition")?.clone_from(condition);
            }
            Ok(())
        };
        let states_compatible_printers = !print_compatible_printers.is_empty();
        if states_compatible_printers {
            *strings_mut(&mut config, "compatible_printers")? = print_compatible_printers;
        } else {
            // Without a stored list, load_external_preset does not apply compatible_printers over the local process the project names.
            config.erase("compatible_printers");
        }
        split(&mut config, &inherits_values, 0)?;
        self.prints.load_external_preset(path, &text(&config, "print_settings_id"), &config, &project_different_keys(&different_values[0]), true, "")?;
        clear_compatible_printers(&mut config)?;
        split(&mut config, &inherits_values, num_filaments + 1)?;
        let machine_name = text(&config, "printer_settings_id");
        self.printers.load_external_preset(path, &machine_name, &config, &project_different_keys(&different_values[num_filaments + 1]), true, "")?;
        // Resets an edited process to the project's empty list when its local list leaves out the project's printer.
        if !states_compatible_printers
            && self.prints.current_is_dirty()?
            && !is_compatible_with_printer(self.prints.get_edited_preset(), self.printers.get_edited_preset())
        {
            strings_mut(&mut self.prints.get_edited_preset_mut().config, "compatible_printers")?.clear();
        }

        // 3) Now load the filaments. If there are multiple filament presets, split them and load them.
        strings_mut(&mut config, "filament_settings_id")?.resize(num_filaments, String::new());
        for i in 0..num_filaments {
            let name = if inherits_values[i + 1].is_empty() { &mut strings_mut(&mut config, "filament_settings_id")?[i] } else { &mut inherits_values[i + 1] };
            convert_filament_preset_name(&machine_name, name);
        }
        let filament_names = config.strings("filament_settings_id").to_vec();
        if num_filaments <= 1 {
            split(&mut config, &inherits_values, 1)?;
            let different_keys = project_different_keys(&different_values[1]);
            self.filament_presets = vec![self.filaments.load_external_preset(path, &filament_names[0], &config, &different_keys, true, &filament_ids[0])?];
        } else {
            // Split the filament presets, load each of them separately.
            let default_config = self.filaments.default_preset().config.clone();
            let mut configs = vec![default_config.clone(); num_filaments];
            // loop through options and scatter them into configs.
            for key in default_config.keys() {
                let per_variant = process_multi_extruder && FILAMENT_OPTIONS_WITH_VARIANT.contains(key.as_str());
                if let Some(joined) = config.option_mut(&key, false)?.and_then(|opt| opt.as_vector_base_mut()).filter(|_| per_variant) {
                    if joined.size() != extruder_variant_count {
                        joined.resize(extruder_variant_count, None)?;
                    }
                }
                let Some(other_opt) = config.option(&key) else { continue };
                if other_opt.is_scalar() {
                    for cfg in &mut configs {
                        cfg.option_mut(&key, false)?.expect("an option of the default preset").set(other_opt)?;
                    }
                } else if key != "compatible_printers" && key != "compatible_prints" {
                    for (i, cfg) in configs.iter_mut().enumerate() {
                        let dst = cfg.option_mut(&key, false)?.and_then(|opt| opt.as_vector_base_mut()).expect("a list of the default preset");
                        if per_variant {
                            let start = filament_variant_index[i];
                            let next_index = filament_variant_index.get(i + 1).copied().unwrap_or(extruder_variant_count);
                            dst.set_range(other_opt, start, next_index.wrapping_sub(start))?;
                        } else if !filament_dev_splitter.split(&key, other_opt, i, dst)? {
                            dst.set_at(other_opt, 0, i)?;
                        }
                    }
                }
            }
            // Load the configs into this->filaments and make them active.
            // To avoid incorrect selection of the first filament preset (means a value of Preset->m_idx_selected)
            // in a case when next added preset take a place of previosly selected preset,
            // we should add presets from last to first
            self.filament_presets = vec![String::new(); num_filaments];
            for (i, mut cfg) in configs.into_iter().enumerate().rev() {
                split(&mut cfg, &inherits_values, i + 1)?;
                // Load all filament presets, but only select the first one in the preset dialog.
                let different_keys = project_different_keys(&different_values[i + 1]);
                self.filament_presets[i] = self.filaments.load_external_preset(path, &filament_names[i], &cfg, &different_keys, i == 0, &filament_ids[i])?;
            }
        }

        // Load the project config values.
        self.project_config.apply_only(&config, &PROJECT_OPTIONS.map(str::to_owned), true)?;
        // Older projects inherit one-element mixed defaults, regardless of their filament count.
        resize_mixed_filament_metadata(&mut self.project_config, num_filaments, num_filaments)?;

        self.update_multi_material_filament_presets()?;
        // The call above does not resize the colour and map arrays, which must match filament_presets.
        if self.filament_presets.len() > self.project_config.strings("filament_colour").len() {
            self.set_num_filaments(self.filament_presets.len(), "")?;
        }
        Ok(())
    }

    /// `int PresetBundle::get_printer_extruder_count() const`
    fn get_printer_extruder_count(&self) -> usize {
        self.printers.get_edited_preset().config.floats("nozzle_diameter").len()
    }

    /// PresetBundle.cpp:5629-5634 `size_t PresetBundle::min_filament_count() const`
    fn min_filament_count(&self) -> usize {
        if self.printers.get_edited_preset().config.boolean("single_extruder_multi_material") {
            1
        } else {
            self.get_printer_extruder_count()
        }
    }

    /// PresetBundle.cpp `void PresetBundle::update_compatible(PresetSelectCompatibleType::Never)`: which processes suit the
    /// printer, and which filaments the printer and the process.
    pub fn update_compatible(&mut self) -> CfgResult<()> {
        let printer = self.printers.get_edited_preset().for_lists();
        preset_list::update_compatible(self.prints.list()?, printer, None, PARENT_EXCLUDES);
        preset_list::update_compatible(self.filaments.list()?, printer, Some(self.prints.get_edited_preset().for_lists()), PARENT_EXCLUDES);
        Ok(())
    }

    pub fn project_config_mut(&mut self) -> &mut DynamicPrintConfig {
        &mut self.project_config
    }

    /// PresetBundle.cpp:4533-4584 `void PresetBundle::set_num_filaments(unsigned int n, std::string new_color)` without mixed
    /// filaments among those before; an empty `new_color` is none.
    pub fn set_num_filaments(&mut self, n: usize, new_color: &str) -> CfgResult<()> {
        let last = self.filament_presets.last().cloned().unwrap_or_default();
        self.filament_presets.resize(n, last);
        let project_config = &mut self.project_config;
        let old_slot_count = project_config.strings("filament_colour").len();
        let colours = strings_mut(project_config, "filament_colour")?;
        // `ConfigOptionVector::resize` repeats the first value.
        let first = colours.first().cloned().unwrap_or_default();
        colours.resize(n, first);
        let colours = colours.clone();
        *strings_mut(project_config, "filament_multi_colour")? = colours;
        project_config.option_mut("filament_colour_type", true)?.and_then(|opt| opt.as_vector_base_mut()).map_or(Ok(()), |opt| opt.resize(n, None))?;
        for (key, value) in [("filament_map", 1), ("filament_nozzle_map", 0), ("filament_volume_map", 0 /* nvtStandard */)] {
            let mut values = project_config.ints(key).to_vec();
            values.resize(n, value);
            project_config.set_key_value(key, Box::new(ConfigOptionInts::from_values(values)));
        }
        resize_mixed_filament_metadata(project_config, old_slot_count, n)?;
        if !new_color.is_empty() {
            for (key, value) in [("filament_colour", new_color), ("filament_multi_colour", new_color), ("filament_colour_type", "1")] {
                strings_mut(project_config, key)?.iter_mut().skip(old_slot_count).for_each(|slot| *slot = value.to_owned());
            }
        }
        self.update_multi_material_filament_presets()
    }

    /// PresetBundle.cpp:8844-8918 `void PresetBundle::update_multi_material_filament_presets(size_t to_delete_filament_id)` with no
    /// filament to delete.
    pub fn update_multi_material_filament_presets(&mut self) -> CfgResult<()> {
        let min_filaments = self.min_filament_count();
        if let Some(last) = self.filament_presets.last().filter(|_| min_filaments > self.filament_presets.len()).cloned() {
            // Append the rest of filament presets.
            self.filament_presets.resize(min_filaments, last);
        }
        let num_filaments = self.filament_presets.len();
        let nozzle_nums = self.get_printer_extruder_count();
        let project_config = &mut self.project_config;

        // Now verify if flush_volumes_matrix has proper size (it is used to deduce number of extruders in wipe tower generator):
        let old_matrix = project_config.floats("flush_volumes_matrix").to_vec();
        let mut f_multiplier = project_config.floats("flush_multiplier").to_vec();
        let old_nozzle_nums = f_multiplier.len();
        let old_number_of_filaments =
            old_matrix.len().checked_div(old_nozzle_nums).map_or(0, |size| ((size as f64).sqrt() + libslic3r::libslic3r::EPSILON) as usize);
        let floats = |values| Box::new(libslic3r::config::ConfigOptionFloats::from_values(values));
        if old_nozzle_nums != nozzle_nums {
            f_multiplier.resize(nozzle_nums, 1.);
            project_config.set_key_value("flush_multiplier", floats(f_multiplier));
        }
        if old_matrix.len() != num_filaments * num_filaments * nozzle_nums {
            // First verify if purging volumes presets for each extruder matches number of extruders
            let mut filaments = project_config.floats("flush_volumes_vector").to_vec();
            while filaments.len() < 2 * num_filaments {
                // copy the values from the first extruder
                filaments.push(if filaments.len() > 1 { filaments[0] } else { 140. });
                filaments.push(if filaments.len() > 1 { filaments[1] } else { 140. });
            }
            while filaments.len() > 2 * num_filaments {
                filaments.pop();
                filaments.pop();
            }
            let old_matrix_size = old_number_of_filaments * old_number_of_filaments;
            let mut new_matrix = Vec::with_capacity(num_filaments * num_filaments * nozzle_nums);
            for nozzle_id in 0..nozzle_nums {
                for i in 0..num_filaments {
                    for j in 0..num_filaments {
                        // Orca: only copy from old_matrix when the old layout actually has data
                        // for this nozzle slot; otherwise initialize from the per-filament
                        // flush volumes the same way the (i,j) out-of-range branch does.
                        new_matrix.push(if i < old_number_of_filaments && j < old_number_of_filaments && nozzle_id < old_nozzle_nums {
                            old_matrix[i * old_number_of_filaments + j + old_matrix_size * nozzle_id]
                        } else if i == j {
                            0.
                        } else {
                            filaments[2 * i] + filaments[2 * j + 1]
                        });
                    }
                }
            }
            project_config.set_key_value("flush_volumes_vector", floats(filaments));
            project_config.set_key_value("flush_volumes_matrix", floats(new_matrix));
        }
        Ok(())
    }

    /// PresetBundle.cpp:5744-6052 `DynamicPrintConfig PresetBundle::full_fff_config(bool apply_extruder = false, …) const`
    pub fn full_config(&mut self) -> CfgResult<DynamicPrintConfig> {
        let mut out = DynamicPrintConfig::new();
        out.apply(static_print_config_defaults("FullPrintConfig"), false)?;
        out.apply(&self.prints.get_edited_preset().config, false)?;
        // Add the default filament preset to have the "filament_preset_id" defined.
        out.apply(&self.filaments.default_preset().config, false)?;
        out.apply(&self.printers.get_edited_preset().config, false)?;
        out.apply(&self.project_config, false)?;

        let num_filaments = self.filament_presets.len();
        let mut filament_maps = out.ints("filament_map").to_vec();
        // in some middle state, they may be different
        filament_maps.resize(num_filaments, 1);

        // Collect the "compatible_printers_condition" and "inherits" values over all presets (print, filaments, printers) into a single vector.
        let print = self.prints.get_edited_preset().clone();
        let mut compatible_printers_condition = vec![print.condition("compatible_printers_condition")];
        let mut compatible_prints_condition = Vec::new();
        let mut inherits = vec![print.inherits()];
        let mut filament_ids = Vec::new();
        let print_compatible_printers = if print.config.has("compatible_printers") { print.config.strings("compatible_printers").to_vec() } else { Vec::new() };
        // BBS: add logic for settings check between different system presets
        let different = |edited: &Preset, parent: Option<Preset>| -> CfgResult<String> {
            let Some(parent) = parent else { return Ok(String::new()) };
            Ok(escape_strings_cstyle(&PresetCollection::dirty_options_without_option_list(edited, &parent, &IGNORE_SETTINGS_LIST)?))
        };
        let parent = self.prints.get_selected_preset_parent()?;
        let mut different_settings = vec![different(&print, parent)?];

        let find = |filaments: &mut PresetCollection, name: &str, real: bool| -> CfgResult<Preset> {
            filaments.find_preset(name, real)?.ok_or_else(|| ConfigurationError::new(format!("filament preset '{name}' not found")))
        };
        if num_filaments <= 1 {
            let filament = self.filaments.get_edited_preset().clone();
            out.apply(&filament.config, false)?;
            compatible_printers_condition.push(filament.condition("compatible_printers_condition"));
            compatible_prints_condition.push(filament.condition("compatible_prints_condition"));
            inherits.push(find(&mut self.filaments, &self.filament_presets[0], false)?.inherits());
            let parent = self.filaments.get_selected_preset_parent()?;
            different_settings.push(different(&filament, parent)?);
            filament_ids.push(filament.filament_id);

            let mut filament_self_indice = out.ints("filament_self_index").to_vec();
            filament_self_indice.resize(out.strings("filament_extruder_variant").len(), 1);
            out.set_key_value("filament_self_index", Box::new(ConfigOptionInts::from_values(filament_self_indice)));
        } else {
            // Retrieve filament presets and build a single config object for them.
            // Here this->filaments.find_preset() returns the edited copy of the preset if active.
            let mut filament_temp_configs = Vec::with_capacity(num_filaments);
            for name in &self.filament_presets {
                let mut preset = find(&mut self.filaments, name, false)?;
                compatible_printers_condition.push(preset.condition("compatible_printers_condition"));
                compatible_prints_condition.push(preset.condition("compatible_prints_condition"));
                let filament_inherits = preset.inherits();
                let parent = if preset.is_system || preset.is_default {
                    // use the real preset
                    self.filaments.find_preset(&preset.name, true)?
                } else if !filament_inherits.is_empty() {
                    self.filaments.find_preset(&filament_inherits, true)?
                } else {
                    None
                };
                inherits.push(filament_inherits);
                let mut dirty_options = parent.map_or(Ok(Vec::new()), |parent| diff(&preset.config, &parent.config))?;
                dirty_options.retain(|key| !IGNORE_SETTINGS_LIST.contains(&key.as_str()));
                different_settings.push(escape_strings_cstyle(&dirty_options));
                filament_ids.push(std::mem::take(&mut preset.filament_id));
                fill_empty_filament_dev_options(&mut preset.config)?;
                filament_temp_configs.push(preset.config);
            }

            // loop through options and apply them to the resulting config.
            for key in self.filaments.default_preset().config.keys() {
                if key == "compatible_prints" || key == "compatible_printers" {
                    continue;
                }
                // Get a destination option.
                let opt_dst = out.option_mut(&key, false)?.expect("an option of the default preset");
                if opt_dst.is_scalar() {
                    // Get an option, do not create if it does not exist.
                    if let Some(opt_src) = filament_temp_configs[0].option(&key) {
                        opt_dst.set(opt_src)?;
                    }
                    continue;
                }
                for (i, config) in filament_temp_configs.iter().enumerate() {
                    let filament_option = config.option(&key).ok_or_else(|| ConfigurationError::new(format!("a filament preset has no {key}")))?;
                    if i == 0 {
                        opt_dst.set(filament_option)?;
                    } else {
                        opt_dst.as_vector_base_mut().expect("an option that is no scalar is a list").append(filament_option)?;
                    }
                }
            }

            // append filament_self_index
            let variants_of = |config: &DynamicPrintConfig| vector_of(config, "filament_extruder_variant").map_or(0, |opt| opt.size());
            let filament_self_indice = filament_temp_configs.iter().enumerate().flat_map(|(i, config)| vec![i as i32 + 1; variants_of(config)]).collect();
            out.set_key_value("filament_self_index", Box::new(ConfigOptionInts::from_values(filament_self_indice)));
            store_filament_dev_value_counts(&mut out, &filament_temp_configs);
        }

        // Don't store the "compatible_printers_condition" for the printer profile, there is none.
        let printer = self.printers.get_edited_preset().clone();
        inherits.push(printer.inherits());
        let parent = self.printers.get_selected_preset_parent()?;
        different_settings.push(different(&printer, parent)?);

        // These value types clash between the print and filament profiles. They should be renamed.
        for key in ["compatible_prints", "compatible_prints_condition", "compatible_printers", "compatible_printers_condition", "inherits", "different_settings_to_system"] {
            out.erase(key);
        }
        let max = num_filaments as i32;
        let mut clamped = |key: &str, clamp: &dyn Fn(i32) -> i32| {
            let value = out.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionInt>()).map_or(0, |opt| clamp(opt.value));
            out.set_key_value(key, Box::new(ConfigOptionInt::with_value(value)));
        };
        for key in ["support_filament", "support_interface_filament", "wipe_tower_filament"] {
            clamped(key, &|value| value.clamp(0, max));
        }
        for key in [
            "outer_wall_filament_id", "inner_wall_filament_id", "sparse_infill_filament_id", "internal_solid_filament_id",
            "top_surface_filament_id", "bottom_surface_filament_id",
        ] {
            clamped(key, &|value| if value < 0 || value > max { 0 } else { value });
        }
        *string_mut(&mut out, "print_settings_id")? = self.prints.get_selected_preset_name().to_owned();
        *strings_mut(&mut out, "filament_settings_id")? = self.filament_presets.clone();
        *string_mut(&mut out, "printer_settings_id")? = self.printers.get_selected_preset_name().to_owned();
        *strings_mut(&mut out, "filament_ids")? = filament_ids;
        out.set_key_value("filament_map", Box::new(ConfigOptionInts::from_values(filament_maps)));
        // Serialize the collected "compatible_printers_condition" and "inherits" fields.
        // The vector will not be stored if all fields are empty strings.
        for (key, values) in [
            ("compatible_machine_expression_group", compatible_printers_condition),
            ("compatible_process_expression_group", compatible_prints_condition),
            ("inherits_group", inherits),
            ("different_settings_to_system", different_settings),
            ("print_compatible_printers", print_compatible_printers),
        ] {
            if values.iter().any(|value| !value.is_empty()) {
                out.set_key_value(key, Box::new(ConfigOptionStrings::from_values(values)));
            }
        }
        *strings_mut(&mut out, "extruder_ams_count")? = save_extruder_ams_count_to_string(&self.extruder_ams_counts);
        // The printer technology is that of a filament printer already: no other preset is loaded here.
        Ok(out)
    }
}
