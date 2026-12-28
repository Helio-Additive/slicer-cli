//! PresetBundle.cpp: the engine's own presets and how a project's settings are laid over them.

pub mod import_presets;

use crate::config_access::ConfigAccess;
use crate::mixed_filament::MixedFilamentManager;
use crate::preset::{diff, normalize, remove_invalid_keys, string_mut, strings_mut, text, Preset, PresetCollection, Type};
use crate::preset_list::{self, ListedPreset, StatedPresets};
use crate::print_config::flow_variant::{is_filament_flow_variant_option, FILAMENT_FLOW_VARIANT_OPTIONS, FVT_STANDARD};
use libslic3r::config::{
    escape_strings_cstyle, unescape_strings_cstyle, CfgResult, ConfigBase, ConfigOptionEnumsGeneric, ConfigOptionFloats, ConfigOptionInt, ConfigOptionInts,
    ConfigOptionResolver, ConfigOptionString, ConfigOptionStrings, ConfigSubstitutionContext, ConfigurationError, ForwardCompatibilitySubstitutionRule,
};
use libslic3r::print_config::config_def::{static_print_config_defaults, DynamicPrintConfig};
use libslic3r::semver::Semver;
use std::cell::OnceCell;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::rc::Rc;

/// PresetBundle.cpp:201-234 `s_project_options`
#[rustfmt::skip]
pub const PROJECT_OPTIONS: [&str; 29] = [
    "flush_volumes_vector", "flush_volumes_matrix", "filament_colour", "filament_multi_colors", "filament_colour_mode", "wipe_tower_x",
    "wipe_tower_y", "wipe_tower_rotation_angle", "curr_bed_type", "filament_volume_type", "nozzle_volume_type", "filament_grouping_mode",
    "flush_multiplier", "mixed_filament_gradient_mode", "mixed_filament_height_lower_bound", "mixed_filament_height_upper_bound",
    "mixed_filament_advanced_dithering", "mixed_filament_component_bias_enabled", "mixed_filament_surface_indentation",
    "mixed_filament_region_collapse", "mixed_filament_definitions", "mixed_color_layer_height_a", "mixed_color_layer_height_b",
    "dithering_z_step_size", "dithering_local_z_mode", "dithering_local_z_whole_objects", "dithering_local_z_infill",
    "dithering_local_z_direct_multicolor", "dithering_step_painted_zones_only",
];

/// PresetBundle.cpp:2493-2496 `ignore_settings_list`
const IGNORE_SETTINGS_LIST: [&str; 4] = ["inherits", "print_settings_id", "filament_settings_id", "printer_settings_id"];

/// Preset.cpp `is_compatible_with_printer`: a filament of the library is excluded by the printer's own name alone.
const PARENT_EXCLUDES: bool = false;

/// PresetBundle.cpp:240 `PresetBundle::ORCA_FILAMENT_LIBRARY`
const ORCA_FILAMENT_LIBRARY: &str = "OrcaFilamentLibrary";

/// The names a vendor's `<vendor>.json` lists, with their files, for each kind of preset.
struct VendorProfile {
    name: String,
    files: HashMap<Type, HashMap<String, String>>,
}

/// The presets the engine ships (`PresetBundle::load_system_presets_from_json`, PresetBundle.cpp:1416-1512), read as they
/// are asked for.
///
/// The C++ loads every vendor. In the profiles the engine ships a name belongs to one preset of its kind and every vendor
/// loads whole, so neither the order of the vendors nor a vendor left out for a mistake in it can change a preset.
pub struct SystemPresets {
    dir: PathBuf,
    vendors: Vec<VendorProfile>,
    /// OrcaFilamentLibrary keeps its filaments on disk but ships an empty manifest (3303-3325): the files by their names.
    library: OnceCell<HashMap<String, String>>,
}

/// What `parse_subfile` (3441-3688) makes of one file.
struct Subfile {
    config: DynamicPrintConfig,
    filament_id: String,
    /// `instantiation`: a file without it is the parent of others only.
    instantiated: bool,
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
        Ok(Self { dir: dir.to_owned(), vendors, library: OnceCell::new() })
    }

    fn library(&self) -> &HashMap<String, String> {
        self.library.get_or_init(|| {
            let root = self.dir.join(ORCA_FILAMENT_LIBRARY);
            let mut files = HashMap::new();
            let mut folders = vec![root.join("filament")];
            while let Some(folder) = folders.pop() {
                for path in std::fs::read_dir(folder).into_iter().flatten().filter_map(|entry| Some(entry.ok()?.path())) {
                    if path.is_dir() {
                        folders.push(path);
                    } else if path.extension().is_some_and(|extension| extension == "json") {
                        let name = read_json(&path).and_then(|file| Some(file.get("name")?.as_str()?.to_owned()));
                        if let (Some(name), Some(file)) = (name, path.strip_prefix(&root).ok().and_then(Path::to_str)) {
                            files.insert(name, file.to_owned());
                        }
                    }
                }
            }
            files
        })
    }

    /// Every preset of a kind that is no parent of others alone, in the order of the collection.
    pub fn list(&self, r#type: Type) -> Vec<ListedPreset> {
        let listed = self.vendors.iter().flat_map(|vendor| vendor.files[&r#type].iter().map(|(name, file)| (vendor.name.as_str(), name, file)));
        let library = self.library().iter().filter(|_| r#type == Type::Filament).map(|(name, file)| (ORCA_FILAMENT_LIBRARY, name, file));
        let files = listed.chain(library).map(|(vendor, name, file)| (vendor.to_owned(), name.clone(), self.dir.join(vendor).join(file)));
        StatedPresets::read(files).list(r#type, crate::preset::GENERIC_FIRST, &|_, name| name.to_owned())
    }

    /// The vendor and the file of a name.
    fn file_of(&self, r#type: Type, name: &str) -> Option<(&str, &str)> {
        let listed = self.vendors.iter().find_map(|vendor| Some((vendor.name.as_str(), vendor.files[&r#type].get(name)?.as_str())));
        listed.or_else(|| Some((ORCA_FILAMENT_LIBRARY, self.library().get(name).filter(|_| r#type == Type::Filament)?.as_str())))
    }

    /// The preset of a name; `None` where the engine has none, or only a parent of others.
    pub fn load(&self, r#type: Type, name: &str) -> CfgResult<Option<Preset>> {
        let Some((vendor, file)) = self.file_of(r#type, name).filter(|_| !name.is_empty()) else { return Ok(None) };
        let subfile = self.parse_subfile(r#type, vendor, file)?;
        Ok(subfile.instantiated.then(|| Preset {
            name: name.to_owned(),
            config: subfile.config,
            filament_id: subfile.filament_id,
            is_default: false,
            is_system: true,
            is_external: false,
            is_project_embedded: false,
        }))
    }

    /// PresetBundle.cpp:3441-3688 `parse_subfile`
    fn parse_subfile(&self, r#type: Type, vendor: &str, file: &str) -> CfgResult<Subfile> {
        let path = self.dir.join(vendor).join(file);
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
        let instantiated = value("instantiation") != "false" || vendor == "Template";
        let mut filament_id = value("filament_id");
        if filament_id.is_empty() && r#type == Type::Filament {
            // Some system bundles only provide setting_id for filaments.
            filament_id = value("setting_id");
        }
        let default_config = match key_values.get("inherits") {
            Some(inherits) => {
                let own = self.vendors.iter().find(|profile| profile.name == vendor).and_then(|profile| profile.files[&r#type].get(inherits));
                // A parent in the vendor's own list, else one of the filament library.
                let parent = match own {
                    Some(file) => self.parse_subfile(r#type, vendor, file)?,
                    None => {
                        let file = self.library().get(inherits).ok_or_else(|| failed(format!("Can not find inherits: {inherits}")))?;
                        self.parse_subfile(Type::Filament, ORCA_FILAMENT_LIBRARY, file)?
                    }
                };
                if filament_id.is_empty() && r#type == Type::Filament {
                    filament_id = parent.filament_id;
                }
                parent.config
            }
            None => crate::preset::default_config(r#type)?,
        };
        let mut config = default_config.clone();
        config.apply(&config_src, false)?;
        if instantiated {
            normalize(&mut config)?;
            // Configuration fields, which are misplaced into a wrong group.
            remove_invalid_keys(&mut config, &default_config);
        }
        Ok(Subfile { config, filament_id, instantiated })
    }

    /// `m_map_system_profile_renamed` (Preset.cpp:3396-3409): the preset that had `old_name` before. A preset without
    /// `renamed_from` whose name has an '@' had the name without it (PresetBundle.cpp:3661-3672). Of several, the first in
    /// the order of the names.
    pub fn renamed(&self, r#type: Type, old_name: &str) -> Option<String> {
        let listed = self.vendors.iter().flat_map(|vendor| vendor.files[&r#type].iter().map(|(name, file)| (name, vendor.name.as_str(), file)));
        let library = self.library().iter().filter(|_| r#type == Type::Filament).map(|(name, file)| (name, ORCA_FILAMENT_LIBRARY, file));
        let had_name = |(name, vendor, file): &(&String, &str, &String)| {
            let without_at = name.split_once('@').is_some_and(|(alias, rest)| old_name.strip_prefix(alias) == Some(rest));
            let text = std::fs::read_to_string(self.dir.join(vendor).join(file)).unwrap_or_default();
            if !without_at && !text.contains("\"renamed_from\"") {
                return false;
            }
            let Some(root) = parse_json(&text) else { return false };
            let mut renamed_from = Vec::new();
            if let Some(stated) = root.get("renamed_from").and_then(|value| value.as_str()) {
                unescape_strings_cstyle(stated, &mut renamed_from);
            }
            root.get("instantiation").and_then(|value| value.as_str()) != Some("false")
                && if renamed_from.is_empty() { without_at } else { renamed_from.iter().any(|name| name == old_name) }
        };
        listed.chain(library).filter(had_name).map(|(name, ..)| name).min().cloned()
    }
}

pub fn read_json(path: &Path) -> Option<serde_json::Value> {
    parse_json(&std::fs::read_to_string(path).ok()?)
}

/// The byte order mark some of the profiles start with is no part of the text.
pub fn parse_json(text: &str) -> Option<serde_json::Value> {
    serde_json::from_str(text.trim_start_matches('\u{feff}')).ok()
}

/// PresetBundle.hpp `class PresetBundle`, what the load of a project uses of it.
pub struct PresetBundle {
    pub prints: PresetCollection,
    pub filaments: PresetCollection,
    pub printers: PresetCollection,
    pub filament_presets: Vec<String>,
    project_config: DynamicPrintConfig,
}

impl PresetBundle {
    /// PresetBundle.cpp:242-306 and `load_presets` (429-482). The presets that `load_selections` picks for a program
    /// without a configuration of its own do not count: a project's replace them.
    pub fn new(profiles_dir: &Path) -> CfgResult<Self> {
        let system = SystemPresets::new(profiles_dir).map_err(|e| ConfigurationError::new(format!("{}: {e}", profiles_dir.display())))?;
        let system = Rc::new(system);
        let mut project_config = DynamicPrintConfig::new();
        project_config.apply_only(static_print_config_defaults("FullPrintConfig"), &PROJECT_OPTIONS.map(str::to_owned), false)?;
        // PresetBundle.cpp:1857-1859 (`load_selections`): the colour of the one filament selected without a configuration.
        for key in ["filament_colour", "filament_multi_colors"] {
            project_config.set_key_value(key, Box::new(ConfigOptionStrings::from_values(vec!["#26A69A".to_owned()])));
        }
        ensure_filament_color_fields_aligned(&mut project_config)?;
        Ok(Self {
            prints: PresetCollection::new(Type::Print, system.clone())?,
            filaments: PresetCollection::new(Type::Filament, system.clone())?,
            printers: PresetCollection::new(Type::Printer, system)?,
            filament_presets: Vec::new(),
            project_config,
        })
    }

    /// PresetBundle.cpp:2863-3150 `void PresetBundle::load_config_file_config(name_or_path, is_external = true, config, file_version)`,
    /// which `load_config_model` calls.
    pub fn load_config_model(&mut self, path: &str, mut config: DynamicPrintConfig, file_version: &Semver) -> CfgResult<()> {
        let clear_compatible_printers = |config: &mut DynamicPrintConfig| -> CfgResult<()> {
            if config.has("compatible_printers") {
                strings_mut(config, "compatible_printers")?.clear();
            }
            Ok(())
        };
        clear_compatible_printers(&mut config)?;

        // use filament_colour insteadof filament_settings_id, filament_settings_id sometimes is not generated
        let num_filaments = config.strings("filament_colour").len();

        // Newer 3MF files store flow-aware filament options as concatenated per-filament segments. Legacy files do not
        // contain the table and retain the original one-value-per-filament layout.
        let step_sizes = config.option("filament_flow_step_size").map(|_| config.ints("filament_flow_step_size")).filter(|sizes| sizes.len() == num_filaments);
        let has_filament_flow_segments = step_sizes.is_some();
        let filament_flow_step_sizes: Vec<usize> = step_sizes.map_or(vec![1; num_filaments], |sizes| sizes.iter().map(|&size| size.max(1) as usize).collect());
        let mut flow_total_size = 0;
        let mut filament_flow_segment_starts = Vec::with_capacity(num_filaments);
        for size in &filament_flow_step_sizes {
            filament_flow_segment_starts.push(flow_total_size);
            flow_total_size += size;
        }
        // filament_flow_step_size describes the composed config only.
        config.erase("filament_flow_step_size");

        // These values will be distributed into their particular presets when loading.
        let mut taken = |key: &str, size: usize| -> CfgResult<Vec<String>> {
            let mut values = std::mem::take(strings_mut(&mut config, key)?);
            values.resize(size, String::new());
            Ok(values)
        };
        let compatible_printers_condition_values = taken("compatible_machine_expression_group", num_filaments + 2)?;
        let compatible_prints_condition_values = taken("compatible_process_expression_group", num_filaments)?;
        let inherits_values = taken("inherits_group", num_filaments + 2)?;
        let filament_ids = taken("filament_ids", num_filaments)?;
        let different_values = taken("different_settings_to_system", num_filaments + 2)?;
        let print_compatible_printers = std::mem::take(strings_mut(&mut config, "print_compatible_printers")?);
        string_mut(&mut config, "default_print_profile")?;
        strings_mut(&mut config, "default_filament_profile")?;

        let different_keys = |idx: usize| {
            let mut keys = Vec::new();
            unescape_strings_cstyle(&different_values[idx], &mut keys);
            keys.into_iter().chain(IGNORE_SETTINGS_LIST.map(str::to_owned)).collect::<BTreeSet<_>>()
        };
        // First load the print and printer presets.
        let split = |config: &mut DynamicPrintConfig, idx: usize| -> CfgResult<()> {
            // Split the "compatible_printers_condition" and "inherits" values one by one from a single vector to the presets.
            string_mut(config, "inherits")?.clone_from(&inherits_values[idx]);
            string_mut(config, "compatible_printers_condition")?.clone_from(&compatible_printers_condition_values[idx]);
            if let Some(condition) = idx.checked_sub(1).and_then(|idx| compatible_prints_condition_values.get(idx)) {
                string_mut(config, "compatible_prints_condition")?.clone_from(condition);
            }
            Ok(())
        };
        if !print_compatible_printers.is_empty() {
            *strings_mut(&mut config, "compatible_printers")? = print_compatible_printers;
        }
        split(&mut config, 0)?;
        self.prints.load_external_preset(path, &text(&config, "print_settings_id"), &config, &different_keys(0), true, file_version, "")?;
        clear_compatible_printers(&mut config)?;
        split(&mut config, num_filaments + 1)?;
        let printer = text(&config, "printer_settings_id");
        self.printers.load_external_preset(path, &printer, &config, &different_keys(num_filaments + 1), true, file_version, "")?;

        // 3) Now load the filaments. If there are multiple filament presets, split them and load them.
        strings_mut(&mut config, "filament_settings_id")?.resize(num_filaments, String::new());
        let old_filament_profile_names = config.strings("filament_settings_id").to_vec();
        if num_filaments <= 1 {
            split(&mut config, 1)?;
            let name = old_filament_profile_names.first().map_or("", String::as_str);
            let id = filament_ids.first().map_or("", String::as_str);
            let loaded = self.filaments.load_external_preset(path, name, &config, &different_keys(1), true, file_version, id)?;
            self.filament_presets = vec![loaded];
        } else {
            // Split the filament presets, load each of them separately.
            let default_config = &self.filaments.default_preset().config;
            let mut configs = vec![default_config.clone(); num_filaments];
            // loop through options and scatter them into configs.
            for key in default_config.keys() {
                let Some(other_opt) = config.option(&key) else { continue };
                if other_opt.is_scalar() {
                    for cfg in &mut configs {
                        cfg.option_mut(&key, false)?.expect("an option of the default preset").set(other_opt)?;
                    }
                } else if key != "compatible_printers" && key != "compatible_prints" {
                    let uses_flow_variant_segment = has_filament_flow_segments
                        && (is_filament_flow_variant_option(&key) || key == "filament_flow_support")
                        && other_opt.as_vector_base().is_some_and(|other| other.size() == flow_total_size);
                    for (i, cfg) in configs.iter_mut().enumerate() {
                        let dst = cfg.option_mut(&key, false)?.and_then(|opt| opt.as_vector_base_mut()).expect("a list of the default preset");
                        if uses_flow_variant_segment {
                            dst.resize(filament_flow_step_sizes[i], None)?;
                            for variant_idx in 0..filament_flow_step_sizes[i] {
                                dst.set_at(other_opt, variant_idx, filament_flow_segment_starts[i] + variant_idx)?;
                            }
                        } else {
                            dst.set_at(other_opt, 0, i)?;
                        }
                    }
                }
            }
            // Load the configs into this->filaments and make them active.
            // To avoid incorrect selection of the first filament preset
            // in a case when next added preset take a place of previosly selected preset,
            // we should add presets from last to first
            self.filament_presets = vec![String::new(); num_filaments];
            for (i, mut cfg) in configs.into_iter().enumerate().rev() {
                split(&mut cfg, i + 1)?;
                // Load all filament presets, but only select the first one in the preset dialog.
                self.filament_presets[i] = self.filaments.load_external_preset(
                    path,
                    &old_filament_profile_names[i],
                    &cfg,
                    &different_keys(i + 1),
                    i == 0,
                    file_version,
                    &filament_ids[i],
                )?;
            }
        }

        // 4) Load the project config values (the per extruder wipe matrix etc).
        self.project_config.apply_only(&config, &PROJECT_OPTIONS.map(str::to_owned), false)?;
        ensure_filament_color_fields_aligned(&mut self.project_config)?;
        self.align_filament_volume_types(num_filaments)?;
        self.update_multi_material_filament_presets()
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

    /// PresetBundle.cpp:2206-2237 `void PresetBundle::set_num_filaments(unsigned int n, std::string new_color)`; an empty
    /// `new_color` is none.
    pub fn set_num_filaments(&mut self, n: usize, new_color: &str) -> CfgResult<()> {
        let old_filament_count = self.filament_presets.len();
        let last = self.filament_presets.last().cloned().unwrap_or_default();
        self.filament_presets.resize(n, last);
        let colours = strings_mut(&mut self.project_config, "filament_colour")?;
        // `ConfigOptionVector::resize` repeats the first value.
        let first = colours.first().cloned().unwrap_or_default();
        colours.resize(n, first);
        ensure_filament_color_fields_aligned(&mut self.project_config)?;
        self.align_filament_volume_types(n)?;
        if old_filament_count < n && !new_color.is_empty() {
            for key in ["filament_colour", "filament_multi_colors"] {
                strings_mut(&mut self.project_config, key)?.iter_mut().skip(old_filament_count).for_each(|slot| *slot = new_color.to_owned());
            }
            ensure_filament_color_fields_aligned(&mut self.project_config)?;
        }
        self.update_multi_material_filament_presets()
    }

    /// PresetBundle.cpp:193-197 `EnsureFilamentVolumeTypesAligned`
    fn align_filament_volume_types(&mut self, num_filaments: usize) -> CfgResult<()> {
        if let Some(volume_types) = self.project_config.option_mut("filament_volume_type", true)?.and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionEnumsGeneric>()) {
            volume_types.values.resize(num_filaments.max(1), FVT_STANDARD);
        }
        Ok(())
    }

    /// PresetBundle.cpp:3762-3920 `void PresetBundle::update_multi_material_filament_presets(size_t to_delete_filament_id, size_t old_num_filaments)`
    /// with no filament to delete.
    pub fn update_multi_material_filament_presets(&mut self) -> CfgResult<()> {
        let num_filaments = self.filament_presets.len();
        let project_config = &mut self.project_config;
        // Now verify if flush_volumes_matrix has proper size (it is used to deduce number of extruders in wipe tower generator):
        let old_matrix = project_config.floats("flush_volumes_matrix").to_vec();
        let old_number_of_filaments = ((old_matrix.len() as f64).sqrt() + 1e-4 /* EPSILON */) as usize;
        if num_filaments != old_number_of_filaments {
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
            let mut new_matrix = Vec::with_capacity(num_filaments * num_filaments);
            for i in 0..num_filaments {
                for j in 0..num_filaments {
                    // append the value for this pair from the old matrix (if it's there):
                    new_matrix.push(if i < old_number_of_filaments && j < old_number_of_filaments {
                        old_matrix[i * old_number_of_filaments + j]
                    } else if i == j {
                        0.
                    } else {
                        filaments[2 * i] + filaments[2 * j + 1] // so it matches new extruder volumes
                    });
                }
            }
            project_config.set_key_value("flush_volumes_vector", Box::new(ConfigOptionFloats::from_values(filaments)));
            project_config.set_key_value("flush_volumes_matrix", Box::new(ConfigOptionFloats::from_values(new_matrix)));
        }

        // Keep project colours aligned to physical filaments, then regenerate mixed
        // (virtual) entries from the physical set only.
        strings_mut(project_config, "filament_colour")?.resize(num_filaments, "#26A69A".to_owned());
        ensure_filament_color_fields_aligned(project_config)?;
        // The settings of the mixed filaments: the project has every one of them; a text it leaves empty is the process'.
        let print_cfg = &mut self.prints.get_edited_preset_mut().config;
        let mut definitions = text(project_config, "mixed_filament_definitions");
        if definitions.is_empty() {
            definitions = text(print_cfg, "mixed_filament_definitions");
        }
        let lower_bound = (project_config.float("mixed_filament_height_lower_bound") as f32).max(0.01);
        let upper_bound = (project_config.float("mixed_filament_height_upper_bound") as f32).max(lower_bound);
        let mut mixed_filaments = MixedFilamentManager::default();
        mixed_filaments.auto_generate(num_filaments);
        mixed_filaments.clear_custom_entries();
        mixed_filaments.load_custom_entries(&definitions, num_filaments);
        mixed_filaments.apply_gradient_settings(
            i32::from(project_config.boolean("mixed_filament_gradient_mode")),
            lower_bound,
            upper_bound,
            project_config.boolean("mixed_filament_advanced_dithering"),
        );
        let serialized = mixed_filaments.serialize_custom_entries();
        for config in [print_cfg, project_config] {
            config.set_key_value("mixed_filament_definitions", Box::new(ConfigOptionString::with_value(serialized.clone())));
        }
        Ok(())
    }

    /// PresetBundle.cpp:2468-2472, 2498-2786 `DynamicPrintConfig PresetBundle::full_fff_config() const`
    pub fn full_config(&mut self) -> CfgResult<DynamicPrintConfig> {
        let mut out = DynamicPrintConfig::new();
        out.apply(static_print_config_defaults("FullPrintConfig"), false)?;
        out.apply(&self.prints.get_edited_preset().config, false)?;
        // Add the default filament preset to have the "filament_preset_id" defined.
        out.apply(&self.filaments.default_preset().config, false)?;
        out.apply(&self.printers.get_edited_preset().config, false)?;
        out.apply(&self.project_config, false)?;

        let num_filaments = self.filament_presets.len();
        // Collect the "compatible_printers_condition" and "inherits" values over all presets (print, filaments, printers) into a single vector.
        let print = self.prints.get_edited_preset().clone();
        let mut compatible_printers_condition = vec![print.condition("compatible_printers_condition")];
        let mut compatible_prints_condition = Vec::new();
        let mut inherits = vec![print.inherits()];
        let mut filament_ids = Vec::new();
        let print_compatible_printers = if print.config.has("compatible_printers") { print.config.strings("compatible_printers").to_vec() } else { Vec::new() };
        // settings check between different system presets
        let different = |edited: &Preset, parent: Option<Preset>| -> CfgResult<String> {
            let Some(parent) = parent else { return Ok(String::new()) };
            Ok(escape_strings_cstyle(&PresetCollection::dirty_options_without_option_list(edited, &parent, &IGNORE_SETTINGS_LIST)?))
        };
        let parent = self.prints.get_selected_preset_parent()?;
        let mut different_settings = vec![different(&print, parent)?];

        if num_filaments <= 1 {
            let filament = self.filaments.get_edited_preset().clone();
            out.apply(&filament.config, false)?;
            // The composed config keeps ALL declared variants (ordered by the preset's filament_flow_support).
            let flow_step_size = flow_step_size(&filament.config);
            for key in FILAMENT_FLOW_VARIANT_OPTIONS.into_iter().chain(["filament_flow_support"]) {
                if let Some(dst) = out.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()).filter(|dst| dst.size() != flow_step_size) {
                    dst.resize(flow_step_size, None)?;
                }
            }
            out.set_key_value("filament_flow_step_size", Box::new(ConfigOptionInts::from_values(vec![flow_step_size as i32])));

            compatible_printers_condition.push(filament.condition("compatible_printers_condition"));
            compatible_prints_condition.push(filament.condition("compatible_prints_condition"));
            let name = self.filament_presets[0].clone();
            inherits.push(self.filaments.find_preset(&name, false)?.map(Preset::inherits).unwrap_or_default());
            filament_ids.push(filament.filament_id.clone());
            let parent = self.filaments.get_selected_preset_parent()?;
            different_settings.push(different(&filament, parent)?);
        } else {
            // Retrieve filament presets and build a single config object for them. find_preset() returns the edited copy of the
            // preset if active.
            let mut filaments = Vec::with_capacity(num_filaments);
            for name in &self.filament_presets {
                let preset = self.filaments.find_preset(name, false)?.expect("a filament the project loaded");
                filaments.push(preset.clone());
            }
            for preset in &filaments {
                compatible_printers_condition.push(preset.condition("compatible_printers_condition"));
                compatible_prints_condition.push(preset.condition("compatible_prints_condition"));
                let filament_inherits = preset.inherits();
                filament_ids.push(preset.filament_id.clone());
                let parent = if preset.is_system || preset.is_default {
                    // use the real preset
                    self.filaments.find_preset(&preset.name, true)?.cloned()
                } else if !filament_inherits.is_empty() {
                    self.filaments.find_preset(&filament_inherits, true)?.cloned()
                } else {
                    None
                };
                inherits.push(filament_inherits);
                let dirty_options = match parent {
                    Some(parent) => diff(&preset.config, &parent.config)?.into_iter().filter(|key| !IGNORE_SETTINGS_LIST.contains(&key.as_str())).collect(),
                    None => Vec::new(),
                };
                different_settings.push(escape_strings_cstyle(&dirty_options));
            }

            let flow_step_sizes: Vec<usize> = filaments.iter().map(|preset| flow_step_size(&preset.config)).collect();
            // loop through options and apply them to the resulting config.
            for key in self.filaments.default_preset().config.keys() {
                if key == "compatible_prints" || key == "compatible_printers" {
                    continue;
                }
                let sources = filaments.iter().map(|preset| preset.config.option(&key));
                // Get a destination option.
                let opt_dst = out.option_mut(&key, false)?.expect("an option of the default preset");
                if opt_dst.is_scalar() {
                    if let Some(opt_src) = filaments[0].config.option(&key) {
                        opt_dst.set(opt_src)?;
                    }
                    continue;
                }
                let opt_vec_dst = opt_dst.as_vector_base_mut().expect("an option that is no scalar is a list");
                let per_variant = is_filament_flow_variant_option(&key) || key == "filament_flow_support";
                opt_vec_dst.resize(if per_variant { flow_step_sizes.iter().sum() } else { num_filaments }, None)?;
                let mut segment_start = 0;
                for (opt_src, &step_size) in sources.zip(&flow_step_sizes) {
                    let step_size = if per_variant { step_size } else { 1 };
                    if let Some((opt_src, source_size)) = opt_src.and_then(|opt| Some((opt, opt.as_vector_base()?.size()))).filter(|(_, size)| *size > 0) {
                        for k in 0..step_size {
                            opt_vec_dst.set_at(opt_src, segment_start + k, if k < source_size { k } else { 0 })?;
                        }
                    }
                    segment_start += step_size;
                }
            }
            let sizes = flow_step_sizes.iter().map(|&size| size as i32).collect();
            out.set_key_value("filament_flow_step_size", Box::new(ConfigOptionInts::from_values(sizes)));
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
        let clamped = |out: &mut DynamicPrintConfig, key: &str, clamp: &dyn Fn(i32) -> i32, default: i32| {
            let value = out.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionInt>()).map_or(default, |opt| clamp(opt.value));
            out.set_key_value(key, Box::new(ConfigOptionInt::with_value(value)));
        };
        for key in ["support_filament", "support_interface_filament", "wipe_tower_filament"] {
            clamped(&mut out, key, &|value| value.clamp(0, num_filaments as i32), 0);
        }
        for key in ["wall_filament", "sparse_infill_filament", "solid_infill_filament"] {
            clamped(&mut out, key, &|value| if value < 1 || value > num_filaments as i32 { 1 } else { value }, 1);
        }
        *string_mut(&mut out, "print_settings_id")? = self.prints.get_selected_preset_name().to_owned();
        *strings_mut(&mut out, "filament_settings_id")? = self.filament_presets.clone();
        *string_mut(&mut out, "printer_settings_id")? = self.printers.get_selected_preset_name().to_owned();
        *strings_mut(&mut out, "filament_ids")? = filament_ids;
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
        // The printer technology is that of a filament printer already: no other preset is loaded here.
        Ok(out)
    }
}

/// `filament_flow_support`'s number of variants, 1 where a preset declares none.
fn flow_step_size(config: &DynamicPrintConfig) -> usize {
    config.option("filament_flow_support").and_then(|opt| opt.as_vector_base()).map_or(1, |support| support.size().max(1))
}

/// PresetBundle.cpp:116-143 `void EnsureFilamentColorFieldsAligned(DynamicPrintConfig &config)`
fn ensure_filament_color_fields_aligned(config: &mut DynamicPrintConfig) -> CfgResult<()> {
    if !config.has("filament_colour") {
        return Ok(());
    }
    let colours = config.strings("filament_colour").to_vec();
    let mut modes = if config.has("filament_colour_mode") { config.ints("filament_colour_mode").to_vec() } else { Vec::new() };
    modes.resize(colours.len(), 0);
    // `FilamentColorModeFromConfig`: 0 is segments, anything else a gradient.
    modes.iter_mut().for_each(|mode| *mode = i32::from(*mode != 0));
    let multi_colors = strings_mut(config, "filament_multi_colors")?;
    let old_multi_count = multi_colors.len();
    multi_colors.resize(colours.len(), String::new());
    for (i, multi) in multi_colors.iter_mut().enumerate() {
        let segment_of_one = modes[i] == 0 && !multi.contains('|');
        if i >= old_multi_count || multi.is_empty() || segment_of_one {
            multi.clone_from(&colours[i]);
        }
    }
    config.set_key_value("filament_colour_mode", Box::new(ConfigOptionInts::from_values(modes)));
    Ok(())
}
