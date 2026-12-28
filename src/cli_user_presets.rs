//! The presets of a person (cli_user_presets.cpp): the parents a settings file names.

use crate::cli_named_presets::{app_title, Bundle, Kind, Refused, WholePreset};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use serde_json::Value;
use std::path::Path;

/// `collection_of`: the kind of preset a file's type names.
fn kind_of(r#type: &str) -> Option<Kind> {
    match r#type {
        "machine" => Some(Kind::Printer),
        "process" => Some(Kind::Process),
        "filament" => Some(Kind::Filament),
        _ => None,
    }
}

/// cli_user_presets.cpp:269-273 `missing_parent_sentence`
pub(crate) fn missing_parent_sentence(file: &str, preset: &str, parent: &str) -> String {
    format!(
        "{file}: preset '{preset}' inherits '{parent}', which is neither a {} system preset nor a preset given with --user-presets, so its \
         parent's settings are unknown. Give the parent's preset file with --user-presets, or set \"inherits\" to a preset --list-presets shows.",
        app_title()
    )
}

std::thread_local! {
    /// The presets of the run, loaded on the first lookup and kept.
    static PRESETS: std::cell::RefCell<Option<Option<Bundle>>> = const { std::cell::RefCell::new(None) };
}

/// cli_user_presets.cpp:499-531 `preset_full_config`: the settings of a preset as the engine loads it, also by a former name
/// and one that --user-presets gave.
pub(crate) fn preset_full_config(r#type: &str, name: &str) -> Option<DynamicPrintConfig> {
    let kind = kind_of(r#type)?;
    PRESETS.with(|presets| {
        let mut presets = presets.borrow_mut();
        let bundle = presets.get_or_insert_with(|| Bundle::load(false).ok()).as_mut()?;
        let preset: WholePreset = bundle.engine_parent(kind, name).ok().flatten()?;
        Some(preset.config)
    })
}

/// cli_named_presets.cpp:152-179 `refuse_unknown_parent`, for each settings file of a run in the order of
/// cli_startup.cpp:360-371: a parent known nowhere refuses the run before anything loads.
pub(crate) fn refuse_unknown_parents(files: &crate::cli_named_presets::ProfileFiles) -> Result<(), Refused> {
    let profiles = crate::cli_named_presets::this_engine_profiles_dir();
    let [bundle, machine, process, filament] = files;
    for (kind, file) in [machine, process, filament, bundle] {
        let Some(why) = file.and_then(|file| refuse_unknown_parent(profiles.as_deref(), file, kind)) else { continue };
        libslic3r::app_slice::emit_event(&serde_json::json!({"event": "preset_error", "tag": "PresetParentUnknown", "message": why}));
        return Err((why, libslic3r::utils::CLI_CONFIG_FILE_ERROR));
    }
    Ok(())
}

fn refuse_unknown_parent(profiles: Option<&Path>, file: &Path, kind: &str) -> Option<String> {
    // The loader reports a file that cannot be read.
    let doc = libslic3r::config::nlohmann_json::parse(&std::fs::read(file).ok()?).ok()?;
    let text = |key: &str| match doc.get(key) {
        None => Some(String::new()),
        Some(Value::String(text)) => Some(text.clone()),
        Some(_) => None,
    };
    let (name, parent) = (text("name")?, text("inherits")?);
    let r#type = crate::desktop_presets::settings_file_kind(&doc, kind)?;
    if parent.is_empty()
        || profiles.is_some_and(|profiles| crate::desktop_presets::load_bundled_system_preset(profiles, r#type, &parent, None).is_some())
        || preset_full_config(r#type, &parent).is_some()
    {
        return None;
    }
    Some(missing_parent_sentence(&file.to_string_lossy(), &name, &parent))
}
