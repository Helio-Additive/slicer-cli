//! src/cli_model_load.cpp: what a model file is, before anything loads it.

use std::io::Read;
use std::path::Path;

/// src/cli_model_load.hpp:28-36 `enum class ThreeMfKind`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThreeMfKind {
    /// Not a `.3mf` by its name.
    NotA3mf,
    /// Missing, or not a readable archive.
    Unreadable,
    /// Geometry with no printer or print settings.
    GeometryOnly,
    /// It opens and carries `Metadata/project_settings.config` with a printer named.
    Project,
}

const PROJECT_SETTINGS: &str = "Metadata/project_settings.config";

/// src/cli_model_load.cpp:89-126 `classify_3mf`: only a `.3mf` that opens and carries the project settings is a
/// project, and a settings file that names no printer (`printer_settings_id`, `printer_model`) carries nothing to
/// slice with, so the file is geometry.
pub fn classify_3mf(path: &Path) -> ThreeMfKind {
    // boost::algorithm::iends_with(path, ".3mf")
    if !path.to_string_lossy().to_ascii_lowercase().ends_with(".3mf") {
        return ThreeMfKind::NotA3mf;
    }
    let Some(mut archive) = std::fs::File::open(path).ok().and_then(|file| zip::ZipArchive::new(file).ok()) else {
        return ThreeMfKind::Unreadable;
    };
    // mz_zip_reader_locate_file with no flags and read_zip_member (cli_project_archive.cpp 24-44) compare the
    // member's name without case, `\` read as `/`.
    let member = archive.file_names().find(|name| name.replace('\\', "/").eq_ignore_ascii_case(PROJECT_SETTINGS)).map(str::to_owned);
    let Some(member) = member else {
        return ThreeMfKind::GeometryOnly;
    };
    let mut text = String::new();
    if archive.by_name(&member).ok().and_then(|mut entry| entry.read_to_string(&mut text).ok()).is_some() {
        // Not JSON: the loader's to report.
        if let Ok(serde_json::Value::Object(settings)) = serde_json::from_str::<serde_json::Value>(&text) {
            let states = |key: &str| match settings.get(key) {
                None | Some(serde_json::Value::Null) => false,
                Some(serde_json::Value::String(value)) => !value.is_empty(),
                Some(_) => true,
            };
            if !states("printer_settings_id") && !states("printer_model") {
                return ThreeMfKind::GeometryOnly;
            }
        }
    }
    ThreeMfKind::Project
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    fn archive(dir: &Path, name: &str, members: &[(&str, &str)]) -> std::path::PathBuf {
        let path = dir.join(name);
        let mut zip = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
        for (member, text) in members {
            zip.start_file(*member, zip::write::FileOptions::default()).unwrap();
            zip.write_all(text.as_bytes()).unwrap();
        }
        zip.finish().unwrap();
        path
    }

    #[test]
    fn a_3mf_is_a_project_only_with_settings_that_name_a_printer() {
        let dir = tempfile::tempdir().unwrap();
        let model = ("3D/3dmodel.model", "<model/>");
        assert_eq!(classify_3mf(&dir.path().join("cube.stl")), ThreeMfKind::NotA3mf);
        assert_eq!(classify_3mf(&dir.path().join("missing.3mf")), ThreeMfKind::Unreadable);
        std::fs::write(dir.path().join("text.3mf"), "not an archive").unwrap();
        assert_eq!(classify_3mf(&dir.path().join("text.3mf")), ThreeMfKind::Unreadable);
        assert_eq!(classify_3mf(&archive(dir.path(), "geometry.3mf", &[model])), ThreeMfKind::GeometryOnly);
        let no_printer = r#"{"layer_height": "0.2", "printer_model": "", "printer_settings_id": null}"#;
        assert_eq!(classify_3mf(&archive(dir.path(), "no-printer.3mf", &[model, (PROJECT_SETTINGS, no_printer)])), ThreeMfKind::GeometryOnly);
        let model_named = r#"{"printer_model": "A printer"}"#;
        assert_eq!(classify_3mf(&archive(dir.path(), "model.3MF", &[model, (PROJECT_SETTINGS, model_named)])), ThreeMfKind::Project);
        let preset_named = r#"{"printer_settings_id": "A printer 0.4 nozzle"}"#;
        assert_eq!(
            classify_3mf(&archive(dir.path(), "preset.3mf", &[model, ("metadata/Project_settings.config", preset_named)])),
            ThreeMfKind::Project
        );
        assert_eq!(classify_3mf(&archive(dir.path(), "other.3mf", &[model, (PROJECT_SETTINGS, "not JSON")])), ThreeMfKind::Project);
    }
}
