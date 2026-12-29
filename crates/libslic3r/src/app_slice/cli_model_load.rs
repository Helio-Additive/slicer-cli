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
    // src/cli_model_load.cpp:131-132 (the front end of the pin 7aff212)
    if crate::faithful_gate("PIN_7AFF212_CLI") && !other_app_project(path).is_empty() {
        return ThreeMfKind::GeometryOnly;
    }
    ThreeMfKind::Project
}

/// src/cli_model_load.cpp:136-209 `other_app_project`, the Bambu Studio build (the other builds answer with nothing):
/// the app that saved a project this engine reads only the geometry of, or nothing.
///
/// Bambu Studio reads the settings of a 3MF only when its Application starts "BambuStudio-" (m_is_bbl_3mf,
/// bbs_3mf.cpp 4626-4631 at 7aff212; without it the importer skips project_settings.config, 2270-2281 and 2332-2334),
/// and the app then loads "geometry data and color data only" (Plater.cpp 12660-12670). A project another app saved
/// is therefore geometry here.
pub fn other_app_project(path: &Path) -> String {
    use quick_xml::events::Event;
    if crate::engine::engine().project_reader().settings_of_every_file {
        return String::new();
    }
    if !path.to_string_lossy().to_ascii_lowercase().ends_with(".3mf") {
        return String::new();
    }
    let Some(mut archive) = std::fs::File::open(path).ok().and_then(|file| zip::ZipArchive::new(file).ok()) else {
        return String::new();
    };
    let member_named = |archive: &zip::ZipArchive<std::fs::File>, wanted: &str| {
        archive.file_names().find(|name| name.replace('\\', "/").eq_ignore_ascii_case(wanted)).map(str::to_owned)
    };
    // zip_member_readable (cli_project_archive.cpp 49-68): the member decompresses with a matching CRC.
    let readable = member_named(&archive, PROJECT_SETTINGS)
        .and_then(|member| archive.by_name(&member).ok().and_then(|mut entry| std::io::copy(&mut entry, &mut std::io::sink()).ok()))
        .is_some();
    if !readable {
        return String::new();
    }
    // Read <metadata name="Application">: either quote, spaces, comments as XML has them. The model streams out of
    // the archive into the parser, which stops at the element's end or at <resources>, so the size of the meshes
    // does not matter.
    let mut name = String::new();
    if let Some(member) = member_named(&archive, "3D/3dmodel.model") {
        if let Ok(entry) = archive.by_name(&member) {
            let mut reader = quick_xml::Reader::from_reader(std::io::BufReader::new(entry));
            let mut buffer = Vec::new();
            let mut in_application = false;
            let is_application = |element: &quick_xml::events::BytesStart| {
                element.name().as_ref() == b"metadata"
                    && element.attributes().flatten().any(|attribute| {
                        attribute.key.as_ref() == b"name" && attribute.unescape_value().is_ok_and(|value| value == "Application")
                    })
            };
            loop {
                match reader.read_event_into(&mut buffer) {
                    Ok(Event::Start(element)) => {
                        if element.name().as_ref() == b"resources" {
                            break;
                        }
                        if is_application(&element) {
                            in_application = true;
                        }
                    }
                    // An element without content: its start, then its end.
                    Ok(Event::Empty(element)) => {
                        if element.name().as_ref() == b"resources" || in_application || is_application(&element) {
                            break;
                        }
                    }
                    Ok(Event::End(_)) => {
                        if in_application {
                            break;
                        }
                    }
                    Ok(Event::Text(text)) => {
                        if in_application {
                            match text.unescape() {
                                Ok(text) => name.push_str(&text),
                                Err(_) => break,
                            }
                        }
                    }
                    Ok(Event::CData(text)) => {
                        if in_application {
                            name.push_str(&String::from_utf8_lossy(&text));
                        }
                    }
                    Ok(Event::Eof) | Err(_) => break,
                    Ok(_) => {}
                }
                buffer.clear();
            }
        }
    }
    // boost::algorithm::trim_copy: `std::isspace` in the classic locale.
    let name = name.trim_matches(|c| matches!(c, ' ' | '\t' | '\n' | '\x0b' | '\x0c' | '\r'));
    if name.starts_with("BambuStudio-") {
        return String::new();
    }
    if name.is_empty() {
        "an app that does not name itself".to_owned()
    } else {
        name.to_owned()
    }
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
        // A project is one Bambu Studio saved (src/cli_model_load.cpp 131-132 at the pin 7aff212).
        let model = ("3D/3dmodel.model", r#"<model><metadata name="Application">BambuStudio-02.09.02.65</metadata><resources/></model>"#);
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

    /// src/cli_model_load.cpp 136-209: the app that saved a project, read from the model's Application metadata.
    #[test]
    fn a_project_another_app_saved_is_named() {
        let dir = tempfile::tempdir().unwrap();
        let settings = (PROJECT_SETTINGS, r#"{"printer_model": "A printer"}"#);
        let saved_by = |name: &str, model: &str| other_app_project(&archive(dir.path(), name, &[("3D/3dmodel.model", model), settings]));
        assert_eq!(saved_by("bambu.3mf", r#"<model><metadata name="Application">BambuStudio-02.09.02.65</metadata></model>"#), "");
        assert_eq!(
            saved_by("spaces.3mf", "<model><metadata name='Title'>A cube</metadata><metadata  name = 'Application' >\n  BambuStudio-01.00  </metadata></model>"),
            ""
        );
        assert_eq!(saved_by("other.3mf", r#"<model><metadata name="Application">Another slicer 2.1</metadata></model>"#), "Another slicer 2.1");
        assert_eq!(saved_by("escaped.3mf", r#"<model><metadata name="Application">A &amp; B</metadata></model>"#), "A & B");
        assert_eq!(saved_by("unnamed.3mf", "<model><resources/></model>"), "an app that does not name itself");
        assert_eq!(saved_by("empty.3mf", r#"<model><metadata name="Application"/></model>"#), "an app that does not name itself");
        // The parser stops at <resources>: what follows is not read.
        assert_eq!(
            saved_by("late.3mf", r#"<model><resources/><metadata name="Application">BambuStudio-02.09.02.65</metadata></model>"#),
            "an app that does not name itself"
        );
        // Without readable project settings there is no project to name the app of.
        assert_eq!(other_app_project(&archive(dir.path(), "geometry.3mf", &[("3D/3dmodel.model", "<model/>")])), "");
        assert_eq!(other_app_project(&dir.path().join("cube.stl")), "");
        if crate::faithful_gate("PIN_7AFF212_CLI") {
            let other = archive(dir.path(), "classified.3mf", &[("3D/3dmodel.model", r#"<model><metadata name="Application">Another slicer</metadata></model>"#), settings]);
            assert_eq!(classify_3mf(&other), ThreeMfKind::GeometryOnly);
        }
    }
}
