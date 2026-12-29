//! src/cli_percent_widths.cpp: line widths a project states as a percentage of the nozzle, on an engine whose line widths are plain
//! numbers of millimetres. OrcaSlicer writes them as "100%", which Bambu Studio's loader reads as 100 mm; the meaning is the same, so
//! the percentage of the file's one nozzle diameter is taken. What is not one width is refused, never guessed.

use super::cli_project_archive::read_zip_member;
use super::project_load::ProjectRefusal;
use crate::config::ConfigOptionType;
use crate::locales_utils::general_format;
use anyhow::{Context, Result};
use serde_json::{json, Value};
use std::io::Write;
use std::path::{Path, PathBuf};

const PROJECT_SETTINGS: &str = "Metadata/project_settings.config";
const MODEL_SETTINGS: &str = "Metadata/model_settings.config";

/// The copy of the project with its widths in millimetres: `PercentRewrite`. The folder lives as long as this does.
pub(super) struct PercentRewrite {
    pub path: PathBuf,
    _folder: tempfile::TempDir,
}

/// What the file states of a width, and the refusals of it.
enum PercentShape {
    Plain,
    Percent(f64),
    Malformed,
}

/// cli_percent_widths.cpp:26-33: a line width the engine of this run holds as a plain number.
fn percent_line_width_is_engine_foreign(key: &str) -> bool {
    let line_width = key == "line_width" || key.strip_suffix("_line_width").is_some_and(|name| !name.is_empty());
    line_width && crate::print_config::config_def::print_config_def().options.get(key).is_some_and(|def| def.r#type == ConfigOptionType::CoFloat)
}

/// `std::stod` over the whole text, a finite number.
fn whole_number(text: &str) -> Option<f64> {
    text.trim_start().parse::<f64>().ok().filter(|value| value.is_finite())
}

fn percent_text_shape(text: &str) -> PercentShape {
    match text.trim().strip_suffix('%') {
        None => PercentShape::Plain,
        Some(number) => whole_number(number.trim()).map_or(PercentShape::Malformed, PercentShape::Percent),
    }
}

/// cli_percent_widths.cpp:55-78 `percent_json_shape`: a text, or a list of texts that must agree.
fn percent_json_shape(value: &Value) -> PercentShape {
    let entries = value.as_array().map_or(std::slice::from_ref(value), Vec::as_slice);
    let (mut agreed, mut any_plain) = (None, false);
    for entry in entries {
        match entry.as_str().map_or(PercentShape::Plain, percent_text_shape) {
            PercentShape::Malformed => return PercentShape::Malformed,
            PercentShape::Plain => any_plain = true,
            PercentShape::Percent(ratio) if agreed.is_some_and(|agreed| agreed != ratio) => return PercentShape::Malformed,
            PercentShape::Percent(ratio) => agreed = Some(ratio),
        }
    }
    match agreed {
        None => PercentShape::Plain,
        Some(_) if any_plain => PercentShape::Malformed,
        Some(ratio) => PercentShape::Percent(ratio),
    }
}

/// cli_percent_widths.cpp:80-105: the one nozzle diameter a project states, blank entries aside.
fn bound_nozzle_diameter_mm(settings: &Value) -> Option<f64> {
    let stated = settings.get("nozzle_diameter")?;
    let entries = stated.as_array().map_or(std::slice::from_ref(stated), Vec::as_slice);
    let mut diameter = None;
    for entry in entries {
        let value = match entry {
            Value::Null => continue,
            Value::Number(number) => number.as_f64()?,
            Value::String(text) if text.trim().is_empty() => continue,
            Value::String(text) => whole_number(text.trim())?,
            _ => return None,
        };
        if !value.is_finite() || value <= 0. || diameter.is_some_and(|diameter| diameter != value) {
            return None;
        }
        diameter = Some(value);
    }
    diameter
}

/// src/cli_plate_arrange.cpp:24-32 `mm_text`: a length in mm with one decimal, none where it is zero.
fn mm_text(length: f64) -> String {
    let text = format!("{length:.1}");
    text.strip_suffix(".0").map_or(text.clone(), str::to_owned)
}

fn width_text(width: f64) -> String {
    general_format(width, 10)
}

/// The width of a ratio of the nozzle, where it can be printed.
fn width_of(ratio: f64, nozzle_mm: f64) -> Option<f64> {
    Some(ratio / 100. * nozzle_mm).filter(|width| width.is_finite() && *width > 0.)
}

/// cli_percent_widths.cpp:114-150 `rewrite_metadata_percents`: the line widths objects and parts have of their own. Only the value is
/// written, every other byte stays. Without a nozzle the file is only read. The answer is whether there is a percentage.
fn rewrite_metadata_percents(xml: &mut String, nozzle_mm: Option<f64>, converted: &mut Vec<Value>) -> Result<bool, String> {
    let mut found = false;
    let mut pos = 0;
    let find = |xml: &str, text: &str, from: usize| xml[from..].find(text).map(|at| from + at);
    while let Some(start) = find(xml, "<metadata", pos) {
        let Some(end) = find(xml, ">", start) else { break };
        pos = end;
        let Some(key_at) = find(xml, "key=\"", start).filter(|at| *at <= end) else { continue };
        let Some(key_end) = find(xml, "\"", key_at + 5) else { continue };
        let key = xml[key_at + 5..key_end].to_owned();
        let Some(value_at) = find(xml, "value=\"", start).filter(|at| *at <= end) else { continue };
        if !percent_line_width_is_engine_foreign(&key) {
            continue;
        }
        let value_start = value_at + 7;
        let Some(value_end) = find(xml, "\"", value_start).filter(|at| *at <= end) else { continue };
        let value = xml[value_start..value_end].to_owned();
        let ratio = match percent_text_shape(&value) {
            PercentShape::Plain => continue,
            PercentShape::Malformed => return Err(format!("Setting '{key}' is '{value}', which is not one line width.")),
            PercentShape::Percent(ratio) => ratio,
        };
        found = true;
        let Some(nozzle_mm) = nozzle_mm else { continue };
        let width = width_of(ratio, nozzle_mm).ok_or_else(|| format!("Setting '{key}' is '{value}', which is not a printable line width."))?;
        let written = width_text(width);
        converted.push(json!({"key": key, "scope": "object", "from": value, "to_mm": width}));
        xml.replace_range(value_start..value_end, &written);
        pos = value_start + written.len();
    }
    Ok(found)
}

/// cli_load_project_archive.cpp:1131-1157: the project the loader reads, a copy where the widths were converted, with what is said
/// of it. `None`: the file stays the one to read.
pub(super) fn converted_project(input: &Path) -> Result<Option<PercentRewrite>> {
    let refused = |why: String| {
        super::emit_event(&json!({"event": "config_refused", "tag": "PercentLineWidthUnusable", "message": why}));
        anyhow::Error::new(ProjectRefusal::new(crate::utils::CLI_INVALID_VALUES_IN_3MF, &why))
    };
    let Some(widths) = percent_widths_in_mm(input).map_err(refused)? else { return Ok(None) };
    let rewrite = write_copy(input, &widths)?;
    let message = format!(
        "Converted {} line width(s) stated as a percentage of the {} mm nozzle into mm",
        widths.converted.len(),
        mm_text(widths.nozzle_mm)
    );
    super::emit_event(&json!({"event": "config_normalized", "tag": "PercentLineWidthConverted", "nozzle_diameter": widths.nozzle_mm,
        "converted": widths.converted, "message": message}));
    Ok(Some(rewrite))
}

struct WidthsInMm {
    settings: String,
    model_settings: Option<String>,
    nozzle_mm: f64,
    converted: Vec<Value>,
}

/// cli_percent_widths.cpp:155-215 `rewrite_percent_line_widths`, up to the copy; the error is the refusal.
fn percent_widths_in_mm(input: &Path) -> Result<Option<WidthsInMm>, String> {
    let Some(mut settings) = read_zip_member(input, PROJECT_SETTINGS).and_then(|text| serde_json::from_slice::<Value>(&text).ok()) else { return Ok(None) };
    let Some(stated) = settings.as_object() else { return Ok(None) };
    let mut model_settings = read_zip_member(input, MODEL_SETTINGS).and_then(|text| String::from_utf8(text).ok());
    // The keys in the order of their names, as the C++ holds them.
    let mut keys: Vec<&String> = stated.keys().filter(|key| percent_line_width_is_engine_foreign(key)).collect();
    keys.sort();
    let mut globals = Vec::new();
    for key in keys {
        match percent_json_shape(&stated[key]) {
            PercentShape::Plain => {}
            PercentShape::Malformed => return Err(format!("Setting '{key}' is {}, which is not one line width.", stated[key])),
            PercentShape::Percent(ratio) => globals.push((key.clone(), ratio)),
        }
    }
    let object_percents = match &mut model_settings {
        Some(xml) => rewrite_metadata_percents(xml, None, &mut Vec::new())?,
        None => false,
    };
    if globals.is_empty() && !object_percents {
        return Ok(None);
    }
    let Some(nozzle_mm) = bound_nozzle_diameter_mm(&settings) else {
        let first = globals.first().map_or("a per-object line width".to_owned(), |(key, _)| format!("'{key}'"));
        let nozzles = settings.get("nozzle_diameter").map_or("no nozzle diameter".to_owned(), |stated| format!("more than one nozzle diameter ({stated})"));
        return Err(format!("Setting {first} is a percentage of the nozzle, and this project states {nozzles}; a percentage cannot be turned into one width."));
    };
    let mut converted = Vec::new();
    for (key, ratio) in globals {
        let width = width_of(ratio, nozzle_mm).ok_or_else(|| format!("Setting '{key}' is {}, which is not a printable line width.", settings[&key]))?;
        converted.push(json!({"key": key, "scope": "project", "from": settings[&key], "to_mm": width}));
        settings[&key] = width_text(width).into();
    }
    if let Some(xml) = &mut model_settings {
        rewrite_metadata_percents(xml, Some(nozzle_mm), &mut converted)?;
    }
    Ok(Some(WidthsInMm { settings: format!("{settings:#}"), model_settings, nozzle_mm, converted }))
}

/// cli_percent_widths.cpp:217-260: every member as stored, the two settings members rewritten. The copy has the file's name, so that
/// `[input_filename_base]` in custom G-code is unchanged.
fn write_copy(input: &Path, widths: &WidthsInMm) -> Result<PercentRewrite> {
    let folder = tempfile::Builder::new().prefix("slicer_cli_percent-").tempdir()?;
    let path = folder.path().join(input.file_name().context("The project has no file name")?);
    let mut reader = zip::ZipArchive::new(std::fs::File::open(input).with_context(|| format!("cannot reopen {}", input.display()))?)?;
    let mut writer = zip::ZipWriter::new(std::fs::File::create(&path).with_context(|| format!("cannot write {}", path.display()))?);
    for index in 0..reader.len() {
        let member = reader.by_index_raw(index)?;
        let name = member.name().to_owned();
        let is = |known: &str| name.replace('\\', "/").eq_ignore_ascii_case(known);
        let rewritten = if is(PROJECT_SETTINGS) {
            Some(&widths.settings)
        } else {
            widths.model_settings.as_ref().filter(|_| is(MODEL_SETTINGS))
        };
        match rewritten {
            Some(text) => {
                drop(member);
                writer.start_file(name, zip::write::FileOptions::default())?;
                writer.write_all(text.as_bytes())?;
            }
            None => writer.raw_copy_file(member)?,
        }
    }
    writer.finish()?;
    Ok(PercentRewrite { path, _folder: folder })
}
