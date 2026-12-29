//! src/cli_plate_print.cpp: what the command line says about the filaments of a plate, or refuses, between `Print::apply` and
//! `Print::validate`.

use super::engine_events::emit_event;
use crate::config::{ConfigOptionBool, ConfigOptionBools, ConfigOptionFloats, ConfigOptionInt, ConfigOptionResolver, ConfigOptionString, ConfigOptionStrings};
use crate::print_config::config_def::DynamicPrintConfig;
use crate::utils::CLI_INVALID_PARAMS;
use serde_json::json;
use std::collections::BTreeSet;

/// A plate once its settings are applied, as the checks read it.
pub struct AppliedPlate<'a> {
    /// The settings before `Print::apply` changed them.
    pub loaded: &'a DynamicPrintConfig,
    /// The settings the print runs with.
    pub config: &'a DynamicPrintConfig,
    /// The plate's objects; `None` for one object without settings of its own.
    pub model: Option<&'a crate::model::Model>,
    /// The plate's number in the records of the run: 0 when no plate was chosen.
    pub plate_id: i32,
    /// `--allow-mix-temp`
    pub allow_mix_temp: bool,
}

/// `set_outcome_failure(outcome, code, sentence); return 1;` of a check: the plate is not sliced.
#[derive(Debug, Clone)]
pub struct PlateRefusal {
    /// What `result.json` has.
    pub sentence: String,
    /// The return code of `result.json`.
    pub code: i32,
    /// What goes to stderr.
    pub text: String,
}

impl PlateRefusal {
    /// A refusal that stderr has with "Error: " before it.
    pub fn error(sentence: String) -> Self {
        Self { text: format!("Error: {sentence}"), code: CLI_INVALID_PARAMS, sentence }
    }
}

impl std::fmt::Display for PlateRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.sentence)
    }
}

impl std::error::Error for PlateRefusal {}

fn option<'a, T: 'static>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a T> {
    config.optptr(key)?.as_any().downcast_ref()
}

fn strings<'a>(config: &'a DynamicPrintConfig, key: &str) -> &'a [String] {
    option::<ConfigOptionStrings>(config, key).map_or(&[], |opt| &opt.values)
}

/// cli_plate_print.cpp:628-651: a plate that uses a filament the run does not have. `used` are the filaments of its parts and
/// paint from 1, a mixed one as those it is made of.
pub fn warn_filament_not_defined(config: &DynamicPrintConfig, plate_id: i32, used: &BTreeSet<i32>) {
    let highest = used.last().copied().unwrap_or(0);
    let defined = crate::g_code::front_end_project_filament_count(config) as i32;
    if defined == 0 || highest <= defined {
        return;
    }
    let message = format!(
        "Plate {} has parts or paint in filament {highest}, and the run has {defined}{}: the engine prints them in a filament the run has, so colours are lost. Name {highest} filaments (--filament-preset, once for each).",
        plate_id.max(1),
        if defined == 1 { " filament" } else { " filaments" }
    );
    emit_event(&json!({"event": "warning", "tag": "PlateFilamentNotDefined", "plate_id": plate_id, "filament": highest,
        "filaments_defined": defined, "message": message}));
}

/// `configure_plate_checks` of Bambu Studio's build, which checks no toolheads: its `nozzle_diameter` is of the nullable type, which
/// cli_plate_print.cpp:679 does not ask for.
pub fn warn_filaments_of_plate(plate: &AppliedPlate<'_>) -> Result<(), PlateRefusal> {
    let AppliedPlate { config, model, plate_id, .. } = *plate;
    let index = (plate_id - 1).max(0) as usize;
    let used = match model {
        Some(model) => super::arrange_plate_extruders_of_plate(model, config, index),
        None => crate::object_id::with_ids_given_back(|| {
            let mut object = crate::model::ModelObject::new_for_model();
            object.add_volume_mesh(crate::triangle_mesh::make_cube(1., 1., 1.), crate::model::ModelVolumeType::ModelPart, false);
            object.add_instance();
            let mut model = crate::model::Model::new();
            model.add_object(object);
            super::arrange_plate_extruders_of_plate(&model, config, index)
        }),
    };
    warn_filament_not_defined(config, plate_id, &real_filaments(config, used.into_iter().collect()));
    Ok(())
}

/// cli_arrange_geometry.cpp `real_filaments`: a mixed filament as the filaments it is made of.
fn real_filaments(config: &DynamicPrintConfig, used: BTreeSet<i32>) -> BTreeSet<i32> {
    use crate::filament_mixer::{expand_mixed_filaments, has_any_mixed_filament};
    let is_mixed = option::<ConfigOptionBools>(config, "filament_is_mixed").map_or(&[][..], |opt| &opt.values);
    if !has_any_mixed_filament(is_mixed) || config.optptr("filament_mixed_components").is_none() {
        return used;
    }
    let zero_based: Vec<u32> = used.into_iter().filter(|&filament| filament >= 1).map(|filament| filament as u32 - 1).collect();
    expand_mixed_filaments(&zero_based, is_mixed, strings(config, "filament_mixed_components")).into_iter().map(|filament| filament as i32 + 1).collect()
}

/// cli_plate_print.cpp:652-806: a printer with several nozzles, each with a filament of its own, prints no more filaments than
/// it has nozzles. `used` are the filaments the engine prints the plate with from 1, a mixed one as those it is made of.
pub fn check_toolheads(config: &DynamicPrintConfig, plate_id: i32, used: &BTreeSet<i32>) -> Result<(), PlateRefusal> {
    let printer_model = option::<ConfigOptionString>(config, "printer_model").map_or("", |opt| opt.value.as_str());
    let toolheads = option::<ConfigOptionFloats>(config, "nozzle_diameter").map_or(0, |opt| opt.values.len()) as i32;
    let one_nozzle_many = option::<ConfigOptionBool>(config, "single_extruder_multi_material").is_some_and(|opt| opt.value);
    if toolheads <= 1 || one_nozzle_many || printer_model.starts_with("Bambu Lab") {
        return Ok(());
    }
    let printer = if printer_model.is_empty() { "this printer".to_owned() } else { format!("the {printer_model}") };
    let plate_shown = plate_id.max(1);
    let defined = crate::g_code::front_end_project_filament_count(config) as i32;
    let highest = used.last().copied().unwrap_or(0);
    let mut facts = json!({"tag": "MoreFilamentsThanToolheads", "plate_id": plate_id, "filaments_defined": defined, "toolheads": toolheads,
        "filaments_used": used.iter().collect::<Vec<_>>()});
    // Each filament the plate prints with, by number, material and colour.
    let (colours, types) = (strings(config, "filament_colour"), strings(config, "filament_type"));
    let filament_text = |filament: i32| {
        let at = |list: &[String]| usize::try_from(filament - 1).ok().and_then(|i| list.get(i).cloned()).unwrap_or_default();
        let (colour, kind) = (at(colours), at(types));
        let both = [kind.as_str(), colour.as_str()].into_iter().filter(|s| !s.is_empty()).collect::<Vec<_>>().join(", ");
        let text = if both.is_empty() { filament.to_string() } else { format!("{filament} ({both})") };
        (text, colour, kind)
    };
    if used.len() as i32 > toolheads {
        let mut filaments = Vec::new();
        let mut named = Vec::new();
        for &filament in used {
            let (text, colour, kind) = filament_text(filament);
            named.push(text);
            filaments.push(json!({"filament": filament, "colour": colour, "type": kind}));
        }
        // The example pair: the highest filament the flag can move (it leaves the support filaments alone), onto the lowest other.
        let of_key = |key: &str| option::<ConfigOptionInt>(config, key).map(|opt| opt.value);
        let is_support = |filament: i32| ["support_filament", "support_interface_filament"].into_iter().any(|key| of_key(key) == Some(filament));
        let example_from = used.iter().rev().copied().find(|&filament| !is_support(filament)).unwrap_or(highest);
        let example_to = used.iter().copied().find(|&filament| filament != example_from).unwrap_or(example_from);
        let mut why = format!(
            "Plate {plate_shown} prints with {} filaments ({}), and {printer} has {toolheads} toolheads, one filament each. Print {} of them with another's spool: --replace-filament FROM:TO (--replace-filament {example_from}:{example_to} prints filament {example_from}'s parts and paint with filament {example_to}, on every plate). Or slice fewer objects of the plate (--skip-objects).",
            used.len(),
            named.join("; "),
            used.len() as i32 - toolheads,
        );
        // The flag leaves support filaments alone, as the desktop's does.
        for (key, what) in [
            ("support_filament", "support filament: --support-filament"),
            ("support_interface_filament", "support interface filament: --support-interface-filament"),
        ] {
            if let Some(filament) = of_key(key).filter(|filament| used.contains(filament)) {
                why += &format!(" Filament {filament} is also the {what} changes that.");
            }
        }
        facts["filaments"] = filaments.into();
        facts["event"] = "plate_error".into();
        facts["message"] = why.clone().into();
        emit_event(&facts);
        return Err(PlateRefusal::error(why));
    }
    if highest > toolheads && printer_model.starts_with("Snapmaker U1") {
        // It maps a file's tools to its toolheads when the print starts; what the person who starts it must know is which tool
        // each filament is.
        let mut tools = Vec::new();
        let mut spoken = Vec::new();
        for &filament in used {
            let (text, colour, kind) = filament_text(filament);
            let tool = filament - 1;
            tools.push(json!({"filament": filament, "tool": format!("T{tool}"), "colour": colour, "type": kind}));
            spoken.push(format!("filament {text} is tool T{tool}"));
        }
        let message = format!(
            "Plate {plate_shown} prints from {}{}{}. The printer has {toolheads} toolheads and takes, when the print starts, which toolhead holds each tool of the file (Snapmaker's app asks for it). Set it before printing: with none set, the printer prints every tool above T{} from its first toolhead.",
            used.len(),
            if used.len() == 1 { " toolhead: " } else { " toolheads: " },
            spoken.join("; "),
            toolheads - 1
        );
        facts["tag"] = "ToolheadMapNeeded".into();
        facts["event"] = "warning".into();
        facts["tools"] = tools.into();
        facts["message"] = message.clone().into();
        emit_event(&facts);
        // In the result file too, where a caller that reads no events finds it.
        super::plate_report::told_of_plate()
            .push(json!({"message": message, "level": "warning", "tag": "ToolheadMapNeeded", "toolheads": toolheads, "tools": facts["tools"]}));
    } else if highest > toolheads {
        // Another printer with one filament for each toolhead: the G-code would call a tool the printer does not have.
        let why = format!(
            "Plate {plate_shown} uses filament {highest}, and {printer} has {toolheads} toolheads: the G-code would call tool T{}, and the printer has T0 to T{}. Give the plate's parts filaments 1 to {toolheads}.",
            highest - 1,
            toolheads - 1
        );
        facts["event"] = "plate_error".into();
        facts["message"] = why.clone().into();
        emit_event(&facts);
        return Err(PlateRefusal::error(why));
    } else if defined > toolheads {
        let list = if used.is_empty() { "none".to_owned() } else { used.iter().map(i32::to_string).collect::<Vec<_>>().join(", ") };
        facts["event"] = "warning".into();
        facts["message"] = format!("The job has {defined} filaments and {printer} has {toolheads} toolheads. Plate {plate_shown} uses {list}, which the toolheads hold.").into();
        emit_event(&facts);
    }
    Ok(())
}
