//! Printer selection in the Bambu root CLI (main.cpp 2258–2272, 2439–2499, 9696–9790).
use libslic3r::app_slice::NozzleVariantRefusal;
use libslic3r::config::ConfigOptionResolver;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::{
    fs,
    path::{Path, PathBuf},
};

pub(super) fn profiles_dir() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok()?.canonicalize().ok()?;
    let dir = exe.parent()?;
    [
        "../references/BambuStudio/resources/profiles",
        "../../references/BambuStudio/resources/profiles",
        "../resources/profiles",
        "resources/profiles",
    ]
    .iter()
    .map(|path| dir.join(path))
    .find(|path| path.is_dir())
}

struct PrinterPreset {
    name: String,
    variant: String,
}

fn shipped_printer_presets(profiles: &Path, model: &str) -> Vec<PrinterPreset> {
    let mut presets = Vec::new();
    if model.is_empty() {
        return presets;
    }
    let Ok(vendors) = fs::read_dir(profiles) else {
        return presets;
    };
    for vendor in vendors.flatten() {
        let Ok(files) = fs::read_dir(vendor.path().join("machine")) else {
            continue;
        };
        for entry in files.flatten() {
            let path = entry.path();
            if path.extension().and_then(|s| s.to_str()) != Some("json") {
                continue;
            }
            let Some(name) = path.file_stem().and_then(|s| s.to_str()) else {
                continue;
            };
            let Ok(file) = fs::File::open(&path) else {
                continue;
            };
            let Ok(preset) =
                serde_json::from_reader::<_, serde_json::Value>(std::io::BufReader::new(file))
            else {
                continue;
            };
            if preset["type"] == "machine_model" || preset["printer_model"].as_str() != Some(model)
            {
                continue;
            }
            presets.push(PrinterPreset {
                name: name.to_owned(),
                variant: preset["printer_variant"]
                    .as_str()
                    .unwrap_or_default()
                    .to_owned(),
            });
        }
    }
    presets.sort_by(|a, b| a.name.cmp(&b.name));
    presets
}

pub(super) fn check_nozzle_variant(
    config: &DynamicPrintConfig,
    given: &str,
) -> Option<NozzleVariantRefusal> {
    let wanted = libslic3r::config::complete_finite_double(given)?;
    let current = config
        .option("nozzle_diameter")?
        .vector_values_any()?
        .downcast_ref::<Vec<f64>>()?;
    if current.iter().all(|v| (v - wanted).abs() < 1e-6) {
        return None;
    }
    let id = |key| {
        config
            .option(key)
            .and_then(|opt| opt.single_value_any()?.downcast_ref::<String>())
            .map(String::as_str)
            .unwrap_or_default()
    };
    let model = id("printer_model");
    let variant = id("printer_variant");
    let mut preset = id("printer_settings_id");
    let shipped = profiles_dir()
        .map(|path| shipped_printer_presets(&path, model))
        .unwrap_or_default();
    let by_variant = |v: &str| {
        shipped
            .iter()
            .find(|p| !v.is_empty() && p.variant == v)
            .map(|p| p.name.as_str())
    };
    if !shipped.iter().any(|p| p.name == preset) {
        preset = by_variant(variant).unwrap_or(preset);
    }
    let format_mm = |v| libslic3r::locales_utils::float_to_string_decimal_point(v, -1);
    let requested = format_mm(wanted);
    let instead = if let Some(name) = by_variant(&requested) {
        format!("--printer-preset \"{name}\"")
    } else if !model.is_empty() {
        format!("--printer-preset \"{model} {requested} nozzle\"")
    } else {
        format!("the printer preset of a {requested} mm nozzle")
    };
    let printer = if preset.is_empty() {
        "this printer".into()
    } else {
        format!("'{preset}'")
    };
    let has = current
        .iter()
        .map(|v| format_mm(*v))
        .collect::<Vec<_>>()
        .join(", ");
    let mut message = format!("--nozzle {given} does not change the printer: {printer} is built for a {has} mm nozzle. The desktop app changes the nozzle by choosing the printer variant, so give the printer preset of that nozzle instead: {instead}.");
    let names: Vec<_> = shipped.iter().take(4).map(|p| p.name.as_str()).collect();
    if let Some((last, others)) = names.split_last() {
        message.push_str(" This engine ships ");
        if !others.is_empty() {
            message.push_str(&others.join(", "));
            message.push_str(" and ");
        }
        message.push_str(last);
        message.push('.');
    }
    Some(NozzleVariantRefusal {
        given: given.to_owned(),
        printer_variant: variant.to_owned(),
        printer_preset: preset.to_owned(),
        message,
    })
}

/// The curr_bed_type values and labels in BedType order from btPC = 1
/// (BambuStudio PrintConfig.cpp 1846-1861).
const BED_TYPES: [(&str, &str); 5] = [
    ("Cool Plate", "Cool Plate"),
    ("Engineering Plate", "Engineering Plate"),
    ("High Temp Plate", "Smooth PEI Plate / High Temp Plate"),
    ("Textured PEI Plate", "Textured PEI Plate"),
    ("Supertack Plate", "Bambu Cool Plate SuperTack"),
];
/// BedType btPEI (PrintConfig.hpp), the index the desktop takes for a printer of
/// another maker.
const BT_PEI: usize = 3;

/// The plate the printer preset of a settings-file run selects, and the
/// sentence's reason (main.cpp 9806-9821).
pub(super) struct PlateChoice {
    pub printer: String,
    pub bed: &'static str,
    pub why: String,
}

/// A printer model of a vendor bundle: `VendorProfile::PrinterModel` as
/// PresetBundle.cpp 6297-6320 and 6990-7095 load it (the id is the bundle's
/// list name, the name the model file's own).
struct PrinterModel {
    id: String,
    name: String,
    default_bed_type: String,
    not_support_bed_types: Vec<String>,
}

struct VendorBundle {
    id: String,
    directory: PathBuf,
    models: Vec<PrinterModel>,
    machines: Vec<(String, String)>,
}

fn read_json(path: &Path) -> Option<serde_json::Value> {
    let file = fs::File::open(path).ok()?;
    serde_json::from_reader(std::io::BufReader::new(file)).ok()
}

/// Config.cpp 160-232 then sort_remove_duplicates and the empty front entry
/// dropped (PresetBundle.cpp 7079-7089).
fn string_list(value: Option<&serde_json::Value>) -> Vec<String> {
    let mut out = Vec::new();
    let Some(text) = value.and_then(|v| v.as_str()) else { return out; };
    if !libslic3r::config::unescape_strings_cstyle(text, &mut out) {
        return Vec::new();
    }
    out.sort();
    out.dedup();
    if out.first().is_some_and(|s| s.is_empty()) {
        out.remove(0);
    }
    out
}

fn name_and_subpath(doc: &serde_json::Value, key: &str) -> Vec<(String, String)> {
    doc.get(key).and_then(|v| v.as_array()).map(|rows| rows.iter().filter_map(|row| {
        Some((row.get("name")?.as_str()?.to_owned(), row.get("sub_path")?.as_str()?.to_owned()))
    }).collect()).unwrap_or_default()
}

/// The vendor bundles of the profiles folder, in the order of PresetBundle's
/// `vendors` map (by vendor id).
fn vendor_bundles(profiles: &Path) -> Vec<VendorBundle> {
    let mut ids: Vec<String> = fs::read_dir(profiles).into_iter().flatten().flatten()
        .map(|entry| entry.path())
        .filter(|path| path.extension().and_then(|s| s.to_str()) == Some("json") && path.with_extension("").is_dir())
        .filter_map(|path| Some(path.file_stem()?.to_str()?.to_owned()))
        .collect();
    ids.sort();
    ids.into_iter().filter_map(|id| {
        let doc = read_json(&profiles.join(format!("{id}.json")))?;
        let directory = profiles.join(&id);
        let models = name_and_subpath(&doc, "machine_model_list").into_iter().filter_map(|(list_name, sub)| {
            let model = read_json(&directory.join(sub))?;
            let text = |key: &str| model.get(key).and_then(|v| v.as_str()).unwrap_or_default().to_owned();
            // PresetBundle.cpp 7005-7011: one variant per nozzle diameter; a model
            // with none, or with no id, is not kept (6302, 6319).
            let variants = string_list(model.get("nozzle_diameter"));
            (!list_name.is_empty() && !variants.is_empty()).then(|| PrinterModel {
                id: list_name,
                name: text("name"),
                default_bed_type: text("default_bed_type"),
                not_support_bed_types: string_list(model.get("not_support_bed_types")),
            })
        }).collect();
        let machines = name_and_subpath(&doc, "machine_list");
        Some(VendorBundle { id, directory, models, machines })
    }).collect()
}

/// The preset's own `printer_model` through its `inherits` chain within its
/// vendor (PresetBundle.cpp 6440-6470 applies the parent's config first).
fn preset_printer_model(vendor: &VendorBundle, name: &str) -> Option<(String, Option<String>)> {
    let mut current = name.to_owned();
    let mut parent = None;
    for depth in 0..16 {
        let (_, sub) = vendor.machines.iter().find(|(n, _)| *n == current)?;
        let doc = read_json(&vendor.directory.join(sub))?;
        let inherits = doc.get("inherits").and_then(|v| v.as_str()).unwrap_or_default().to_owned();
        if depth == 0 && !inherits.is_empty() {
            parent = Some(inherits.clone());
        }
        if let Some(model) = doc.get("printer_model").and_then(|v| v.as_str()) {
            return Some((model.to_owned(), parent));
        }
        if inherits.is_empty() {
            return Some((String::new(), parent));
        }
        current = inherits;
    }
    None
}

/// main.cpp 6231-6253 (desktop_plate_type_for_printer) with desktop_presets.cpp
/// 26-70 (curr_printer_model, offered_bed_types) and 435-500 (desktop_bed_type,
/// the BambuStudio branch). None when this engine ships no listed printer preset
/// of that name.
fn desktop_plate_type_for_printer(profiles: &Path, printer_name: &str) -> Option<(&'static str, String)> {
    if printer_name.is_empty() {
        return None;
    }
    let vendors = vendor_bundles(profiles);
    // is_listed_preset (main.cpp 5975-5977): a system preset; a template
    // (instantiation "false") is kept only as a parent (PresetBundle.cpp 6468-6483).
    let vendor = vendors.iter().find(|vendor| vendor.machines.iter().any(|(name, sub)| {
        name == printer_name && read_json(&vendor.directory.join(sub)).is_some_and(|doc| {
            let instantiation = doc.get("instantiation").and_then(|v| v.as_str()).unwrap_or_default();
            !(instantiation == "false" && vendor.id != "Template")
                && !(instantiation.is_empty() && (name.is_empty() || name.contains("gcode")))
        })
    }))?;
    let (printer_model, parent) = preset_printer_model(vendor, printer_name)?;
    // PresetUtils::system_printer_model (Preset.cpp 4192-4204), else the parent's.
    let model_of = |id: &str| (!id.is_empty()).then(|| vendor.models.iter().find(|m| m.id == id)).flatten();
    let pm = model_of(&printer_model).or_else(|| {
        let parent = parent.as_deref()?;
        let (model, _) = preset_printer_model(vendor, parent)?;
        model_of(&model)
    });
    // Sidebar::reset_bed_type_combox_choices (Plater.cpp 3717-3753).
    let list: Vec<usize> = BED_TYPES.iter().enumerate()
        .filter(|(_, (_, label))| !pm.is_some_and(|pm| pm.not_support_bed_types.iter().any(|s| s == label)))
        .map(|(i, _)| i + 1)
        .collect();
    let first = list.first().copied().unwrap_or(1);
    let name = |bed: usize| BED_TYPES[bed - 1].0;
    // Preset::is_bbl_vendor_preset (Preset.cpp 1003-1032): the last vendor, in
    // map order, with a model of that name.
    let mut vendor_name = "";
    if !printer_model.is_empty() {
        for v in &vendors {
            if v.models.iter().any(|m| m.name == printer_model) {
                vendor_name = &v.id;
            }
        }
    }
    if vendor_name == "BBL" {
        let mut bed = first;
        let mut why = "the first plate the printer offers (it names no default plate)".to_owned();
        if let Some(pm) = pm.filter(|pm| !pm.default_bed_type.is_empty()) {
            if let Some(i) = BED_TYPES.iter().position(|(value, _)| *value == pm.default_bed_type) {
                if list.contains(&(i + 1)) {
                    bed = i + 1;
                    why = "the printer model's default plate".into();
                } else {
                    why = format!("the printer does not offer its default plate ({}); the first plate it offers", pm.default_bed_type);
                }
            }
        }
        Some((name(bed), why))
    } else {
        let bed = list.get(BT_PEI - 1).copied().unwrap_or(first);
        Some((name(bed), "the plate the desktop app selects for a printer from another maker".into()))
    }
}

/// main.cpp 9701-9736 and 9806-9821: the printer preset a settings-file run
/// belongs to (the name it states, else the shipped preset of its variant),
/// and the plate the desktop selects for it.
pub(super) fn printer_default_plate(model: &str, variant: &str, settings_id: &str) -> Option<PlateChoice> {
    let profiles = profiles_dir()?;
    let shipped = shipped_printer_presets(&profiles, model);
    let mut preset = settings_id.to_owned();
    if preset.is_empty() || !shipped.iter().any(|p| p.name == preset) {
        if let Some(p) = shipped.iter().find(|p| !variant.is_empty() && p.variant == variant) {
            preset = p.name.clone();
        }
    }
    let (bed, why) = desktop_plate_type_for_printer(&profiles, &preset)?;
    Some(PlateChoice { printer: preset, bed, why })
}
