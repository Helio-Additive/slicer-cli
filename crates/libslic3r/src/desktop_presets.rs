//! src/desktop_presets.cpp: the choices a desktop application makes when a printer is picked.

use crate::print_config::config_def::print_config_def;
use crate::print_config::enums::BedType;

/// What `desktop_bed_type` reads of the picked printer.
pub struct PickedPrinter<'a> {
    /// `Preset::is_bbl_vendor_preset`
    pub is_bbl_vendor: bool,
    /// `VendorProfile::PrinterModel::default_bed_type` of `curr_printer_model`
    pub model_default_bed_type: &'a str,
    /// `VendorProfile::PrinterModel::not_support_bed_types` of `curr_printer_model`
    pub not_support_bed_types: &'a [String],
    /// The setting `default_bed_type` of the preset
    pub default_bed_type: &'a str,
    /// `Preset::get_printer_type`
    pub model_id: &'a str,
}

/// desktop_presets.cpp `bed_type_name`
pub fn bed_type_name(bed: i32) -> String {
    let values = print_config_def().get("curr_bed_type").map(|def| &def.enum_values);
    usize::try_from(bed - 1).ok().and_then(|i| values?.get(i).cloned()).unwrap_or_else(|| "Default Plate".to_owned())
}

/// desktop_presets.cpp `offered_bed_types` (`Sidebar::reset_bed_type_combox_choices`, Plater.cpp:3717-3753): the plate
/// types of the desktop's plate list, every one the printer's model does not exclude by its label, in the enum's order.
pub fn offered_bed_types(not_support_bed_types: &[String]) -> Vec<i32> {
    let labels = print_config_def().get("curr_bed_type").map_or(&[][..], |def| &def.enum_labels);
    (1..).zip(labels).filter(|(_, label)| !not_support_bed_types.contains(label)).map(|(bed, _)| bed).collect()
}

/// desktop_presets.cpp `desktop_bed_type`, Bambu Studio's (Plater.cpp:3340-3414, 3703-3773): the plate type and the
/// reason of the choice.
pub fn desktop_bed_type_bambu(printer: &PickedPrinter<'_>) -> (i32, String) {
    let list = offered_bed_types(printer.not_support_bed_types);
    let first = list.first().copied().unwrap_or(BedType::BtPC as i32);
    if !printer.is_bbl_vendor {
        let bed = list.get(BedType::BtPEI as usize - 1).copied().unwrap_or(first);
        return (bed, "the plate the desktop app selects for a printer from another maker".to_owned());
    }
    let default = printer.model_default_bed_type;
    let values = print_config_def().get("curr_bed_type").map_or(&[][..], |def| &def.enum_values);
    let wanted = (1..).zip(values).find(|(_, value)| !default.is_empty() && *value == default).map(|(bed, _)| bed);
    match wanted {
        Some(bed) if list.contains(&bed) => (bed, "the printer model's default plate".to_owned()),
        Some(_) => (first, format!("the printer does not offer its default plate ({default}); the first plate it offers")),
        None => (first, "the first plate the printer offers (it names no default plate)".to_owned()),
    }
}
