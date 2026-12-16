//! The placeholder parser of the `GCode` class and the indices of the variant settings (GCode.cpp:3765-3816, 4110-4127,
//! 8551-8615).

use super::gcode_class::GCode;
use super::{nozzle_id_for_gcode, pp_get_at};
use crate::config::{ConfigOption, ConfigOptionBool, ConfigOptionFloat, ConfigOptionFloats, ConfigOptionInt, ConfigOptionInts};
use crate::config::{ConfigOptionString, ConfigOptionStrings, DynamicConfig};
use crate::config_access::ConfigAccess;
use crate::multi_nozzle_utils::LayeredNozzleGroupResult;
use crate::print_config::enums::PrimeVolumeMode;

/// What a function of the class gives; the error is the text of the exception the C++ throws.
pub type ExportResult<T> = Result<T, String>;

/// `config.set_key_value(key, new ConfigOptionX(value))`, by the class of the option.
pub(super) trait SetOption {
    fn set_integer(&mut self, key: &str, value: i32);
    fn set_float(&mut self, key: &str, value: f64);
    fn set_bool(&mut self, key: &str, value: bool);
    fn set_string(&mut self, key: &str, value: impl Into<String>);
    fn set_ints(&mut self, key: &str, values: Vec<i32>);
    fn set_floats(&mut self, key: &str, values: Vec<f64>);
    fn set_strings(&mut self, key: &str, values: Vec<String>);
}

impl SetOption for DynamicConfig {
    fn set_integer(&mut self, key: &str, value: i32) {
        self.set_key_value(key, Box::new(ConfigOptionInt::with_value(value)));
    }
    fn set_float(&mut self, key: &str, value: f64) {
        self.set_key_value(key, Box::new(ConfigOptionFloat::with_value(value)));
    }
    fn set_bool(&mut self, key: &str, value: bool) {
        self.set_key_value(key, Box::new(ConfigOptionBool::with_value(value)));
    }
    fn set_string(&mut self, key: &str, value: impl Into<String>) {
        self.set_key_value(key, Box::new(ConfigOptionString::with_value(value.into())));
    }
    fn set_ints(&mut self, key: &str, values: Vec<i32>) {
        self.set_key_value(key, Box::new(ConfigOptionInts::from_values(values)));
    }
    fn set_floats(&mut self, key: &str, values: Vec<f64>) {
        self.set_key_value(key, Box::new(ConfigOptionFloats::from_values(values)));
    }
    fn set_strings(&mut self, key: &str, values: Vec<String>) {
        self.set_key_value(key, Box::new(ConfigOptionStrings::from_values(values)));
    }
}

impl<'a> GCode<'a> {
    /// GCode.cpp:4110-4127 `std::string GCode::placeholder_parser_process(const std::string &name, const std::string
    /// &templ, unsigned int current_filament_id, const DynamicConfig *config_override)`
    pub fn placeholder_parser_process(
        &mut self, name: &str, templ: &str, current_filament_id: u32, config_override: Option<&DynamicConfig>,
    ) -> String {
        match self.m_placeholder_parser.process(templ, current_filament_id, config_override, Some(&mut self.m_placeholder_parser_context)) {
            Ok(text) => text,
            Err(err) => {
                // Only if there was no error reported for this template, store the first error message into the map to
                // be reported. We don't want to collect error message for each and every occurence of a single custom
                // G-code section.
                self.m_placeholder_parser_failed_templates.entry(name.to_owned()).or_insert_with(|| err.what().to_owned());
                // Insert the macro error message into the G-code.
                format!(
                    "\n!!!!! Failed to process the custom G-code template {name}\n{}!!!!! End of an error report for the custom G-code template {name}\n\n",
                    err.what()
                )
            }
        }
    }

    /// GCode.cpp:3764-3790 `void GCode::check_placeholder_parser_failed()`: the export proceeded, but some of the
    /// substitutions failed.
    pub fn check_placeholder_parser_failed(&self) -> ExportResult<()> {
        if self.m_placeholder_parser_failed_templates.is_empty() {
            return Ok(());
        }
        let mut has_machine_gcode = false;
        let mut has_filament_gcode = false;
        let mut msg = String::from("Failed to generate gcode for invalid custom G-code.\n\n");
        for (name, error) in &self.m_placeholder_parser_failed_templates {
            msg += &format!("{name} {error}\n");
            if name == "filament_end_gcode" || name == "filament_start_gcode" {
                has_filament_gcode = true;
            } else {
                has_machine_gcode = true;
            }
        }
        msg += "Please check the custom G-code or use the default custom G-code.\n";
        msg += match (has_machine_gcode, has_filament_gcode) {
            (true, true) => "You can find them from 'Printer settings' -> 'Machine G-code' and 'Filament settings' -> 'Advanced'.",
            (true, false) => "You can find it from 'Printer settings' -> 'Machine G-code'.",
            (false, _) => "You can find it from 'Filament settings' -> 'Advanced'.",
        };
        Err(msg)
    }

    /// GCode.cpp:3793-3800 `size_t GCode::get_extruder_id(unsigned int filament_id) const`, by the class's own
    /// `filament_map`, which `update_layer_related_config` changes from layer to layer.
    pub fn get_extruder_id(&self, filament_id: u32) -> usize {
        match self.m_config.ints("filament_map").get(filament_id as usize) {
            Some(&extruder) => (extruder - 1) as isize as usize,
            None => 0,
        }
    }

    /// GCode.cpp:3802-3808 `size_t GCode::get_filament_config_index(int filament_id) const`
    pub fn get_filament_config_index(&self, filament_id: i32) -> usize {
        let Some(print) = self.m_print else { return 0 };
        let at = (filament_id, self.m_cur_layer_idx);
        let mut cache = self.m_config_indices.borrow_mut();
        if let Some(&(_, index)) = cache.filament.iter().find(|(key, _)| *key == at) {
            return index;
        }
        // Print.cpp:1319-1322 `Print::get_filament_config_indx`
        let index = print.get_config_index(
            filament_id,
            self.m_cur_layer_idx as i32,
            print.config().strings("filament_extruder_variant"),
            &print.m_filament_self_index,
            &mut cache.filament_index_map,
        ) as usize;
        cache.remember_filament(at, index);
        index
    }

    /// GCode.cpp:3810-3816 `size_t GCode::get_nozzle_config_index(int filament_id) const`
    pub fn get_nozzle_config_index(&self, filament_id: i32) -> usize {
        let Some(print) = self.m_print else { return 0 };
        let at = (filament_id, self.m_cur_layer_idx);
        let mut cache = self.m_config_indices.borrow_mut();
        if let Some(&(_, index)) = cache.nozzle.iter().find(|(key, _)| *key == at) {
            return index;
        }
        // Print.cpp:1355-1358 `Print::get_nozzle_config_index`
        let index = print.get_config_index(
            filament_id,
            self.m_cur_layer_idx as i32,
            print.config().strings("print_extruder_variant"),
            print.config().ints("print_extruder_id"),
            &mut cache.nozzle_index_map,
        ) as usize;
        cache.remember_nozzle(at, index);
        index
    }

    /// `FILAMENT_CONFIG(OPT)` of a number: `m_config.OPT.get_at(get_filament_config_index(m_writer.filament()->id()))`
    pub(super) fn filament_float(&self, key: &str) -> f64 {
        self.m_config.float_at(key, self.get_filament_config_index(self.current_filament_id() as i32))
    }

    /// `FILAMENT_CONFIG(OPT)` of a bool.
    pub(super) fn filament_bool(&self, key: &str) -> bool {
        self.m_config.bool_at(key, self.get_filament_config_index(self.current_filament_id() as i32))
    }

    /// `NOZZLE_CONFIG(OPT)` of a number: `m_config.OPT.get_at(get_nozzle_config_index(m_writer.filament()->id()))`
    pub(super) fn nozzle_float(&self, key: &str) -> f64 {
        self.m_config.float_at(key, self.get_nozzle_config_index(self.current_filament_id() as i32))
    }

    /// `NOZZLE_CONFIG(OPT)` of a bool.
    pub(super) fn nozzle_bool(&self, key: &str) -> bool {
        self.m_config.bool_at(key, self.get_nozzle_config_index(self.current_filament_id() as i32))
    }

    /// `m_print->get_layered_nozzle_group_result()`
    pub(super) fn group_result(&self) -> Option<std::sync::Arc<LayeredNozzleGroupResult>> {
        self.m_print.and_then(|print| print.get_layered_nozzle_group_result())
    }

    /// The placeholders of the filament that prints from here on (GCode.cpp:1257-1268, 8628-8640, 8947-8960).
    pub(super) fn set_current_filament_placeholders(&mut self, filament_id: u32, extruder_id: i32, nozzle_id: i32) {
        let hotend = self.group_result().map_or(-1, |group_result| nozzle_id_for_gcode(&group_result, nozzle_id));
        let fi = self.get_filament_config_index(filament_id as i32);
        let parser = &mut self.m_placeholder_parser;
        parser.set("current_extruder", filament_id);
        parser.set("current_hotend", hotend);
        parser.set("current_filament_id", filament_id as i32);
        parser.set("current_extruder_id", extruder_id);
        parser.set("current_nozzle_id", nozzle_id);
        parser.set("retraction_distance_when_cut", self.m_config.float_at("retraction_distances_when_cut", fi));
        parser.set("long_retraction_when_cut", self.m_config.bool_at("long_retractions_when_cut", fi));
        parser.set("retraction_distance_when_ec", self.m_config.float_at("retraction_distances_when_ec", fi));
        parser.set("long_retraction_when_ec", self.m_config.bool_at("long_retractions_when_ec", fi));
    }

    /// GCode.cpp:8551-8615 `void GCode::update_placeholder_parser_with_variant_params()`
    pub fn update_placeholder_parser_with_variant_params(&mut self) {
        let num_filaments = self.m_config.strings("filament_type").len();
        if self.m_print.is_none() || num_filaments == 0 {
            return;
        }
        // Helpers: remap config arrays from variant index space to filament_id index space.
        // After remapping, gcode templates can use param[filament_id] directly.
        let filament_indices: Vec<usize> = (0..num_filaments).map(|i| self.get_filament_config_index(i as i32)).collect();
        let m_config = &self.m_config;
        let remap_floats = |key: &str| -> Vec<f64> { filament_indices.iter().map(|&i| m_config.float_at(key, i)).collect() };
        let remap_ints = |key: &str| -> Vec<i32> { filament_indices.iter().map(|&i| m_config.int_at(key, i)).collect() };
        let floats = |values: Vec<f64>| -> Box<dyn ConfigOption> { Box::new(ConfigOptionFloats::from_values(values)) };
        let ints = |values: Vec<i32>| -> Box<dyn ConfigOption> { Box::new(ConfigOptionInts::from_values(values)) };
        let parser = &mut self.m_placeholder_parser;

        // --- filament_options_with_variant: gcode indexes by filament_id ---
        for key in ["filament_max_volumetric_speed", "filament_cooling_before_tower", "retraction_distances_when_cut"] {
            parser.set(key, floats(remap_floats(key)));
        }
        for key in ["filament_pre_cooling_temperature", "filament_pre_cooling_temperature_nc", "nozzle_temperature_initial_layer", "nozzle_temperature"] {
            parser.set(key, ints(remap_ints(key)));
        }
        // first_layer_temperature is a legacy alias of nozzle_temperature_initial_layer
        parser.set("first_layer_temperature", ints(remap_ints("nozzle_temperature_initial_layer")));

        // --- filament_map: per-layer dynamic, sync from m_config to placeholder_parser ---
        parser.set("filament_map", ints(m_config.ints("filament_map").to_vec()));

        // --- flush_volumetric_speeds / flush_temperatures: derived with fallback ---
        let use_fast_flush = m_config.int("prime_volume_mode") == PrimeVolumeMode::PvmFast as i32;
        let mut flush_v_speed = remap_floats("filament_flush_volumetric_speed");
        let filament_max_v = remap_floats("filament_max_volumetric_speed");
        let mut flush_temps = remap_ints(if use_fast_flush { "filament_flush_temp_fast" } else { "filament_flush_temp" });
        for i in 0..num_filaments {
            if flush_v_speed[i] == 0.0 {
                flush_v_speed[i] = filament_max_v[i];
            }
            if flush_temps[i] == 0 {
                flush_temps[i] = pp_get_at(m_config.ints("nozzle_temperature_range_high"), i);
            }
        }
        parser.set("flush_volumetric_speeds", floats(flush_v_speed));
        parser.set("flush_temperatures", ints(flush_temps));
    }
}

/// The last indices that `get_filament_config_index` and `get_nozzle_config_index` found, and the maps `Print` keeps
/// for them (Print.hpp `m_filament_index_map`, `m_nozzle_index_map`).
#[derive(Default)]
pub struct ConfigIndices {
    filament_index_map: crate::print::faithful::FilamentIndexMap,
    nozzle_index_map: crate::print::faithful::PrintIndexMap,
    filament: Vec<((i32, usize), usize)>,
    nozzle: Vec<((i32, usize), usize)>,
}

impl ConfigIndices {
    fn remember_filament(&mut self, at: (i32, usize), index: usize) {
        remember(&mut self.filament, at, index);
    }
    fn remember_nozzle(&mut self, at: (i32, usize), index: usize) {
        remember(&mut self.nozzle, at, index);
    }
}

/// The indices of one layer are enough: those of the layer before go out.
fn remember(list: &mut Vec<((i32, usize), usize)>, at: (i32, usize), index: usize) {
    list.retain(|((_, layer), _)| *layer == at.1);
    list.push((at, index));
}
