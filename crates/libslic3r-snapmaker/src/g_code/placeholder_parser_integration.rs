//! GCode.cpp:1717-1824 `GCode::PlaceholderParserIntegration` and 3752-3880, what processes the custom G-code.

use super::{GCode, MAXIMUM_EXTRUDER_NUMBER};
use crate::config_access::ConfigAccess;
use crate::g_code_writer::{is_approx, GCodeWriter};
use crate::print::Print;
use crate::print_config::flow_variant::{get_config_idx, ConfigFlowDomain, PROCESS_FLOW_VARIANT_OPTIONS};
use libslic3r::config::{
    ConfigBase, ConfigOption, ConfigOptionBool, ConfigOptionFloat, ConfigOptionFloatOrPercent, ConfigOptionFloats, ConfigOptionInt, ConfigOptionPercent,
    ConfigOptionResolver, ConfigOptionType, DynamicConfig,
};
use libslic3r::geometry::{Vec2d, Vec3d};
use libslic3r::placeholder_parser::{ContextData, Mt19937, PlaceholderParser};
use std::collections::BTreeMap;

/// GCode.hpp `struct PlaceholderParserIntegration`
pub struct PlaceholderParserIntegration<'a> {
    pub parser: PlaceholderParser<'a>,
    /// For random number generator etc.
    pub context: ContextData,
    /// `context.global_config`: passes global variables between PlaceholderParser invocations.
    pub global_config: DynamicConfig,
    /// Collection of templates, on which the placeholder substitution failed.
    pub failed_templates: BTreeMap<String, String>,
    /// Input/output from/to custom G-code block, for returning position, retraction etc.
    pub output_config: DynamicConfig,
    // Caches of the data passed to the script.
    num_extruders: usize,
    position: Vec<f64>,
    e_position: Vec<f64>,
    e_retracted: Vec<f64>,
    e_restart_extra: Vec<f64>,
}

impl<'a> PlaceholderParserIntegration<'a> {
    pub fn new(print: &'a Print<'a>) -> Result<Self, String> {
        Ok(PlaceholderParserIntegration {
            parser: print.placeholder_parser().map_err(|e| e.to_string())?,
            context: ContextData { rng: Mt19937::default() },
            global_config: DynamicConfig::default(),
            failed_templates: BTreeMap::new(),
            output_config: DynamicConfig::default(),
            num_extruders: 0,
            position: Vec::new(),
            e_position: Vec::new(),
            e_retracted: Vec::new(),
            e_restart_extra: Vec::new(),
        })
    }

    /// GCode.cpp:1717-1735
    fn reset(&mut self) {
        self.failed_templates.clear();
        self.output_config = DynamicConfig::default();
        self.num_extruders = 0;
        self.position.clear();
        self.e_position.clear();
        self.e_retracted.clear();
        self.e_restart_extra.clear();
    }

    fn set_output(&mut self, key: &str, values: &[f64]) {
        self.output_config.set_key_value(key, floats(values));
    }

    fn output(&self, key: &str) -> Vec<f64> {
        self.output_config.option(key).and_then(|opt| opt.vector_values_any()).and_then(|any| any.downcast_ref::<Vec<f64>>()).cloned().unwrap_or_default()
    }

    /// GCode.cpp:1737-1773
    pub fn init(&mut self, writer: &GCodeWriter) {
        self.reset();
        if let Some(last) = writer.extruders().last() {
            self.num_extruders = last.id() as usize + 1;
            self.e_retracted = vec![0.0; MAXIMUM_EXTRUDER_NUMBER];
            self.e_restart_extra = vec![0.0; MAXIMUM_EXTRUDER_NUMBER];
            let zeros = vec![0.0; MAXIMUM_EXTRUDER_NUMBER];
            self.set_output("e_retracted", &zeros);
            self.set_output("e_restart_extra", &zeros);
            if !writer.config.boolean("use_relative_e_distances") {
                self.e_position.clone_from(&zeros);
                self.set_output("e_position", &zeros);
            }
        }
        let zeros = vec![0.0; self.num_extruders];
        self.parser.set("extruded_volume", floats(&zeros));
        self.parser.set("extruded_weight", floats(&zeros));
        self.parser.set("extruded_volume_total", 0.0);
        self.parser.set("extruded_weight_total", 0.0);

        // Reserve buffer for current position.
        self.position = vec![0.0; 3];
        self.set_output("position", &[0.0; 3]);
        // Store zhop variable into the parser itself, it is a read-only variable to the script.
        self.parser.set("zhop", writer.get_zhop());
    }

    /// GCode.cpp:1775-1809
    fn update_from_gcodewriter(&mut self, writer: &GCodeWriter) {
        let pos = writer.get_position();
        self.position = vec![pos.x, pos.y, pos.z];
        let position = self.position.clone();
        self.set_output("position", &position);
        self.parser.config_writable().set_key_value("zhop", Box::new(ConfigOptionFloat::with_value(writer.get_zhop())));

        if self.num_extruders > 0 {
            self.e_retracted = vec![0.0; MAXIMUM_EXTRUDER_NUMBER];
            self.e_restart_extra = vec![0.0; MAXIMUM_EXTRUDER_NUMBER];
            let mut extruded_volume = vec![0.0; self.num_extruders];
            let mut extruded_weight = vec![0.0; self.num_extruders];
            let mut total_volume = 0.0;
            let mut total_weight = 0.0;
            for e in writer.extruders() {
                let id = e.id() as usize;
                // The C++ writes the values of a filament after the 64th past the end of the lists, where no script sees them.
                if id < MAXIMUM_EXTRUDER_NUMBER {
                    self.e_retracted[id] = e.retracted();
                    self.e_restart_extra[id] = e.restart_extra();
                }
                let v = e.extruded_volume();
                let w = v * e.filament_density() * 0.001;
                extruded_volume[id] = v;
                extruded_weight[id] = w;
                total_volume += v;
                total_weight += w;
            }
            let config = self.parser.config_writable();
            config.set_key_value("extruded_volume", floats(&extruded_volume));
            config.set_key_value("extruded_weight", floats(&extruded_weight));
            config.set_key_value("extruded_volume_total", Box::new(ConfigOptionFloat::with_value(total_volume)));
            config.set_key_value("extruded_weight_total", Box::new(ConfigOptionFloat::with_value(total_weight)));
            let (e_retracted, e_restart_extra) = (self.e_retracted.clone(), self.e_restart_extra.clone());
            self.set_output("e_retracted", &e_retracted);
            self.set_output("e_restart_extra", &e_restart_extra);
            if !writer.config.boolean("use_relative_e_distances") {
                self.e_position = vec![0.0; MAXIMUM_EXTRUDER_NUMBER];
                for e in writer.extruders().iter().filter(|e| (e.id() as usize) < MAXIMUM_EXTRUDER_NUMBER) {
                    self.e_position[e.id() as usize] = e.position();
                }
                let e_position = self.e_position.clone();
                self.set_output("e_position", &e_position);
            }
        }
    }

    /// GCode.cpp:1811-1824. Throw if any of the output vector variables were resized by the script.
    fn validate_output_vector_variables(&self) -> Result<(), String> {
        let check = |key: &str, size: usize| {
            if self.output_config.has(key) && self.output(key).len() != size {
                return Err(format!("\"{key}\" output variable must not be resized by the script."));
            }
            Ok(())
        };
        check("position", 3)?;
        if self.num_extruders > 0 {
            check("e_position", MAXIMUM_EXTRUDER_NUMBER)?;
            check("e_retracted", MAXIMUM_EXTRUDER_NUMBER)?;
            check("e_restart_extra", MAXIMUM_EXTRUDER_NUMBER)?;
        }
        Ok(())
    }
}

fn floats(values: &[f64]) -> Box<dyn ConfigOption> {
    Box::new(ConfigOptionFloats::from_values(values.to_vec()))
}

impl GCode<'_> {
    /// GCode.cpp:3770-3815
    fn build_placeholder_process_config(&self, current_extruder_id: u32, config_override: Option<&DynamicConfig>) -> Result<DynamicConfig, String> {
        let mut process_config_override = DynamicConfig::default();
        let process_config_idx = get_config_idx(&self.m_config, ConfigFlowDomain::Process, current_extruder_id);
        for key in PROCESS_FLOW_VARIANT_OPTIONS {
            let Some(option) = self.m_config.option(key) else { continue };
            let value: Box<dyn ConfigOption> = match option.r#type() {
                ConfigOptionType::CoFloats => Box::new(ConfigOptionFloat::with_value(self.m_config.float_at(key, process_config_idx))),
                ConfigOptionType::CoFloatsOrPercents => {
                    let value = self.m_config.float_or_percent_at(key, process_config_idx);
                    Box::new(ConfigOptionFloatOrPercent::with_value(value.value, value.percent))
                }
                ConfigOptionType::CoBools => Box::new(ConfigOptionBool::with_value(self.m_config.bool_at(key, process_config_idx))),
                ConfigOptionType::CoInts => Box::new(ConfigOptionInt::with_value(self.m_config.int_at(key, process_config_idx))),
                ConfigOptionType::CoPercents => Box::new(ConfigOptionPercent::with_value(self.m_config.float_at(key, process_config_idx))),
                _ => continue,
            };
            process_config_override.set_key_value(key, value);
        }
        if let Some(config_override) = config_override {
            process_config_override.operator_add_assign(config_override);
        }
        Ok(process_config_override)
    }

    /// GCode.cpp:3817-3898
    pub fn placeholder_parser_process(&mut self, name: &str, templ: &str, current_extruder_id: u32, config_override: Option<&DynamicConfig>) -> String {
        match self.placeholder_parser_process_impl(templ, current_extruder_id, config_override) {
            Ok(output) => output,
            Err(what) => {
                // Collect the names of failed template substitutions for error reporting.
                // Only if there was no error reported for this template, store the first error message into the map to
                // be reported. We don't want to collect error message for each and every occurence of a single custom
                // G-code section.
                self.m_placeholder_parser_integration.failed_templates.entry(name.to_string()).or_insert_with(|| what.clone());
                // Insert the macro error message into the G-code.
                format!("\n!!!!! Failed to process the custom G-code template {name}\n{what}!!!!! End of an error report for the custom G-code template {name}\n\n")
            }
        }
    }

    fn placeholder_parser_process_impl(&mut self, templ: &str, current_extruder_id: u32, config_override: Option<&DynamicConfig>) -> Result<String, String> {
        let process_config_override = self.build_placeholder_process_config(current_extruder_id, config_override)?;
        let ppi = &mut self.m_placeholder_parser_integration;
        ppi.update_from_gcodewriter(&self.m_writer);
        let output = ppi
            .parser
            .process_outputs(
                templ,
                current_extruder_id,
                Some(&process_config_override),
                Some(&mut ppi.output_config),
                Some(&mut ppi.global_config),
                Some(&mut ppi.context),
            )
            .map_err(|e| e.what().to_string())?;
        ppi.validate_output_vector_variables()?;

        let pos = ppi.output("position");
        if ppi.position != pos {
            // Update G-code writer.
            self.m_writer.set_position(Vec3d::new(pos[0], pos[1], pos[2]));
            let last_pos = self.gcode_to_point(Vec2d::new(pos[0], pos[1]));
            self.set_last_pos(last_pos);
        }

        let ppi = &self.m_placeholder_parser_integration;
        let (e_position, e_retracted, e_restart_extra) = (ppi.output("e_position"), ppi.output("e_retracted"), ppi.output("e_restart_extra"));
        let relative = self.m_writer.config.boolean("use_relative_e_distances");
        for e in self.m_writer.extruders_mut() {
            let eid = e.id() as usize;
            if eid < ppi.num_extruders.min(MAXIMUM_EXTRUDER_NUMBER) {
                if !relative && !is_approx(ppi.e_position[eid], e_position[eid]) {
                    e.set_position(e_position[eid]);
                }
                if !is_approx(ppi.e_retracted[eid], e_retracted[eid]) || !is_approx(ppi.e_restart_extra[eid], e_restart_extra[eid]) {
                    e.set_retracted(e_retracted[eid], e_restart_extra[eid])?;
                }
            }
        }
        Ok(output)
    }

    /// GCode.cpp:3553-3563
    pub(super) fn check_placeholder_parser_failed(&self) -> Result<(), String> {
        let failed = &self.m_placeholder_parser_integration.failed_templates;
        if failed.is_empty() {
            return Ok(());
        }
        // G-code export proceeded, but some of the PlaceholderParser substitutions failed.
        let mut msg = "Failed to generate G-code for invalid custom G-code.\n\n".to_string();
        for (name, error) in failed {
            msg += &format!("{name} {error}\n");
        }
        msg += "Please check the custom G-code or use the default custom G-code.";
        Err(msg)
    }
}
