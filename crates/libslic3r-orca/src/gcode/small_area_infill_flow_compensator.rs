//! OrcaSlicer's `GCode/SmallAreaInfillFlowCompensator.cpp`: modify the flow of extrusion lines inversely
//! proportional to the length of the extrusion line. When infill lines get shorter the flow rate will automatically be
//! reduced to mitigate the effect of small infill areas being over-extruded.

use libslic3r_snapmaker::c_str::stod;
use libslic3r_snapmaker::gcode::pchip_interpolator_helper::PchipInterpolatorHelper;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::print_config::config_def::DynamicPrintConfig;

/// SmallAreaInfillFlowCompensator.cpp:26-29
fn nearly_equal(a: f64, b: f64) -> bool {
    a.next_down() <= b && a.next_up() >= b
}

/// SmallAreaInfillFlowCompensator.hpp:14-35
pub struct SmallAreaInfillFlowCompensator {
    max_modified_length: f64,
    flow_model: PchipInterpolatorHelper,
}

impl SmallAreaInfillFlowCompensator {
    /// SmallAreaInfillFlowCompensator.cpp:35-97: a model that cannot be read stops the export.
    pub fn new(config: &DynamicPrintConfig) -> Result<Self, String> {
        let (lengths, comps) = Self::parse_model(config.strings("small_area_infill_flow_compensation_model"))?;
        let flow_model =
            PchipInterpolatorHelper::new(&lengths, &comps).ok_or("Input vectors must have the same size and contain at least two points.")?;
        Ok(SmallAreaInfillFlowCompensator { max_modified_length: lengths.last().copied().unwrap_or(0.0), flow_model })
    }

    fn parse_model(lines: &[String]) -> Result<(Vec<f64>, Vec<f64>), String> {
        let mut lengths: Vec<f64> = Vec::new();
        let mut comps: Vec<f64> = Vec::new();
        for line in lines {
            let mut values = line.split(',');
            let Some(value) = values.next().map(str::trim).filter(|value| !value.is_empty()) else { continue };
            let error = || format!("Small Area Flow Compensation: Error parsing data point in small area infill compensation model: {line}\n");
            let length = stod(value).ok_or_else(error)?;
            // std::getline() gives no line when nothing follows the comma.
            if let Some(value) = values.next().filter(|_| !line.ends_with(',') || line.matches(',').count() > 1) {
                lengths.push(length);
                comps.push(stod(value).ok_or_else(error)?);
            }
        }

        for (i, &length) in lengths.iter().enumerate() {
            if i == 0 {
                if !nearly_equal(length, 0.0) {
                    return Err("Small Area Flow Compensation: First extrusion length for small area infill compensation model must be 0".to_string());
                }
            } else {
                if nearly_equal(length, 0.0) {
                    return Err("Small Area Flow Compensation: Only the first extrusion length for small area infill compensation model can be 0".to_string());
                }
                if length <= lengths[i - 1] {
                    return Err("Small Area Flow Compensation: Extrusion lengths for subsequent points must be increasing".to_string());
                }
            }
        }

        if comps.windows(2).any(|pair| pair[1] <= pair[0]) {
            return Err("Small Area Flow Compensation: Flow compensation factors must strictly increase with extrusion length".to_string());
        }

        if comps.last().is_some_and(|last| !nearly_equal(*last, 1.0)) {
            return Err("Small Area Flow Compensation: Final compensation factor for small area infill flow compensation model must be 1.0".to_string());
        }
        Ok((lengths, comps))
    }

    /// SmallAreaInfillFlowCompensator.cpp:91-101
    fn flow_comp_model(&self, line_length: f64) -> f64 {
        if line_length == 0.0 || line_length > self.max_modified_length {
            return 1.0;
        }
        self.flow_model.interpolate(line_length)
    }

    /// SmallAreaInfillFlowCompensator.cpp:103-111
    pub fn modify_flow(&self, line_length: f64, d_e: f64, role: ExtrusionRole) -> f64 {
        if matches!(role, ExtrusionRole::SolidInfill | ExtrusionRole::TopSolidInfill | ExtrusionRole::BottomSurface) {
            return d_e * self.flow_comp_model(line_length);
        }
        d_e
    }
}
