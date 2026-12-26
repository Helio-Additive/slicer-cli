//! Snapmaker Orca's `GCode/AdaptivePAInterpolator.cpp`: pressure advance values from flow rate and acceleration.

use super::pchip_interpolator_helper::PchipInterpolatorHelper;
use crate::c_str::stod;

/// AdaptivePAInterpolator.hpp `class AdaptivePAInterpolator`
#[derive(Default)]
pub struct AdaptivePAInterpolator {
    /// Each acceleration with its flow-rate-to-PA interpolator, by rising acceleration.
    flow_interpolators: Vec<(f64, PchipInterpolatorHelper)>,
    m_is_initialised: bool,
}

impl AdaptivePAInterpolator {
    /// AdaptivePAInterpolator.cpp `parseAndSetData()`: `data` holds lines of PA, flow rate and acceleration.
    pub fn parse_and_set_data(&mut self, data: &str) {
        self.flow_interpolators.clear();
        self.m_is_initialised = self.parse(data).is_some();
    }

    /// Nothing where a conversion of the C++ throws.
    fn parse(&mut self, data: &str) -> Option<()> {
        let mut acc_to_flow_pa: Vec<(f64, Vec<(f64, f64)>)> = Vec::new();
        for line in data.lines() {
            let line = line.strip_suffix(',').unwrap_or(line);
            let mut values = [0.0_f64; 3];
            if !line.is_empty() {
                for (value, text) in values.iter_mut().zip(line.split(',')) {
                    *value = stod(text)?;
                }
            }
            let [pa_value, flow_rate, acceleration] = values;
            match acc_to_flow_pa.binary_search_by(|(acc, _)| acc.total_cmp(&acceleration)) {
                Ok(i) => acc_to_flow_pa[i].1.push((flow_rate, pa_value)),
                Err(i) => acc_to_flow_pa.insert(i, (acceleration, vec![(flow_rate, pa_value)])),
            }
        }

        for (acceleration, data) in acc_to_flow_pa {
            let (flow_rates, pa_values): (Vec<f64>, Vec<f64>) = data.into_iter().unzip();
            // Only set up the interpolator if there are enough data points
            if flow_rates.len() > 1 {
                self.flow_interpolators.push((acceleration, PchipInterpolatorHelper::new(&flow_rates, &pa_values)?));
            }
        }
        Some(())
    }

    /// AdaptivePAInterpolator.cpp `operator()`: the PA value, or -1 if interpolation fails.
    pub fn interpolate(&self, flow_rate: f64, acceleration: f64) -> f64 {
        // Estimate PA value for every flow to PA model for the given flow rate
        let (acc_values, pa_values): (Vec<f64>, Vec<f64>) = self
            .flow_interpolators
            .iter()
            .map(|(acc, interpolator)| (*acc, interpolator.interpolate(flow_rate)))
            .filter(|(_, pa_value)| *pa_value != -1.0)
            .unzip();

        let round = |value: f64| (value * 1000.0).round() / 1000.0; // Rounded to 3 decimal places
        match pa_values.len() {
            0 => -1.0, // Error: Not enough data points for interpolation
            1 => round(pa_values[0]),
            // Interpolate the PA value for the given acceleration value over the estimated PA values.
            _ => PchipInterpolatorHelper::new(&acc_values, &pa_values).map_or(-1.0, |interpolator| round(interpolator.interpolate(acceleration))),
        }
    }

    pub fn is_initialised(&self) -> bool {
        self.m_is_initialised
    }
}
