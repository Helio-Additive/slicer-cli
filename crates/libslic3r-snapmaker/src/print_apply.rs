//! Snapmaker Orca's `PrintApply.cpp` where it is not Bambu Studio's.

use libslic3r::config::ConfigOptionResolver;
use libslic3r::model::{Model, ModelConfig};
use libslic3r::print_config::config_def::DynamicPrintConfig;

/// PrintApply.cpp:1311-1327, in `Print::apply()`
pub fn model_uses_scarf_seam(model: &Model, config: &DynamicPrintConfig) -> bool {
    let scarf = |opt: Option<&dyn libslic3r::config::ConfigOption>| opt.and_then(|opt| opt.get_int().ok()).is_some_and(|kind| kind != 0);
    let opt_has_scarf_joint_seam = |c: &ModelConfig| scarf(c.option("seam_slope_type"));
    model.objects.iter().any(|object| {
        scarf(object.get_config_value(config, "seam_slope_type"))
            || object.volumes.iter().any(|volume| opt_has_scarf_joint_seam(&volume.config))
            || object.layer_config_ranges.values().any(opt_has_scarf_joint_seam)
    })
}
