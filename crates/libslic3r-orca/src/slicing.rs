//! Slicing.cpp: the layer heights. What OrcaSlicer does as Snapmaker Orca is `libslic3r_snapmaker::slicing`.

use libslic3r::config::ConfigBase;
use libslic3r::libslic3r::EPSILON;
use libslic3r::model::{ModelObject, TLayerConfigRanges};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::slicing::{is_approx, max_layer_height_from_nozzle, min_layer_height_from_nozzle, SlicingParams as SlicingParameters, MIN_LAYER_HEIGHT};
use libslic3r_snapmaker::config_access::{get_at, ConfigAccess};

/// Slicing.cpp:71-240 `SlicingParameters SlicingParameters::create_from_config(const PrintConfig &print_config, const
/// PrintObjectConfig &object_config, coordf_t object_height, const std::vector<unsigned int> &object_extruders, const Vec3d
/// &object_shrinkage_compensation)`
///
/// A product that is added in one expression is contracted to a fused multiply-add, as the C++ compiler does on arm64.
pub fn create_from_config(
    print_config: &DynamicPrintConfig,
    object_config: &DynamicPrintConfig,
    object_height: f64,
    object_extruders: &[u32],
    object_shrinkage_compensation: &libslic3r::geometry::geometry::Vec3d,
) -> SlicingParameters {
    let layer_height = object_config.float("layer_height");
    let initial_layer_print_height =
        if print_config.float("initial_layer_print_height") <= 0. { layer_height } else { print_config.float("initial_layer_print_height") };
    let support_filament = object_config.int("support_filament");
    let support_interface_filament = object_config.int("support_interface_filament");
    // If object_config.support_filament == 0 resp. object_config.support_interface_filament == 0,
    // print_config.nozzle_diameter.get_at(size_t(-1)) returns the 0th nozzle diameter,
    // which is consistent with the requirement that if support_filament == 0 resp. support_interface_filament == 0,
    // support will not trigger tool change, but it will use the current nozzle instead.
    // In that case all the nozzles have to be of the same diameter.
    let nozzle_diameter = |filament: i32| *get_at(print_config.floats("nozzle_diameter"), (filament - 1) as usize, "nozzle_diameter");
    let support_material_extruder_dmr = nozzle_diameter(support_filament);
    let support_material_interface_extruder_dmr = nozzle_diameter(support_interface_filament);

    // ORCA: store Z distance
    let support_top_z_gap = object_config.float("support_top_z_distance");
    let support_bottom_z_gap = object_config.float("support_bottom_z_distance");
    let raft_z_gap = object_config.float("raft_contact_distance");

    // ORCA: Zero-gap interface detection (asymmetric)
    let zero_top_z_contact = support_top_z_gap == 0.;
    // Has some top interface layers
    let zero_gap_interface_top = object_config.int("support_interface_top_layers") > 0 && zero_top_z_contact;
    // Has some bottom interface layers. Negative value means "use same as top".
    let zero_gap_interface_bottom = (if object_config.int("support_interface_bottom_layers") < 0 {
        object_config.int("support_interface_top_layers")
    } else {
        object_config.int("support_interface_bottom_layers")
    }) > 0
        && (support_bottom_z_gap == 0. || zero_top_z_contact);
    let zero_gap_interface_raft = raft_z_gap == 0. || zero_top_z_contact;

    let mut params = SlicingParameters::zero_initialized();
    params.layer_height = layer_height;
    params.first_print_layer_height = initial_layer_print_height;
    params.first_object_layer_height = initial_layer_print_height;
    params.object_print_z_min = 0.;
    // Orca: XYZ filament compensation
    params.object_print_z_max = object_height * object_shrinkage_compensation.z;
    params.object_print_z_uncompensated_max = object_height;
    params.object_shrinkage_compensation_z = object_shrinkage_compensation.z;
    params.base_raft_layers = object_config.int("raft_layers") as usize;
    params.zero_gap_interface_top = zero_gap_interface_top;
    params.zero_gap_interface_bottom = zero_gap_interface_bottom;
    params.zero_gap_interface_raft = zero_gap_interface_raft;

    // Miniumum/maximum of the minimum layer height over all extruders.
    params.min_layer_height = MIN_LAYER_HEIGHT;
    params.max_layer_height = f64::MAX;
    if object_config.boolean("enable_support") || params.base_raft_layers > 0 || object_config.int("enforce_support_layers") > 0 {
        // Has some form of support. Add the support layers to the minimum / maximum layer height limits.
        params.min_layer_height =
            min_layer_height_from_nozzle(print_config, support_filament).max(min_layer_height_from_nozzle(print_config, support_interface_filament));
        params.max_layer_height =
            max_layer_height_from_nozzle(print_config, support_filament).min(max_layer_height_from_nozzle(print_config, support_interface_filament));
        params.max_suport_layer_height = params.max_layer_height;
    }
    if object_extruders.is_empty() {
        params.min_layer_height = params.min_layer_height.max(min_layer_height_from_nozzle(print_config, 0));
        params.max_layer_height = params.max_layer_height.min(max_layer_height_from_nozzle(print_config, 0));
    } else {
        // Orca: object_extruders are 0-based, the extruder the limits are read from is 1-based like support_filament.
        for &extruder_id in object_extruders {
            params.min_layer_height = params.min_layer_height.max(min_layer_height_from_nozzle(print_config, extruder_id as i32 + 1));
            params.max_layer_height = params.max_layer_height.min(max_layer_height_from_nozzle(print_config, extruder_id as i32 + 1));
        }
    }
    params.min_layer_height = params.min_layer_height.min(params.layer_height);
    params.max_layer_height = params.max_layer_height.max(params.layer_height);

    // ORCA: Gap assignment
    let independent_support_layer_height = print_config.boolean("independent_support_layer_height");
    let gap = |zero_gap: bool, distance: f64| {
        if zero_gap {
            0.
        } else if !independent_support_layer_height {
            (distance / layer_height + EPSILON).round() * layer_height
        } else {
            distance
        }
    };
    // ORCA: Raft contact (raft -> object)
    params.gap_raft_object = gap(zero_gap_interface_raft, raft_z_gap);
    // ORCA: BOTTOM contact (object -> support)
    params.gap_object_support = gap(zero_gap_interface_bottom, support_bottom_z_gap);
    // ORCA: TOP contact (support -> object)
    params.gap_support_object = gap(zero_gap_interface_top, support_top_z_gap);

    if params.base_raft_layers > 0 {
        params.interface_raft_layers = (params.base_raft_layers + 1) / 2;
        params.base_raft_layers -= params.interface_raft_layers;
        // Use as large as possible layer height for the intermediate raft layers.
        params.base_raft_layer_height = params.layer_height.max(0.75 * support_material_extruder_dmr);
        params.interface_raft_layer_height = params.layer_height.max(0.75 * support_material_interface_extruder_dmr);
        params.first_object_layer_bridging = false;
        params.contact_raft_layer_height = params.layer_height.max(0.75 * support_material_interface_extruder_dmr);
        params.first_object_layer_height = params.layer_height;
    }

    if params.has_raft() {
        // Raise first object layer Z by the thickness of the raft itself plus the extra distance required by the support material logic.
        //FIXME The last raft layer is the contact layer, which shall be printed with a bridging flow for ease of separation. Currently it is not the case.
        if params.raft_layers() == 1 {
            // There is only the contact layer.
            params.contact_raft_layer_height = initial_layer_print_height;
            params.raft_contact_top_z = initial_layer_print_height;
        } else {
            debug_assert!(params.base_raft_layers > 0);
            debug_assert!(params.interface_raft_layers > 0);
            // Number of the base raft layers is decreased by the first layer.
            params.raft_base_top_z = ((params.base_raft_layers - 1) as f64).mul_add(params.base_raft_layer_height, initial_layer_print_height);
            // Number of the interface raft layers is decreased by the contact layer.
            params.raft_interface_top_z = ((params.interface_raft_layers - 1) as f64).mul_add(params.interface_raft_layer_height, params.raft_base_top_z);
            params.raft_contact_top_z = params.raft_interface_top_z + params.contact_raft_layer_height;
        }
        let print_z = params.raft_contact_top_z + params.gap_raft_object;
        params.object_print_z_min = print_z;
        params.object_print_z_max += print_z;
        params.object_print_z_uncompensated_max += print_z;
    }

    params.valid = true;
    params
}

/// `config.option("layer_height")->getFloat()` of a height range.
fn range_layer_height(config: &libslic3r::model::ModelConfig) -> f64 {
    config.option("layer_height").and_then(|o| o.get_float().ok()).expect("layer_height of a height range")
}

/// Slicing.cpp:244-315 `std::vector<coordf_t> layer_height_profile_from_ranges(const SlicingParameters &slicing_params, const
/// t_layer_config_ranges &layer_config_ranges)`
///
/// Convert layer_config_ranges to layer_height_profile. Both are referenced to z=0, meaning the raft layers are not accounted for
/// in the height profile and the printed object may be lifted by the raft thickness at the time of the G-code generation.
pub fn layer_height_profile_from_ranges(slicing_params: &SlicingParameters, layer_config_ranges: &TLayerConfigRanges) -> Vec<f64> {
    // 1) If there are any height ranges, trim one by the other to make them non-overlapping. Insert the 1st layer if fixed.
    let mut ranges_non_overlapping: Vec<((f64, f64), f64)> = Vec::with_capacity(layer_config_ranges.len() * 4);
    if slicing_params.first_object_layer_height_fixed() {
        ranges_non_overlapping.push(((0., slicing_params.first_object_layer_height), slicing_params.first_object_layer_height));
    }
    // The height ranges are sorted lexicographically by low / high layer boundaries.
    for (range, config) in layer_config_ranges.iter() {
        let mut lo = range.0 .0;
        let hi = range.1 .0.min(slicing_params.object_print_z_uncompensated_height());
        let height = range_layer_height(config);
        if let Some(last) = ranges_non_overlapping.last() {
            // Trim current low with the last high.
            lo = lo.max(last.0 .1);
        }
        if lo + EPSILON < hi {
            // Ignore too narrow ranges.
            ranges_non_overlapping.push(((lo, hi), height));
        }
    }

    // 2) Convert the trimmed ranges to a height profile, fill in the undefined intervals between z=0 and z=slicing_params.object_print_z_max()
    // with slicing_params.layer_height
    let mut layer_height_profile: Vec<f64> = Vec::new();
    let last_z = |profile: &[f64]| if profile.is_empty() { 0. } else { profile[profile.len() - 2] };
    let lh_append = |profile: &mut Vec<f64>, z: f64, layer_height: f64| {
        let n = profile.len();
        if n != 0 {
            let last_z_matches = is_approx(profile[n - 2], z);
            let last_h_matches = is_approx(profile[n - 1], layer_height);
            if last_h_matches {
                if last_z_matches {
                    // Drop a duplicate.
                    return;
                }
                if n >= 4 && is_approx(profile[n - 3], layer_height) {
                    // Third repetition of the same layer_height. Update z of the last entry.
                    profile[n - 2] = z;
                    return;
                }
            }
        }
        profile.push(z);
        profile.push(layer_height);
    };

    for &((lo, hi), height) in &ranges_non_overlapping {
        let z = last_z(&layer_height_profile);
        if lo > z + EPSILON {
            // Insert a step of normal layer height.
            lh_append(&mut layer_height_profile, z, slicing_params.layer_height);
            lh_append(&mut layer_height_profile, lo, slicing_params.layer_height);
        }
        // Insert a step of the overriden layer height.
        lh_append(&mut layer_height_profile, lo, height);
        lh_append(&mut layer_height_profile, hi, height);
    }

    let z = last_z(&layer_height_profile);
    if z < slicing_params.object_print_z_uncompensated_height() {
        // Insert a step of normal layer height up to the object top.
        lh_append(&mut layer_height_profile, z, slicing_params.layer_height);
        lh_append(&mut layer_height_profile, slicing_params.object_print_z_uncompensated_height(), slicing_params.layer_height);
    }

    layer_height_profile
}

/// PrintObject.cpp:4604-4633 `bool PrintObject::update_layer_height_profile(const ModelObject &model_object, const
/// SlicingParameters &slicing_parameters, std::vector<coordf_t> &layer_height_profile)`
pub fn update_layer_height_profile(model_object: &ModelObject, slicing_parameters: &SlicingParameters, layer_height_profile: &mut Vec<f64>) -> bool {
    let mut updated = false;

    if layer_height_profile.is_empty() {
        *layer_height_profile = model_object.layer_height_profile.get();
        // The layer height returned is sampled with high density for the UI layer height painting
        // and smoothing tool to work.
        updated = true;
    }

    // Verify the layer_height_profile.
    if !layer_height_profile.is_empty()
        // Must not be of even length.
        && ((layer_height_profile.len() & 1) != 0
            // Last entry must be at the top of the object.
            || (layer_height_profile[layer_height_profile.len() - 2] - slicing_parameters.object_print_z_uncompensated_max + slicing_parameters.object_print_z_min).abs()
                > 1e-3)
    {
        layer_height_profile.clear();
    }

    if layer_height_profile.is_empty() || layer_height_profile[1] != slicing_parameters.first_object_layer_height {
        *layer_height_profile = layer_height_profile_from_ranges(slicing_parameters, &model_object.layer_config_ranges);
        // The layer height profile is already compressed.
        updated = true;
    }

    updated
}
