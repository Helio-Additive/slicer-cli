//! Slicing.cpp: the layer heights. What Snapmaker Orca does as Bambu Studio is `libslic3r::slicing`.

use crate::config_access::{get_at, ConfigAccess};
use libslic3r::config::ConfigBase;
use libslic3r::libslic3r::EPSILON;
use libslic3r::model::{ModelObject, TLayerConfigRanges};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::slicing::{
    self as shared, is_approx, lerp, max_layer_height_from_nozzle, min_layer_height_from_nozzle, LayerHeightEditActionType, SlicingParams as SlicingParameters,
    LAYER_HEIGHT_CHANGE_STEP, MIN_LAYER_HEIGHT,
};
use libslic3r::slicing_adaptive::SlicingAdaptive;

/// Slicing.cpp:62-181 `SlicingParameters SlicingParameters::create_from_config(const PrintConfig &print_config, const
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
    let soluble_interface = object_config.float("support_top_z_distance") == 0.;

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
    params.soluble_interface = soluble_interface;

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
        for &extruder_id in object_extruders {
            params.min_layer_height = params.min_layer_height.max(min_layer_height_from_nozzle(print_config, extruder_id as i32));
            params.max_layer_height = params.max_layer_height.min(max_layer_height_from_nozzle(print_config, extruder_id as i32));
        }
    }
    params.min_layer_height = params.min_layer_height.min(params.layer_height);
    params.max_layer_height = params.max_layer_height.max(params.layer_height);

    // Align with Bambu upstream: the support-object gaps must be taken from config unconditionally.
    params.gap_raft_object = if soluble_interface { 0. } else { object_config.float("raft_contact_distance") };
    //BBS
    params.gap_object_support = object_config.float("support_bottom_z_distance");
    params.gap_support_object = object_config.float("support_top_z_distance");
    if params.gap_object_support <= 0. {
        params.gap_object_support = params.gap_support_object;
    }

    if !print_config.boolean("independent_support_layer_height") {
        params.gap_raft_object = (params.gap_raft_object / layer_height + EPSILON).round() * layer_height;
        params.gap_object_support = (params.gap_object_support / layer_height + EPSILON).round() * layer_height;
        params.gap_support_object = (params.gap_support_object / layer_height + EPSILON).round() * layer_height;
    }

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

/// Slicing.cpp:185-260 `std::vector<coordf_t> layer_height_profile_from_ranges(const SlicingParameters &slicing_params, const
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
        let hi = range.1 .0.min(slicing_params.object_print_z_height());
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

/// Slicing.cpp:262-347 `std::vector<double> layer_height_profile_adaptive(const SlicingParameters &slicing_params, const
/// ModelObject &object, float quality_factor)`
///
/// Based on the work of @platsch
/// Fill layer_height_profile by heights ensuring a prescribed maximum cusp height.
pub fn layer_height_profile_adaptive(slicing_params: &SlicingParameters, object: &ModelObject, quality_factor: f32) -> Vec<f64> {
    // 1) Initialize the SlicingAdaptive class with the object meshes.
    let mut as_ = SlicingAdaptive::default();
    as_.set_slicing_parameters(slicing_params.clone());
    as_.prepare(object);

    // 2) Generate layers using the algorithm of @platsch
    let mut layer_height_profile = vec![0., slicing_params.first_object_layer_height];
    if slicing_params.first_object_layer_height_fixed() {
        layer_height_profile.push(slicing_params.first_object_layer_height);
        layer_height_profile.push(slicing_params.first_object_layer_height);
    }
    let mut print_z = slicing_params.first_object_layer_height;
    // last facet visited by the as.next_layer_height() function, where the facets are sorted by their increasing Z span.
    let mut current_facet: usize = 0;
    // loop until we have at least one layer and the max slice_z reaches the object height
    while print_z + EPSILON < slicing_params.object_print_z_height() {
        let mut height = slicing_params.max_layer_height as f32;
        // determine next layer height
        let cusp_height = as_.next_layer_height(print_z as f32, quality_factor, &mut current_facet);

        height = cusp_height.min(height);

        //BBS: avoid the layer height change to be too steep
        let last_height = *layer_height_profile.last().unwrap();
        if last_height < height as f64 && height as f64 - last_height > LAYER_HEIGHT_CHANGE_STEP {
            height = (last_height + LAYER_HEIGHT_CHANGE_STEP) as f32;
        } else if last_height > height as f64 && last_height - height as f64 > LAYER_HEIGHT_CHANGE_STEP {
            height = (last_height - LAYER_HEIGHT_CHANGE_STEP) as f32;
        }

        for (range, options) in object.layer_config_ranges.iter() {
            if print_z >= range.0 .0 && print_z <= range.1 .0 {
                height = range_layer_height(options) as f32;
                break;
            }
        }

        layer_height_profile.push(print_z);
        layer_height_profile.push(height as f64);
        print_z += height as f64;
    }

    let z_gap = slicing_params.object_print_z_height() - layer_height_profile[layer_height_profile.len() - 2];
    if z_gap > 0. {
        layer_height_profile.push(slicing_params.object_print_z_height());
        layer_height_profile.push(z_gap.clamp(slicing_params.min_layer_height, slicing_params.max_layer_height));
    }

    layer_height_profile
}

/// Slicing.cpp:458-651 `void adjust_layer_height_profile(const ModelObject &model_object, const SlicingParameters
/// &slicing_params, std::vector<coordf_t> &layer_height_profile, coordf_t z, coordf_t layer_thickness_delta, coordf_t
/// band_width, LayerHeightEditActionType action)`: Bambu Studio's, which a height range near `z` stops, over the height
/// without the compensation of the shrinkage.
pub fn adjust_layer_height_profile(
    model_object: &ModelObject,
    slicing_params: &SlicingParameters,
    layer_height_profile: &mut Vec<f64>,
    z: f64,
    layer_thickness_delta: f64,
    band_width: f64,
    action: LayerHeightEditActionType,
) {
    // 1) Get the current layer thickness at z.
    let mut current_layer_height = slicing_params.layer_height;
    for i in (0..layer_height_profile.len()).step_by(2) {
        if i + 2 == layer_height_profile.len() {
            current_layer_height = layer_height_profile[i + 1];
            break;
        } else if layer_height_profile[i + 2] > z {
            let (z1, h1, z2, h2) = (layer_height_profile[i], layer_height_profile[i + 1], layer_height_profile[i + 2], layer_height_profile[i + 3]);
            current_layer_height = lerp(h1, h2, (z - z1) / (z2 - z1));
            break;
        }
    }

    for range in model_object.layer_config_ranges.keys() {
        if z >= range.0 .0 - current_layer_height && z <= range.1 .0 + current_layer_height {
            return;
        }
    }

    let uncompensated = SlicingParameters { object_print_z_max: slicing_params.object_print_z_uncompensated_max, ..slicing_params.clone() };
    shared::adjust_layer_height_profile(&uncompensated, layer_height_profile, z, layer_thickness_delta, band_width, action);
}

/// Slicing.cpp:746-807 `std::vector<coordf_t> generate_object_layers(const SlicingParameters &slicing_params, const
/// std::vector<coordf_t> &layer_height_profile, bool is_precise_z_height)`
///
/// Produce object layers as pairs of low / high layer boundaries, stored into a linear vector.
pub fn generate_object_layers(slicing_params: &SlicingParameters, layer_height_profile: &[f64], is_precise_z_height: bool) -> Vec<f64> {
    debug_assert!(!layer_height_profile.is_empty());

    let mut print_z = 0.;
    let mut out: Vec<f64> = Vec::new();

    if slicing_params.first_object_layer_height_fixed() {
        out.push(0.);
        print_z = slicing_params.first_object_layer_height;
        out.push(print_z);
    }

    // Orca: XYZ shrinkage compensation
    let shrinkage_compensation_z = slicing_params.object_shrinkage_compensation_z;
    let mut idx_layer_height_profile = 0;
    // loop until we have at least one layer and the max slice_z reaches the object height
    let mut slice_z = print_z + 0.5 * slicing_params.min_layer_height;
    while slice_z < slicing_params.object_print_z_height() {
        let mut height = slicing_params.min_layer_height;
        if idx_layer_height_profile < layer_height_profile.len() {
            let mut next = idx_layer_height_profile + 2;
            // Orca: XYZ shrinkage compensation
            while !(next >= layer_height_profile.len() || slice_z < layer_height_profile[next] * shrinkage_compensation_z) {
                idx_layer_height_profile = next;
                next += 2;
            }
            // Orca: XYZ shrinkage compensation
            let z1 = layer_height_profile[idx_layer_height_profile] * shrinkage_compensation_z;
            let h1 = layer_height_profile[idx_layer_height_profile + 1];
            height = h1;
            if next < layer_height_profile.len() {
                // Orca: XYZ shrinkage compensation
                let z2 = layer_height_profile[next] * shrinkage_compensation_z;
                let h2 = layer_height_profile[next + 1];
                height = lerp(h1, h2, (slice_z - z1) / (z2 - z1));
            }
        }
        slice_z = print_z + 0.5 * height;
        if slice_z >= slicing_params.object_print_z_height() {
            break;
        }
        out.push(print_z);
        print_z += height;
        slice_z = print_z + 0.5 * slicing_params.min_layer_height;
        out.push(print_z);
    }

    if is_precise_z_height {
        shared::adjust_layer_series_to_align_object_height(slicing_params, &mut out);
    }
    out
}
