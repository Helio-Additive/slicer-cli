//! `PelletAdaptiveLayers.cpp` of `libslic3r/orcaslicer-pellet/files`: thinner layers where the part leans, so that each layer
//! rests on the one below. Used for pellet printers only.

use crate::gcode::pellet_g_code::is_pellet_printer;
use libslic3r::config::ConfigBase;
use libslic3r::libslic3r::EPSILON;
use libslic3r::model::ModelObject;
use libslic3r::print::faithful::{Print, PrintObject};
use libslic3r::slicing::SlicingParams as SlicingParameters;
use libslic3r::slicing_adaptive::SlicingAdaptive;
use libslic3r_snapmaker::config_access::ConfigAccess;

/// The same as in Slicing.cpp.
const LAYER_HEIGHT_CHANGE_STEP: f64 = 0.04;

/// 0006-adaptive-layers.patch, PrintObject.cpp `bool PrintObject::has_pellet_adaptive_layers() const`
pub fn has_pellet_adaptive_layers(print: &Print, object: &PrintObject) -> bool {
    is_pellet_printer(print.config()) && object.config().boolean("pellet_adaptive_layer_height")
}

/// 0006-adaptive-layers.patch, PrintObject.cpp `void PrintObject::sliced_layer_height_profile(std::vector<coordf_t>
/// &layer_height_profile) const`: `update_layer_height_profile()` with the adaptive layers of a pellet printer, for slicing and
/// for the checks before it.
pub fn sliced_layer_height_profile(print: &Print, object: &PrintObject, layer_height_profile: &mut Vec<f64>) {
    if has_pellet_adaptive_layers(print, object) {
        *layer_height_profile = pellet_layer_height_profile_from_overhang(
            object.slicing_parameters(),
            object.model_object(print),
            object.config().float("adaptive_layer_surface_step") as f32,
            object.config().float("adaptive_layer_min_height") as f32,
        );
    } else {
        crate::slicing::update_layer_height_profile(object.model_object(print), object.slicing_parameters(), layer_height_profile);
    }
}

/// PelletAdaptiveLayers.cpp:18-78 `PelletSlicingAdaptive::next_layer_height_overhang`: h = max_surface_dist * sin(angle), over
/// the faces at print_z, weighted by their area.
fn next_layer_height_overhang(adaptive: &SlicingAdaptive, print_z: f32, max_surface_dist: f32, min_h: f32, max_h: f32, current_facet: &mut usize) -> f32 {
    let faces = adaptive.faces();
    let mut height = max_h;

    // First pass: find all facets intersecting the current slice plane.
    // Use area-weighted average of n_sin instead of strict minimum to be robust
    // against tessellation noise: small triangles with outlier normals don't dominate.
    let mut first_hit = false;
    let mut weighted_n_sin_sum = 0.0_f32;
    let mut weight_sum = 0.0_f32;

    for (ordered_id, face) in faces.iter().enumerate().skip(*current_facet) {
        let zspan = face.z_span;

        // Facet's minimum is above current layer -> stop (sorted order guarantees no more intersections)
        if zspan.0 >= print_z {
            break;
        }

        // Facet intersects current layer (zspan.second > print_z)
        if zspan.1 > print_z {
            // Update cursor to first intersecting facet for next iteration
            if !first_hit {
                first_hit = true;
                *current_facet = ordered_id;
            }

            // Skip nearly-touching facets to avoid numerical issues
            if f64::from(zspan.1) < f64::from(print_z) + EPSILON {
                continue;
            }

            // Skip nearly-horizontal surfaces (angle < ~10 degrees from horizontal)
            // These are treated as bridges and don't benefit from reduced layer height
            if face.n_sin < 0.17 {
                continue;
            }

            // Accumulate area-weighted n_sin
            let w = face.area;
            weighted_n_sin_sum = face.n_sin.mul_add(w, weighted_n_sin_sum);
            weight_sum += w;
        }
    }

    if weight_sum > 0.0 {
        let avg_n_sin = weighted_n_sin_sum / weight_sum;
        height = max_surface_dist * avg_n_sin;
    }

    // Clamp to valid range.
    // Look-ahead (faces starting above print_z) is handled by the bidirectional
    // smoothing pass in layer_height_profile_from_overhang, which propagates
    // thin layers backward without per-face tessellation sensitivity.
    // `std::max(min_h, std::min(height, max_h))`
    let height = if max_h < height { max_h } else { height };
    if min_h < height {
        height
    } else {
        min_h
    }
}

/// PelletAdaptiveLayers.cpp:81-238
pub fn pellet_layer_height_profile_from_overhang(slicing_params: &SlicingParameters, object: &ModelObject, max_surface_distance: f32, min_layer_height: f32) -> Vec<f64> {
    // Initialize SlicingAdaptive with mesh data (performs O(N log N) sort)
    let mut adaptive = SlicingAdaptive::default();
    adaptive.set_slicing_parameters(slicing_params.clone());
    adaptive.prepare(object);

    // The heights that a height range of the object states, by the index of their z in the profile. Not in
    // GingerSlicer, whose filter and smoothing below change them.
    let mut stated: Vec<usize> = Vec::new();
    let mut profile = vec![0.0, slicing_params.first_object_layer_height];

    // Handle fixed first layer (e.g., raft)
    if slicing_params.first_object_layer_height_fixed() {
        profile.push(slicing_params.first_object_layer_height);
        profile.push(slicing_params.first_object_layer_height);
    }

    let mut print_z = slicing_params.first_object_layer_height;
    let mut current_facet = 0;

    // Use nominal layer_height as max, explicit min_layer_height as min
    let max_h = slicing_params.layer_height as f32;
    // Not in GingerSlicer: never thinner than the printer allows. Ensure min <= max.
    let min_h = min_layer_height.max(slicing_params.min_layer_height as f32).min(max_h);
    // Slicing.hpp `object_print_z_uncompensated_height()`
    let object_height = slicing_params.object_print_z_uncompensated_max - slicing_params.object_print_z_min;

    while print_z + EPSILON < object_height {
        // Get adaptive height using overhang-based formula
        let mut height = next_layer_height_overhang(&adaptive, print_z as f32, max_surface_distance, min_h, max_h, &mut current_facet);

        // Respect manual layer config ranges (user overrides). Not in GingerSlicer: the next z is never past the
        // start of a range, and where one range ends and the next one starts, the next one counts.
        let mut next_start = f64::MAX;
        let mut in_range = false;
        for (range, options) in object.layer_config_ranges.iter() {
            let layer_height = options.option("layer_height").and_then(|opt| opt.get_float().ok()).unwrap_or(0.0);
            if range.1 .0 <= print_z + EPSILON || layer_height < EPSILON {
                continue;
            }
            if range.0 .0 > print_z + EPSILON {
                next_start = range.0 .0;
                break;
            }
            if !in_range {
                height = layer_height as f32;
                stated.push(profile.len());
                in_range = true;
            }
        }

        profile.push(print_z);
        profile.push(f64::from(height));
        print_z = (print_z + f64::from(height)).min(next_start);
    }

    let is_stated = |z_index: usize| stated.binary_search(&z_index).is_ok();

    // Median filter (window 5) to remove tessellation noise from the raw profile.
    // On coarsely tessellated meshes, the set of active faces changes at triangle
    // z_span boundaries, causing isolated layer height jumps. The median filter
    // removes these outliers while preserving genuine sustained overhang regions.
    if profile.len() >= 12 {
        // need at least 6 z/h pairs for window 5
        let mut filtered = profile.clone();
        // Profile format: [z0, h0, z1, h1, ...] — heights at odd indices
        for i in (5..profile.len() - 4).step_by(2) {
            if is_stated(i - 1) {
                continue;
            }
            let mut vals = [profile[i - 4], profile[i - 2], profile[i], profile[i + 2], profile[i + 4]];
            // Sort 5 elements to find median (sorting network for 5 values)
            for (a, b) in [(0, 1), (3, 4), (0, 2), (1, 2), (0, 3), (2, 3), (1, 4), (1, 2), (2, 3)] {
                if vals[a] > vals[b] {
                    vals.swap(a, b);
                }
            }
            filtered[i] = vals[2]; // median
        }
        profile = filtered;
    }

    // Bidirectional smoothing: smooth transitions around minima (overhang regions)
    // This ensures gradual approach TO overhangs while keeping overhang layer heights intact
    // Use proportional step (10% of max layer height) for faster transitions with large layer heights
    let smooth_step = (f64::from(max_h) * 0.1).max(LAYER_HEIGHT_CHANGE_STEP);

    if profile.len() >= 4 {
        // Forward pass: limit increases from previous layer
        for i in (2..profile.len()).step_by(2) {
            let prev_h = profile[i - 1];
            if profile[i + 1] > prev_h + smooth_step && !is_stated(i) {
                profile[i + 1] = prev_h + smooth_step;
            }
        }

        // Backward pass: limit increases from next layer (anticipate overhangs)
        for i in (4..=profile.len() - 2).rev().step_by(2) {
            let next_h = profile[i + 1];
            if profile[i - 1] > next_h + smooth_step && !is_stated(i - 2) {
                profile[i - 1] = next_h + smooth_step;
            }
        }
    }

    // A step where a stated height starts or ends, as in layer_height_profile_from_ranges(): between two entries
    // of the profile the engine blends their heights.
    let mut stepped = Vec::with_capacity(profile.len());
    for i in (0..profile.len()).step_by(2) {
        if i >= 2 && (is_stated(i) || is_stated(i - 2)) && profile[i + 1] != profile[i - 1] {
            stepped.extend([profile[i], profile[i - 1]]);
        }
        stepped.extend([profile[i], profile[i + 1]]);
    }
    let mut profile = stepped;

    // Close profile at object top (after smoothing to avoid propagating small closing layer)
    let z_gap = object_height - profile[profile.len() - 2];
    if z_gap > 0.0 {
        profile.push(object_height);
        profile.push(z_gap.clamp(f64::from(min_h), f64::from(max_h)));
    }

    profile
}
