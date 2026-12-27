// From GingerSlicer (https://github.com/gingeradditive/GingerSlicer, AGPL-3.0, commit 0df904f1),
// src/libslic3r/Slicing.cpp and SlicingAdaptive.cpp: thinner layers where the part leans, so that each layer
// rests on the one below. Used for pellet printers only.
#include "Model.hpp"
#include "Slicing.hpp"
#include "SlicingAdaptive.hpp"

#include <algorithm>
#include <limits>

namespace Slic3r {

// The same as in Slicing.cpp.
static const double LAYER_HEIGHT_CHANGE_STEP = 0.04;

namespace {
class PelletSlicingAdaptive : public SlicingAdaptive
{
public:
    // h = max_surface_dist * sin(angle), over the faces at print_z, weighted by their area.
    float next_layer_height_overhang(const float print_z, float max_surface_dist, float min_h, float max_h, size_t &current_facet);
};

float PelletSlicingAdaptive::next_layer_height_overhang(const float print_z, float max_surface_dist, float min_h, float max_h, size_t &current_facet)
{
	float height = max_h;

	// First pass: find all facets intersecting the current slice plane.
	// Use area-weighted average of n_sin instead of strict minimum to be robust
	// against tessellation noise: small triangles with outlier normals don't dominate.
	size_t ordered_id = current_facet;
	bool first_hit = false;
	float weighted_n_sin_sum = 0.f;
	float weight_sum = 0.f;

	for (; ordered_id < m_faces.size(); ++ordered_id) {
		const std::pair<float, float> &zspan = m_faces[ordered_id].z_span;

		// Facet's minimum is above current layer -> stop (sorted order guarantees no more intersections)
		if (zspan.first >= print_z)
			break;

		// Facet intersects current layer (zspan.second > print_z)
		if (zspan.second > print_z) {
			// Update cursor to first intersecting facet for next iteration
			if (!first_hit) {
				first_hit = true;
				current_facet = ordered_id;
			}

			// Skip nearly-touching facets to avoid numerical issues
			if (zspan.second < print_z + EPSILON)
				continue;

			// Skip nearly-horizontal surfaces (angle < ~10 degrees from horizontal)
			// These are treated as bridges and don't benefit from reduced layer height
			if (m_faces[ordered_id].n_sin < 0.17f)
				continue;

			// Accumulate area-weighted n_sin
			float w = m_faces[ordered_id].area;
			weighted_n_sin_sum += m_faces[ordered_id].n_sin * w;
			weight_sum += w;
		}
	}

	if (weight_sum > 0.f) {
		float avg_n_sin = weighted_n_sin_sum / weight_sum;
		height = max_surface_dist * avg_n_sin;
	}

	// Clamp to valid range.
	// Look-ahead (faces starting above print_z) is handled by the bidirectional
	// smoothing pass in layer_height_profile_from_overhang, which propagates
	// thin layers backward without per-face tessellation sensitivity.
	return std::max(min_h, std::min(height, max_h));
}
} // namespace

std::vector<double> pellet_layer_height_profile_from_overhang(
    const SlicingParameters& slicing_params,
    const ModelObject& object,
    float max_surface_distance,
    float min_layer_height)
{
    // Initialize SlicingAdaptive with mesh data (performs O(N log N) sort)
    PelletSlicingAdaptive as;
    as.set_slicing_parameters(slicing_params);
    as.prepare(object);

    std::vector<double> layer_height_profile;
    // The heights that a height range of the object states, by the index of their z in the profile. Not in
    // GingerSlicer, whose filter and smoothing below change them.
    std::vector<size_t> stated;
    layer_height_profile.push_back(0.0);
    layer_height_profile.push_back(slicing_params.first_object_layer_height);

    // Handle fixed first layer (e.g., raft)
    if (slicing_params.first_object_layer_height_fixed()) {
        layer_height_profile.push_back(slicing_params.first_object_layer_height);
        layer_height_profile.push_back(slicing_params.first_object_layer_height);
    }

    double print_z = slicing_params.first_object_layer_height;
    size_t current_facet = 0;

    // Use nominal layer_height as max, explicit min_layer_height as min
    float max_h = static_cast<float>(slicing_params.layer_height);
    // Not in GingerSlicer: never thinner than the printer allows.
    float min_h = std::max(min_layer_height, static_cast<float>(slicing_params.min_layer_height));

    // Ensure min <= max
    if (min_h > max_h)
        min_h = max_h;

    while (print_z + EPSILON < slicing_params.object_print_z_uncompensated_height()) {
        // Get adaptive height using overhang-based formula
        float height = as.next_layer_height_overhang(
            static_cast<float>(print_z), 
            max_surface_distance, 
            min_h, 
            max_h, 
            current_facet);

        // Respect manual layer config ranges (user overrides). Not in GingerSlicer: the next z is never past the
        // start of a range, and where one range ends and the next one starts, the next one counts.
        double next_start = std::numeric_limits<double>::max();
        bool   in_range   = false;
        for (auto const& [range, options] : object.layer_config_ranges) {
            if (range.second <= print_z + EPSILON || ! options.has("layer_height") || options.opt_float("layer_height") < EPSILON)
                continue;
            if (range.first > print_z + EPSILON) {
                next_start = range.first;
                break;
            }
            if (! in_range) {
                height = static_cast<float>(options.opt_float("layer_height"));
                stated.push_back(layer_height_profile.size());
                in_range = true;
            }
        }

        layer_height_profile.push_back(print_z);
        layer_height_profile.push_back(height);
        print_z = std::min(print_z + height, next_start);
    }

    const auto is_stated = [&stated](size_t z_index) { return std::binary_search(stated.begin(), stated.end(), z_index); };

    // Median filter (window 5) to remove tessellation noise from the raw profile.
    // On coarsely tessellated meshes, the set of active faces changes at triangle
    // z_span boundaries, causing isolated layer height jumps. The median filter
    // removes these outliers while preserving genuine sustained overhang regions.
    if (layer_height_profile.size() >= 12) { // need at least 6 z/h pairs for window 5
        std::vector<double> filtered = layer_height_profile;
        // Profile format: [z0, h0, z1, h1, ...] — heights at odd indices
        for (size_t i = 5; i < layer_height_profile.size() - 4; i += 2) {
            if (is_stated(i - 1))
                continue;
            double vals[5] = {
                layer_height_profile[i - 4],
                layer_height_profile[i - 2],
                layer_height_profile[i],
                layer_height_profile[i + 2],
                layer_height_profile[i + 4]
            };
            // Sort 5 elements to find median (sorting network for 5 values)
            if (vals[0] > vals[1]) std::swap(vals[0], vals[1]);
            if (vals[3] > vals[4]) std::swap(vals[3], vals[4]);
            if (vals[0] > vals[2]) std::swap(vals[0], vals[2]);
            if (vals[1] > vals[2]) std::swap(vals[1], vals[2]);
            if (vals[0] > vals[3]) std::swap(vals[0], vals[3]);
            if (vals[2] > vals[3]) std::swap(vals[2], vals[3]);
            if (vals[1] > vals[4]) std::swap(vals[1], vals[4]);
            if (vals[1] > vals[2]) std::swap(vals[1], vals[2]);
            if (vals[2] > vals[3]) std::swap(vals[2], vals[3]);
            filtered[i] = vals[2]; // median
        }
        layer_height_profile = filtered;
    }

    // Bidirectional smoothing: smooth transitions around minima (overhang regions)
    // This ensures gradual approach TO overhangs while keeping overhang layer heights intact
    // Use proportional step (10% of max layer height) for faster transitions with large layer heights
    double smooth_step = max_h * 0.1;
    if (smooth_step < LAYER_HEIGHT_CHANGE_STEP)
        smooth_step = LAYER_HEIGHT_CHANGE_STEP;
    
    if (layer_height_profile.size() >= 4) {
        // Forward pass: limit increases from previous layer
        for (size_t i = 2; i < layer_height_profile.size(); i += 2) {
            double prev_h = layer_height_profile[i - 1];
            double curr_h = layer_height_profile[i + 1];
            if (curr_h > prev_h + smooth_step && ! is_stated(i))
                layer_height_profile[i + 1] = prev_h + smooth_step;
        }
        
        // Backward pass: limit increases from next layer (anticipate overhangs)
        for (size_t i = layer_height_profile.size() - 2; i >= 4; i -= 2) {
            double curr_h = layer_height_profile[i - 1];
            double next_h = layer_height_profile[i + 1];
            if (curr_h > next_h + smooth_step && ! is_stated(i - 2))
                layer_height_profile[i - 1] = next_h + smooth_step;
        }
    }

    // A step where a stated height starts or ends, as in layer_height_profile_from_ranges(): between two entries
    // of the profile the engine blends their heights.
    std::vector<double> stepped;
    for (size_t i = 0; i < layer_height_profile.size(); i += 2) {
        if (i >= 2 && (is_stated(i) || is_stated(i - 2)) && layer_height_profile[i + 1] != layer_height_profile[i - 1])
            stepped.insert(stepped.end(), { layer_height_profile[i], layer_height_profile[i - 1] });
        stepped.insert(stepped.end(), { layer_height_profile[i], layer_height_profile[i + 1] });
    }
    layer_height_profile = std::move(stepped);

    // Close profile at object top (after smoothing to avoid propagating small closing layer)
    double z_gap = slicing_params.object_print_z_uncompensated_height() - *(layer_height_profile.end() - 2);
    if (z_gap > 0.0) {
        layer_height_profile.push_back(slicing_params.object_print_z_uncompensated_height());
        layer_height_profile.push_back(std::clamp(z_gap, static_cast<double>(min_h), static_cast<double>(max_h)));
    }

    return layer_height_profile;
}

} // namespace Slic3r
