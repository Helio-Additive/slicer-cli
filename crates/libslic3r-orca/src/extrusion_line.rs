//! Arachne/utils/ExtrusionLine.cpp. `ExtrusionLine::simplify()` is Snapmaker Orca's text but for what it takes for nothing.

use libslic3r::arachne::wall_tool_paths::SimplifyTolerances;
use libslic3r_snapmaker::libslic3r::{scaled_epsilon, SCALING_FACTOR};

/// ExtrusionLine.hpp:40 `inline coord_t colinear_vertex_tolerance() { return coord_t(SCALED_EPSILON); }`
pub fn colinear_vertex_tolerance() -> i64 {
    scaled_epsilon() as i64
}

/// The limits of `ExtrusionLine::simplify()` (ExtrusionLine.cpp:112-146), which are those of `simplify(Polygon &, ...)`
/// (WallToolPaths.cpp:150-201) too. `length2` and `height_2` are squared, so they are compared with squared values.
pub fn simplify_tolerances() -> SimplifyTolerances {
    let sqr = |x: i64| x * x;
    SimplifyTolerances {
        // Checking if the segment's length is smaller than 5 microns (0.005mm).
        smallest_length_squared: sqr((0.005 / SCALING_FACTOR) as i64),
        colinear_height_squared: sqr(colinear_vertex_tolerance()),
        colinear_distance: colinear_vertex_tolerance() as f64,
        // Squared in double: nearly parallel lines can meet metres away, which overflows int64.
        intersection_distance_in_double: true,
    }
}
