#ifndef slic3r_PelletSinglePath_hpp_
#define slic3r_PelletSinglePath_hpp_

// From GingerSlicer (https://github.com/gingeradditive/GingerSlicer, AGPL-3.0, commit 0df904f1),
// src/libslic3r/Fill/FillBase.cpp and FillRectilinear.cpp: infill printed as one continuous path.
// Pellet printers only: FillParams::connect_polygons is false for every other printer.

#include "FillBase.hpp"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <map>
#include <queue>
#include <set>
#include <boost/log/trivial.hpp>

namespace Slic3r {

// Joins the lines of a line pattern into one path per island and appends it to polylines_out. With more
// than one line per wall the lines are joined first and doubled after, so the result is one closed loop.
void pellet_single_path_lines(Polylines &&lines, const ExPolygon &surface, Polylines &polylines_out, double spacing,
                              const FillParams &params, double min_length = 0.);

} // namespace Slic3r

#endif // slic3r_PelletSinglePath_hpp_
