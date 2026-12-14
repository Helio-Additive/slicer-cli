// cli_orient_report.hpp — what the engine weighed when --orient turned an object.
//
// The engine's Auto Orient scores a set of candidate orientations and turns the
// object to the least unprintable one (AutoOrienter::process: Orient.cpp
// 117-184 at 56a57d0 for BambuStudio, 135-206 at f92a7c0 for OrcaSlicer,
// 113-179 at bac6fd5 for Snapmaker Orca). It returns the pick alone. What it
// weighed leaves it as log lines of level info, one per candidate and one for
// the pick, the same on all three engines (lines 150 and 181, 167 and 202,
// 145 and 175):
//
//   orientation:-0.0000 -0.0000  1.0000, cost:625.0, 3262.5, 2800.0, 228.5, 0.0, 0.0, 0.1
//   best: 0.000000 -1.000000 -0.000000, costs:80.7, 585.0, 1245.0, 96.7, 73.6, 0.0, 0.1
//
// The numbers after "cost" are CostItems::field_values (lines 48-53, 66-71,
// 46-51): overhang, bottom, bottom_hull, contour, area_laf, area_projected,
// unprintability, to one decimal, with a tab after each comma.
//
// A caller that keeps only the event stream never sees those lines. This reads
// them while the engine orients one object and reports them as one event, with
// the numbers the engine wrote.
#pragma once

#include <functional>
#include <string>

#include <nlohmann/json.hpp>

namespace slicer_cli {

/// Runs `orient`, the engine's Auto Orient of the object named `object`, and
/// returns the `orientation` event for it: every orientation the engine
/// weighed (`candidates`, in the engine's order) and its pick (`best`), each
/// with its direction and the seven numbers of its line. Null when the engine
/// logged no candidate or no pick: --debug below 3 turns its info lines off.
nlohmann::json orientations_weighed(const std::string& object, const std::function<void()>& orient);

} // namespace slicer_cli
