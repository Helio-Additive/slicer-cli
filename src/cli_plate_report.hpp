#pragma once

#include <nlohmann/json.hpp>
#include <string>
#include "libslic3r/Point.hpp"
namespace Slic3r { class Print; class PrintObject; class Model; class DynamicPrintConfig; struct GCodeProcessorResult; }

namespace slicer_cli {

struct CliRunContext;
struct PlateOutcome;
void record_plate_statistics(const Slic3r::Print& print, const Slic3r::Model& model,
                                    const Slic3r::DynamicPrintConfig& config, const Slic3r::DynamicPrintConfig& project,
                                    const Slic3r::GCodeProcessorResult& result, PlateOutcome& outcome,
                                    const Slic3r::Vec2d& plate_origin = Slic3r::Vec2d::Zero());
#ifdef ENGINE_BAMBU
/// Bambu Studio writes the filament volume it sums in mm^3 under the label
/// "total filament volume [cm^3]" (GCodeProcessor.cpp 744-753 at 56a57d0), so
/// the number is 1000 times the volume. OrcaSlicer and Snapmaker Orca state
/// cm3 ("filament used [cm3]", GCode.cpp 3259 at f92a7c0, 2408 at bac6fd5).
/// The line of the written G-code gets each value divided by 1000, padded to
/// its old length, so nothing else in the file moves.
void correct_filament_volume_line(const std::string& gcode_path);
#endif
/// A warning when purging takes 30% or more of the plate's filament or of its
/// print time: the slice succeeds, and most of the print is waste.
void warn_purge_waste(PlateOutcome& outcome);
/// Where the regions without support are. The engine's "needs support"
/// warning names the object and the kind only; its check leaves the regions
/// on the object's layers (Layer::sharp_tails and cantilevers, set by
/// TreeSupport::detect_overhangs from PrintObject::is_support_necessary).
/// The engine empties them before the warning is out (clear_support_layers,
/// PrintObject.cpp 1505-1517 at 56a57d0, 1342-1354 at f92a7c0, 842-854 at
/// bac6fd5), so the check is run once more here, from the status callback
/// that delivers the warning, while the object's step is waiting in it. The
/// warning gets the first and last of those layers and their heights.
void add_unsupported_heights(Slic3r::PrintObject& object, nlohmann::json& warning);
#ifdef ENGINE_ORCA
/// After the slice: says once for the plate that this engine does not check
/// whether its tree supports reached the overhangs it found. Bambu Studio does
/// (SlicingSupportIncomplete, PrintObject::warn_uncovered_overhangs,
/// PrintObject.cpp 6230 at 7aff212); neither Orca engine has that check, and
/// its silence read as "every overhang is supported".
void note_support_coverage_not_checked(const Slic3r::Print& print, PlateOutcome& outcome);
#endif
void record_plate_for_export(CliRunContext& context, const Slic3r::Print& print, const Slic3r::Model& model,
                                    const Slic3r::DynamicPrintConfig& config,
                                    Slic3r::GCodeProcessorResult& result, const std::string& gcode_file,
                                    PlateOutcome& outcome, const Slic3r::Vec2d& plate_origin);
bool post_slice_checks(const Slic3r::Print& print, const Slic3r::Model& model,
                              const Slic3r::GCodeProcessorResult& result, PlateOutcome& outcome);

} // namespace slicer_cli
