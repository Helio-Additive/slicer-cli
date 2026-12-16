#pragma once

#include "cli_run_steps.hpp"
#include "libslic3r/Format/bbs_3mf.hpp"

struct CliOptions;
namespace Slic3r { class Model; class DynamicPrintConfig; }

namespace slicer_cli {

/// --import-positions FILE (slicer_cli only; Bambu Studio 2.9.2): the
/// instance places a desktop arrange exported, laid over a Bambu Studio
/// project instead of the transforms and the arrange (BambuStudio.cpp
/// 2508-2534, 5536-5557, 5929, 7044-7046 at 7aff212;
/// slic3r/GUI/PositionConfigImport.cpp 12-158). The checks come first: a
/// project of Bambu Studio's, none of the flags that move objects, and a
/// file that exists. `plate_data` grows to the file's plate count; the caller
/// then assigns each instance to the plate its place is on, as
/// PartPlateList::rebuild_plates_after_arrangement and reload_all_objects do.
/// Returns false with the refusal in `result`; true when the flag is not
/// given too, with `applied` false.
bool import_positions(const CliOptions& o, bool is_bbl_3mf, Slic3r::Model& model, Slic3r::DynamicPrintConfig& config,
                      Slic3r::PlateDataPtrs& plate_data, bool& applied, StepResult& result);

} // namespace slicer_cli
