// cli_plate_pictures.hpp — the plate pictures of an exported project and the
// G-code thumbnails, drawn as the official command lines draw them.
#pragma once

#include "plate_pictures/plate_pictures_port.hpp"

#include "libslic3r/Format/bbs_3mf.hpp"
#include "libslic3r/Point.hpp"

#include <string>
#include <vector>

struct CliOptions;

namespace slicer_cli {

/// The pictures one export drew, kept until the writer has read them.
struct ExportPictures {
    std::vector<pictures::PlatePictures> plates;   // one per plate of the export
    std::vector<int> drawn;      // the plates that got a new main picture, by number
    std::string not_drawn;       // why none could be drawn (GL did not start), or empty
    std::string renderer;        // the GL renderer that drew them
    double seconds = 0.;         // time spent drawing, GL start included
};

/// Draws the pictures a sliced plate of the export lacks, as the official
/// command line's thumbnail stage does (BambuStudio.cpp 8099-8483 at 56a57d0,
/// OrcaSlicer.cpp 7433-7900 at f92a7c0, Snapmaker_Orca.cpp 5370-5790 at
/// bac6fd5): the main picture when the plate keeps none, the no-light picture
/// when it has none, the top and pick pictures when it lacks either, unless
/// --skip-useless-pick leaves them out for a plate of one object or of more
/// than 64. A plate not in `sliced` gets none. Each drawn picture is set on
/// its PlateData as the official sets it (plate_thumbnail, and the
/// "valid_no_light", "valid_top", "valid_pick" names the writer reads as
/// present) and on `store`'s lists. `model` is the export's model, at its
/// place in the scene; `plate_origins` the plates' places (index = plate).
/// With --no-plate-pictures nothing is drawn.
ExportPictures draw_export_pictures(const CliOptions& o, Slic3r::Model& model, const Slic3r::DynamicPrintConfig& config,
                                    Slic3r::PlateDataPtrs& plates, const std::vector<Slic3r::Vec2d>& plate_origins,
                                    const std::vector<bool>& sliced, const std::vector<int>& plate_object_counts,
                                    bool skip_useless_pick, Slic3r::StoreParams& store);

/// The G-code thumbnail callback for export_gcode: Bambu Studio's command line
/// draws the printer's thumbnail sizes for a printer that is not a Bambu Lab
/// one (BambuStudio.cpp 7738-7746); the other engines' draw none. nullptr when
/// the engine draws none, the printer is a Bambu Lab one, --no-plate-pictures
/// was given, or OpenGL did not start (`why` then says so).
Slic3r::ThumbnailsGeneratorCallback gcode_thumbnail_callback(const CliOptions& o, Slic3r::Model& model,
                                                             const Slic3r::DynamicPrintConfig& config,
                                                             const std::vector<Slic3r::Vec2d>& plate_origins,
                                                             bool is_bbl_printer, std::string& why);

} // namespace slicer_cli
