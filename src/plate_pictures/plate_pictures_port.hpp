// plate_pictures_port.hpp — what each engine's picture port gives the front end.
//
// One implementation per engine, in src/plate_pictures/<engine>/plate_pictures.cpp,
// compiled for that ENGINE only. Each is that engine's official command line
// code for its pictures, with the engine's own GUI renderer copied beside it.
// src/cli_plate_pictures.cpp decides which plates get pictures and hands them
// to the 3MF writer; the GL context is src/cli_gl_context.cpp's.
#pragma once

#include "libslic3r/GCode/ThumbnailData.hpp"
#include "libslic3r/Point.hpp"

#include <memory>
#include <string>
#include <vector>

namespace Slic3r {
class Model;
class DynamicPrintConfig;
}

namespace slicer_cli {
namespace pictures {

/// The pictures of one plate, as the writer takes them (StoreParams
/// thumbnail_data, no_light_thumbnail_data, top_thumbnail_data,
/// pick_thumbnail_data). An empty ThumbnailData is a picture not drawn.
struct PlatePictures {
    Slic3r::ThumbnailData main;
    Slic3r::ThumbnailData no_light;
    Slic3r::ThumbnailData top;
    Slic3r::ThumbnailData pick;
};

/// Which of a plate's pictures to draw.
struct PlateRequest {
    int  plate_index = 0;   // 0-based, the plate_id of ThumbnailsParams
    bool main        = false;
    bool no_light    = false;
    bool top_pick    = false;   // top_N.png and pick_N.png, drawn together
};

class Drawer {
public:
    Drawer();
    ~Drawer();
    Drawer(const Drawer&) = delete;
    Drawer& operator=(const Drawer&) = delete;

    /// The engine's init_opengl_and_colors: the GL manager, the shaders and
    /// one GLVolume per object volume and instance of `model`, coloured with
    /// `config`'s filament_colour. `plate_origins` are the plates' places in
    /// the scene (index = plate index); the plate's build volume is made from
    /// them and `config`'s printable_area and printable_height. An OpenGL
    /// context must be current (make_gl_context_current). Returns false with
    /// `why` when the engine's GL setup or its shader fails.
    bool init(Slic3r::Model& model, const Slic3r::DynamicPrintConfig& config,
              const std::vector<Slic3r::Vec2d>& plate_origins, std::string& why);

    /// The plates' places in the scene (index = plate index), from which the
    /// plates' build volumes are made again; init sets them first.
    void set_plates(const Slic3r::DynamicPrintConfig& config, const std::vector<Slic3r::Vec2d>& plate_origins);

    /// Draws the requested pictures of one plate as the engine's CLI draws
    /// them for an exported project: 512 x 512, the engine's views.
    void draw_plate(const PlateRequest& request, PlatePictures& out);

    /// The engine's G-code thumbnails for export_gcode, or nullptr when the
    /// engine's CLI writes none (only Bambu Studio's does, for a printer that
    /// is not a Bambu Lab one: BambuStudio.cpp 7709-7745).
    Slic3r::ThumbnailsGeneratorCallback gcode_thumbnails();

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

/// Whether this build's engine draws G-code thumbnails for printers other
/// than its maker's (Bambu Studio's does; OrcaSlicer's and Snapmaker Orca's
/// CLIs pass none, OrcaSlicer.cpp 7214, Snapmaker_Orca.cpp 5189).
bool engine_draws_gcode_thumbnails();

} // namespace pictures
} // namespace slicer_cli
