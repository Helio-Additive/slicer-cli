// cli_plate_pictures.cpp — see cli_plate_pictures.hpp.
#include "cli_plate_pictures.hpp"

#include "cli_gl_context.hpp"
#include "cli_options.hpp"

#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"

#include <boost/filesystem/operations.hpp>
#include <boost/log/trivial.hpp>

#include <chrono>

namespace slicer_cli {

namespace {

bool file_there(const std::string& path) {
    boost::system::error_code ec;
    return !path.empty() && boost::filesystem::exists(path, ec);
}

/// A drawer whose GL setup ran for `model`, or nullptr with `why`. The drawers
/// live until the program ends: their GL objects belong to the context, which
/// the process holds to its end (the official command lines never release
/// theirs either; BambuStudio.cpp keeps p_opengl_mgr to main's end).
pictures::Drawer* make_drawer(Slic3r::Model& model, const Slic3r::DynamicPrintConfig& config,
                              const std::vector<Slic3r::Vec2d>& plate_origins, std::string& why) {
    if (!make_gl_context_current(why))
        return nullptr;
    auto* drawer = new pictures::Drawer();
    std::string engine_why;
    if (!drawer->init(model, config, plate_origins, engine_why)) {
        why = "OpenGL started (" + gl_context_description() + ") but " + engine_why +
              ". Pass --no-plate-pictures to skip the pictures without this note.";
        return nullptr;   // ponytail: the half-made drawer is left, as its GL state is
    }
    return drawer;
}

} // namespace

ExportPictures draw_export_pictures(const CliOptions& o, Slic3r::Model& model, const Slic3r::DynamicPrintConfig& config,
                                    Slic3r::PlateDataPtrs& plates, const std::vector<Slic3r::Vec2d>& plate_origins,
                                    const std::vector<bool>& sliced, const std::vector<int>& plate_object_counts,
                                    bool skip_useless_pick, Slic3r::StoreParams& store) {
    ExportPictures out;
    out.plates.resize(plates.size());
    if (o.no_plate_pictures)
        return out;

    // What each plate lacks (the official's thumbnails stage,
    // BambuStudio.cpp 8099-8189; OrcaSlicer.cpp 7433-7523; Snapmaker_Orca.cpp
    // 5370-5452): the slicer-cli export has already cleared every picture that
    // no longer shows its plate (export_sliced_3mf), so what is left is kept.
    std::vector<pictures::PlateRequest> requests;
    for (size_t i = 0; i < plates.size(); ++i) {
        if (i >= sliced.size() || !sliced[i])
            continue;
        const Slic3r::PlateData& p = *plates[i];
        pictures::PlateRequest r;
        r.plate_index = int(i);
        r.main        = !p.plate_thumbnail.is_valid() && !file_there(p.thumbnail_file);
        r.no_light    = !file_there(p.no_light_thumbnail_file);
        r.top_pick    = !file_there(p.top_file) || !file_there(p.pick_file);
        // BambuStudio.cpp 8446, OrcaSlicer.cpp 7831, Snapmaker_Orca.cpp 5738.
        const int objects = i < plate_object_counts.size() ? plate_object_counts[i] : 0;
        if (r.top_pick && skip_useless_pick && (objects <= 1 || objects > 64))
            r.top_pick = false;
        if (r.main || r.no_light || r.top_pick)
            requests.push_back(r);
    }
    if (requests.empty())
        return out;

    const auto started = std::chrono::steady_clock::now();
    pictures::Drawer* drawer = make_drawer(model, config, plate_origins, out.not_drawn);
    if (drawer == nullptr)
        return out;
    out.renderer = gl_context_description();

    for (const pictures::PlateRequest& r : requests) {
        pictures::PlatePictures& pics = out.plates[r.plate_index];
        drawer->draw_plate(r, pics);
        Slic3r::PlateData& p = *plates[r.plate_index];
        // As the official records a drawn picture for the writer
        // (BambuStudio.cpp 8345 draws into plate_thumbnail, 8394, 8468-8469).
        if (pics.main.is_valid()) {
            p.plate_thumbnail = pics.main;
            p.thumbnail_file.clear();
            out.drawn.push_back(r.plate_index + 1);
        }
        if (pics.no_light.is_valid())
            p.no_light_thumbnail_file = "valid_no_light";
        if (pics.top.is_valid() && pics.pick.is_valid()) {
            p.top_file  = "valid_top";
            p.pick_file = "valid_pick";
        }
    }
    out.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();

    // The writer's lists, one entry per plate (StoreParams, bbs_3mf.hpp
    // 275-278; filled as BambuStudio.cpp 8362-8364, 8399-8401, 8475-8478 fill
    // them): an empty picture is not written, and a plate's kept file is
    // written from its name.
    for (size_t i = 0; i < plates.size(); ++i) {
        store.thumbnail_data.push_back(&plates[i]->plate_thumbnail);
        store.no_light_thumbnail_data.push_back(&out.plates[i].no_light);
        store.top_thumbnail_data.push_back(&out.plates[i].top);
        store.pick_thumbnail_data.push_back(&out.plates[i].pick);
    }
    BOOST_LOG_TRIVIAL(info) << "plate pictures: drew " << out.drawn.size() << " plate(s) in " << out.seconds << " s on "
                            << out.renderer;
    return out;
}

Slic3r::ThumbnailsGeneratorCallback gcode_thumbnail_callback(const CliOptions& o, Slic3r::Model& model,
                                                             const Slic3r::DynamicPrintConfig& config,
                                                             const std::vector<Slic3r::Vec2d>& plate_origins,
                                                             bool is_bbl_printer, std::string& why) {
    if (o.no_plate_pictures || is_bbl_printer || !pictures::engine_draws_gcode_thumbnails())
        return nullptr;
    // One drawer per model for the whole run, as the official keeps one
    // (opengl_valid, BambuStudio.cpp 7743-7744).
    static Slic3r::Model* drawn_model = nullptr;
    static pictures::Drawer* drawer = nullptr;
    static std::string drawer_why;
    if (drawn_model != &model) {
        drawn_model = &model;
        drawer_why.clear();
        drawer = make_drawer(model, config, plate_origins, drawer_why);
    }
    why = drawer_why;
    if (drawer == nullptr)
        return nullptr;
    drawer->set_plates(config, plate_origins);
    return drawer->gcode_thumbnails();
}

} // namespace slicer_cli
