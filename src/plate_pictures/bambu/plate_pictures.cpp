// The Bambu Studio command line's plate pictures (plate_pictures_port.hpp),
// from references/BambuStudio/src/BambuStudio.cpp at 56a57d0. Each block names
// the lines it is taken from; "slicer-cli:" marks an edit.
#include "../plate_pictures_port.hpp"

#include "thumbnail_render.hpp"

#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/BuildVolume.hpp"
#include "slic3r/GUI/3DScene.hpp"
#include "slic3r/GUI/GLShader.hpp"
#include "slic3r/GUI/OpenGLManager.hpp"

#include <GL/glew.h>
#include <boost/log/trivial.hpp>
#include <boost/format.hpp>

namespace slicer_cli {
namespace pictures {

using namespace Slic3r;

namespace {

// slic3r/GUI/GUI_Utils.hpp 511-517.
inline int hex_digit_to_int(const char c)
{
    return
        (c >= '0' && c <= '9') ? int(c - '0') :
        (c >= 'A' && c <= 'F') ? int(c - 'A') + 10 :
        (c >= 'a' && c <= 'f') ? int(c - 'a') + 10 : -1;
}

// BitmapCache::parse_color4, slic3r/GUI/BitmapCache.cpp 569-583.
bool parse_color4(const std::string& scolor, unsigned char* rgba_out)
{
    rgba_out[0] = rgba_out[1] = rgba_out[2] = 0; rgba_out[3] = 255;
    if ((scolor.size() != 7 && scolor.size() != 9) || scolor.front() != '#')
        return false;
    const char* c = scolor.data() + 1;
    for (size_t i = 0; i < scolor.size() / 2; ++i) {
        int digit1 = hex_digit_to_int(*c++);
        int digit2 = hex_digit_to_int(*c++);
        if (digit1 == -1 || digit2 == -1)
            return false;
        rgba_out[i] = (unsigned char)(digit1 * 16 + digit2);
    }
    return true;
}

// PartPlate::get_build_volume(false), slic3r/GUI/PartPlate.cpp 3711-3733:
// the plate's origin, its size (PartPlateList::reset_size with the printable
// area's width and depth and printable_height, BambuStudio.cpp 4642-4644 and
// 6494) and the shape's first point (m_raw_shape, PartPlate::set_shape 3548).
BoundingBoxf3 plate_build_volume(const Vec2d& origin, const DynamicPrintConfig& config)
{
    const auto eps = Slic3r::BuildVolume::SceneEpsilon;
    const ConfigOptionPoints* area = config.option<ConfigOptionPoints>("printable_area");
    const ConfigOptionFloat*  height_opt = config.option<ConfigOptionFloat>("printable_height");
    Vec2d raw0 = Vec2d::Zero();
    double width = 0., depth = 0.;
    // slicer-cli: the box of every point. For the 4-point rectangles the
    // shipped profiles hold, starting at their low corner, this is the same as
    // upstream's points 0 and 2; a user printer preset (--user-presets) can
    // have a round or other shaped bed, which points 0 and 2 would cut short.
    if (area != nullptr && area->values.size() >= 3) {
        Vec2d lo = area->values[0], hi = area->values[0];
        for (const Vec2d& p : area->values) {
            lo = lo.cwiseMin(p);
            hi = hi.cwiseMax(p);
        }
        raw0  = lo;
        width = hi.x() - lo.x();
        depth = hi.y() - lo.y();
    }
    const double height = height_opt != nullptr ? height_opt->value : 0.;
    const Vec3d m_origin(origin.x(), origin.y(), 0.);
    Vec3d up_point(m_origin.x() + width + eps, m_origin.y() + depth + eps, m_origin.z() + height + eps);
    Vec3d low_point(m_origin.x() - eps, m_origin.y() - eps, m_origin.z() - eps);
    up_point.x() += raw0.x();
    up_point.y() += raw0.y();
    low_point.x() += raw0.x();
    low_point.y() += raw0.y();
    return BoundingBoxf3(low_point, up_point);
}

} // namespace

struct Drawer::Impl {
    // BambuStudio.cpp 6638-6650.
    std::shared_ptr<Slic3r::GUI::OpenGLManager> p_opengl_mgr = std::make_shared<Slic3r::GUI::OpenGLManager>();
    std::shared_ptr<GLShaderProgram> shader = nullptr;
    GLVolumeCollection glvolume_collection;
    std::vector<std::array<float, 4>> colors_out;
    Model* model = nullptr;
    std::vector<BoundingBoxf3> plate_build_volumes;   // slicer-cli: the PartPlateList's plates
};

Drawer::Drawer() : m_impl(new Impl) { m_impl->p_opengl_mgr->set_legacy_framebuffer_enabled(false); }
Drawer::~Drawer() = default;

void Drawer::set_plates(const DynamicPrintConfig& config, const std::vector<Vec2d>& plate_origins)
{
    Impl& d = *m_impl;
    d.plate_build_volumes.clear();
    for (const Vec2d& origin : plate_origins)
        d.plate_build_volumes.push_back(plate_build_volume(origin, config));
    if (d.plate_build_volumes.empty())
        d.plate_build_volumes.push_back(plate_build_volume(Vec2d::Zero(), config));
}

bool Drawer::init(Model& model, const DynamicPrintConfig& config, const std::vector<Vec2d>& plate_origins, std::string& why)
{
    Impl& d = *m_impl;
    d.model = &model;
    set_plates(config, plate_origins);

    // BambuStudio.cpp 6643-6650.
    const ConfigOptionStrings* filament_color = dynamic_cast<const ConfigOptionStrings *>(config.option("filament_colour"));
    std::vector<std::string> colors;
    if (filament_color) {
        colors= filament_color->vserialize();
    }
    else
        colors.push_back("#FFFFFFFF");
    d.colors_out.assign(colors.size(), std::array<float, 4>{});

    // init_opengl_and_colors, BambuStudio.cpp 6651-6761. slicer-cli: the GLFW
    // window (6659-6700) is make_gl_context_current's (cli_gl_context.cpp).
    unsigned char rgb_color[4] = {};
    for (const std::string& color : colors) {
        parse_color4(color, rgb_color);
        size_t color_idx = &color - &colors.front();
        d.colors_out[color_idx] = { float(rgb_color[0]) / 255.f, float(rgb_color[1]) / 255.f, float(rgb_color[2]) / 255.f, float(rgb_color[3]) / 255.f };
    }

    bool gl_valid = d.p_opengl_mgr->init_gl(false);
    if (!gl_valid) {
        BOOST_LOG_TRIVIAL(error) << "init opengl failed! skip thumbnail generating" << std::endl;
        why = "the OpenGL manager could not start (OpenGLManager::init_gl)";
    }
    else {
        BOOST_LOG_TRIVIAL(info) << "glewInit Sucess." << std::endl;

        d.shader = d.p_opengl_mgr->get_shader("thumbnail");
        if (!d.shader) {
            BOOST_LOG_TRIVIAL(error) << boost::format("can not get shader for rendering thumbnail");
            why = "the \"thumbnail\" shader could not be loaded from " + Slic3r::resources_dir() + "/shaders";
            gl_valid = false;
        }
        else {
            int obj_extruder_id = 1, volume_extruder_id = 1;
            for (unsigned int obj_idx = 0; obj_idx < (unsigned int)model.objects.size(); ++ obj_idx) {
                const ModelObject &model_object = *model.objects[obj_idx];
                const ConfigOption* option = model_object.config.option("extruder");
                if (option)
                    obj_extruder_id = (dynamic_cast<const ConfigOptionInt *>(option))->getInt();
                else
                    obj_extruder_id = 1;
                for (int volume_idx = 0; volume_idx < (int)model_object.volumes.size(); ++ volume_idx) {
                    const ModelVolume &model_volume = *model_object.volumes[volume_idx];
                    option = model_volume.config.option("extruder");
                    if (option)
                        volume_extruder_id = (dynamic_cast<const ConfigOptionInt *>(option))->getInt();
                    else
                        volume_extruder_id = obj_extruder_id;

                    BOOST_LOG_TRIVIAL(debug) << boost::format("volume %1%'s extruder_id %2%")%volume_idx %volume_extruder_id;
                    for (int instance_idx = 0; instance_idx < (int)model_object.instances.size(); ++ instance_idx) {
                        const ModelInstance &model_instance = *model_object.instances[instance_idx];
                        d.glvolume_collection.load_object_volume(&model_object, obj_idx, volume_idx, instance_idx, "volume", true, false, true, false);
                        std::string color = filament_color?filament_color->get_at(volume_extruder_id - 1):"#00FF00FF";

                        BOOST_LOG_TRIVIAL(debug) << boost::format("volume %1%'s color %2%")%volume_idx %color;

                        unsigned char  rgb_color[4] = {};
                        parse_color4(color, rgb_color);

                        std::array<float, 4> new_color;
                        new_color[0] = float(rgb_color[0]) / 255.f;
                        new_color[1] = float(rgb_color[1]) / 255.f;
                        new_color[2] = float(rgb_color[2]) / 255.f;
                        new_color[3] = float(rgb_color[3]) / 255.f;

                        d.glvolume_collection.volumes.back()->set_render_color( new_color[0], new_color[1], new_color[2], new_color[3]);
                        d.glvolume_collection.volumes.back()->set_color(new_color);
                        d.glvolume_collection.volumes.back()->printable = model_instance.printable;
                    }
                }
            }
        }
    }
    BOOST_LOG_TRIVIAL(info) << boost::format("init_opengl_and_colors finished, gl_valid=%1%")%gl_valid;
    return gl_valid;
}

void Drawer::draw_plate(const PlateRequest& request, PlatePictures& out)
{
    Impl& d = *m_impl;
    Model& model = *d.model;
    const int i = request.plate_index;
    // BambuStudio.cpp 8312-8313.
    d.p_opengl_mgr->bind_vao();
    d.p_opengl_mgr->bind_shader(d.shader);
    if (request.main) {
        // BambuStudio.cpp 8351-8358; MSAA off under the CLI (8866-8867 at 7aff212).
        unsigned int thumbnail_width = 512, thumbnail_height = 512;
        ThumbnailsParams thumbnail_params = {{}, false, true, true, true, i};
        thumbnail_params.disable_msaa = true;

        BOOST_LOG_TRIVIAL(info) << boost::format("plate %1%'s thumbnail, need to regenerate")%(i+1);
        Slic3r::GUI::render_thumbnail_framebuffer(d.p_opengl_mgr, out.main,
            thumbnail_width, thumbnail_height, thumbnail_params,
            d.plate_build_volumes, model.objects, d.glvolume_collection, d.colors_out, d.shader, Slic3r::GUI::Camera::EType::Ortho,
            Slic3r::GUI::Camera::ViewAngleType::Iso_3);
    }
    if (request.no_light) {
        // BambuStudio.cpp 8385-8394; MSAA off under the CLI (8901-8902 at 7aff212).
        unsigned int thumbnail_width = 512, thumbnail_height = 512;
        ThumbnailsParams thumbnail_params = { {}, false, true, false, true, i };
        thumbnail_params.disable_msaa = true;

        BOOST_LOG_TRIVIAL(info) << boost::format("plate %1%'s no_light_thumbnail_file missed, need to regenerate")%(i+1);
        Slic3r::GUI::render_thumbnail_framebuffer(d.p_opengl_mgr, out.no_light,
            thumbnail_width, thumbnail_height, thumbnail_params,
            d.plate_build_volumes, model.objects, d.glvolume_collection, d.colors_out, d.shader,
            Slic3r::GUI::Camera::EType::Ortho, Slic3r::GUI::Camera::ViewAngleType::Iso_3,
            false, true);
    }
    if (request.top_pick) {
        // BambuStudio.cpp 8442-8467 (the skip_useless_pick test at 8446 is the caller's);
        // MSAA off under the CLI (8959-8960 at 7aff212).
        unsigned int thumbnail_width = 512, thumbnail_height = 512;
        ThumbnailsParams thumbnail_params = { {}, false, true, false, true, i };
        thumbnail_params.disable_msaa = true;
        const auto fb_type = Slic3r::GUI::OpenGLManager::get_framebuffers_type();
        BOOST_LOG_TRIVIAL(info) << boost::format("framebuffer_type: %1%") % Slic3r::GUI::OpenGLManager::framebuffer_type_to_string(fb_type).c_str();
        Slic3r::GUI::render_thumbnail_framebuffer(d.p_opengl_mgr, out.top,
            thumbnail_width, thumbnail_height, thumbnail_params,
            d.plate_build_volumes, model.objects, d.glvolume_collection, d.colors_out, d.shader,
            Slic3r::GUI::Camera::EType::Ortho, Slic3r::GUI::Camera::ViewAngleType::Top_Plate,
            false);
        Slic3r::GUI::render_thumbnail_framebuffer(d.p_opengl_mgr, out.pick,
            thumbnail_width, thumbnail_height, thumbnail_params,
            d.plate_build_volumes, model.objects, d.glvolume_collection, d.colors_out, d.shader,
            Slic3r::GUI::Camera::EType::Ortho,
            Slic3r::GUI::Camera::ViewAngleType::Top_Plate, true, true);
    }
    // BambuStudio.cpp 8481-8482.
    d.p_opengl_mgr->unbind_shader();
    d.p_opengl_mgr->unbind_vao();
}

ThumbnailsGeneratorCallback Drawer::gcode_thumbnails()
{
    Impl* d = m_impl.get();
    // cli_generate_thumbnails, BambuStudio.cpp 7709-7726.
    return [d](const ThumbnailsParams& params) -> ThumbnailsList {
        ThumbnailsList thumbnails;
        d->p_opengl_mgr->bind_vao();
        d->p_opengl_mgr->bind_shader(d->shader);
        // MSAA off under the CLI (BambuStudio.cpp 8202-8203 at 7aff212).
        ThumbnailsParams cli_params = params;
        cli_params.disable_msaa = true;
        for (const Vec2d& size : params.sizes) {
            thumbnails.push_back(ThumbnailData());
            Point isize(size); // round to ints
            ThumbnailData& thumbnail_data = thumbnails.back();
            Slic3r::GUI::render_thumbnail_framebuffer(d->p_opengl_mgr, thumbnail_data,
                isize.x(), isize.y(), cli_params,
                d->plate_build_volumes, d->model->objects, d->glvolume_collection, d->colors_out, d->shader, Slic3r::GUI::Camera::EType::Ortho);
            if (!thumbnails.back().is_valid())
                thumbnails.pop_back();
        }
        d->p_opengl_mgr->unbind_shader();
        d->p_opengl_mgr->unbind_vao();
        return thumbnails;
    };
}

bool engine_draws_gcode_thumbnails() { return true; }

} // namespace pictures
} // namespace slicer_cli
