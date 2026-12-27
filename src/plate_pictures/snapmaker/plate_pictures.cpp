// The Snapmaker Orca command line's plate pictures (plate_pictures_port.hpp),
// from references/SnapmakerOrca/src/Snapmaker_Orca.cpp at 4e2cec3. Each block names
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

// slic3r/GUI/GUI_Utils.hpp 456-462.
inline int hex_digit_to_int(const char c)
{
    return
        (c >= '0' && c <= '9') ? int(c - '0') :
        (c >= 'A' && c <= 'F') ? int(c - 'A') + 10 :
        (c >= 'a' && c <= 'f') ? int(c - 'a') + 10 : -1;
}

// BitmapCache::parse_color4, slic3r/GUI/BitmapCache.cpp 540-554.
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

// PartPlate::get_build_volume(), slic3r/GUI/PartPlate.hpp 458-464: the
// bounding box of the plate's shape (the printable area moved to the plate's
// origin, PartPlate::calc_bounding_boxes, PartPlate.cpp 701-706) and
// printable_height (m_height).
BoundingBoxf3 plate_build_volume(const Vec2d& origin, const DynamicPrintConfig& config)
{
    auto  eps=Slic3r::BuildVolume::SceneEpsilon;
    const ConfigOptionPoints* area = config.option<ConfigOptionPoints>("printable_area");
    const ConfigOptionFloat*  height_opt = config.option<ConfigOptionFloat>("printable_height");
    BoundingBoxf3 m_bounding_box;
    if (area != nullptr)
        for (const Vec2d& p : area->values)
            m_bounding_box.merge(Vec3d(p.x() + origin.x(), p.y() + origin.y(), 0.0));
    const double m_height = height_opt != nullptr ? height_opt->value : 0.;
    const Vec3d m_origin(origin.x(), origin.y(), 0.);
    Vec3d up_point  = m_bounding_box.max + Vec3d(eps, eps, m_origin.z() + m_height + eps);
    Vec3d low_point = m_bounding_box.min + Vec3d(-eps, -eps, m_origin.z() - eps);
    BoundingBoxf3 plate_box(low_point, up_point);
    return plate_box;
}

} // namespace

struct Drawer::Impl {
    GUI::OpenGLManager opengl_mgr;          // Snapmaker_Orca.cpp 5517
    GLShaderProgram* shader = nullptr;      // 5566
    GLVolumeCollection glvolume_collection; // 5520
    std::vector<ColorRGBA> colors_out;      // 5462
    Model* model = nullptr;
    std::vector<BoundingBoxf3> plate_build_volumes;   // slicer-cli: the PartPlateList's plates
};

// The OpenGLManager whose shader GLModel::render draws with (GLModel.cpp in
// this folder; the upstream asks the app's, GUI_App.hpp 811).
static GUI::OpenGLManager* s_current_opengl_manager = nullptr;
GUI::OpenGLManager* current_opengl_manager() { return s_current_opengl_manager; }

Drawer::Drawer() : m_impl(new Impl) { s_current_opengl_manager = &m_impl->opengl_mgr; }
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

    // Snapmaker_Orca.cpp 5359 and 5459-5471.
    const ConfigOptionStrings* filament_color = dynamic_cast<const ConfigOptionStrings *>(config.option("filament_colour"));
    std::vector<std::string> colors;
    if (filament_color) {
        colors= filament_color->vserialize();
    }
    else
        colors.push_back("#FFFFFFFF");

    d.colors_out.assign(colors.size(), ColorRGBA());
    unsigned char rgb_color[4] = {};
    for (const std::string& color : colors) {
        parse_color4(color, rgb_color);
        size_t color_idx = &color - &colors.front();
        d.colors_out[color_idx] = ColorRGBA(float(rgb_color[0]) / 255.f, float(rgb_color[1]) / 255.f, float(rgb_color[2]) / 255.f, float(rgb_color[3]) / 255.f);
    }

    // Snapmaker_Orca.cpp 5517-5574. slicer-cli: the GLFW window (5473-5514)
    // is make_gl_context_current's (cli_gl_context.cpp).
    bool opengl_valid = d.opengl_mgr.init_gl(false);
    if (!opengl_valid) {
        BOOST_LOG_TRIVIAL(error) << "init opengl failed! skip thumbnail generating" << std::endl;
        why = "the OpenGL manager could not start (OpenGLManager::init_gl)";
        return false;
    }
    BOOST_LOG_TRIVIAL(info) << "glewInit Sucess." << std::endl;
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
                // slicer-cli: lodEnabled false. The upstream call (5543) leaves it
                // at its default, true, which starts a background simplification
                // of each mesh (GLVolume::SimplifyMesh) for the desktop's
                // zoomed-out views; a picture always draws the full mesh
                // (simple_render's level is set only by GLVolumeCollection::render),
                // so those copies are never drawn.
                d.glvolume_collection.load_object_volume(&model_object, obj_idx, volume_idx, instance_idx, "volume", true, false, true, true, false);
                std::string color = filament_color?filament_color->get_at(volume_extruder_id - 1):"#00FF00FF";

                BOOST_LOG_TRIVIAL(debug) << boost::format("volume %1%'s color %2%")%volume_idx %color;

                unsigned char  rgb_color[4] = {};
                parse_color4(color, rgb_color);

                ColorRGBA new_color;
                new_color.r(float(rgb_color[0]) / 255.f);
                new_color.g(float(rgb_color[1]) / 255.f);
                new_color.b(float(rgb_color[2]) / 255.f);
                new_color.a(float(rgb_color[3]) / 255.f);

                d.glvolume_collection.volumes.back()->set_render_color(new_color);
                d.glvolume_collection.volumes.back()->set_color(new_color);
                d.glvolume_collection.volumes.back()->printable = model_instance.printable;
            }
        }
    }

    d.shader = d.opengl_mgr.get_shader("thumbnail");
    if (!d.shader) {
        BOOST_LOG_TRIVIAL(error) << boost::format("can not get shader for rendering thumbnail");
        why = "the \"thumbnail\" shader could not be loaded from " + Slic3r::resources_dir() + "/shaders";
        return false;
    }
    return true;
}

namespace {

// The framebuffer switch around each call, Snapmaker_Orca.cpp 5616-5638.
void render_framebuffer(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params,
                        const std::vector<BoundingBoxf3>& plate_build_volumes, ModelObjectPtrs& model_objects,
                        const GLVolumeCollection& glvolume_collection, std::vector<ColorRGBA>& colors_out, GLShaderProgram* shader,
                        bool use_top_view, bool for_picking, bool ban_light)
{
    unsigned int thumbnail_width = 512, thumbnail_height = 512;
    switch (Slic3r::GUI::OpenGLManager::get_framebuffers_type())
    {
    case Slic3r::GUI::OpenGLManager::EFramebufferType::Arb:
            {
                BOOST_LOG_TRIVIAL(info) << boost::format("framebuffer_type: ARB");
                Slic3r::GUI::render_thumbnail_framebuffer(thumbnail_data,
                   thumbnail_width, thumbnail_height, thumbnail_params,
                   plate_build_volumes, model_objects, glvolume_collection, colors_out, shader, Slic3r::GUI::Camera::EType::Ortho,
                   use_top_view, for_picking, ban_light);
                break;
            }
    case Slic3r::GUI::OpenGLManager::EFramebufferType::Ext:
            {
                BOOST_LOG_TRIVIAL(info) << boost::format("framebuffer_type: EXT");
                Slic3r::GUI::render_thumbnail_framebuffer_ext(thumbnail_data,
                   thumbnail_width, thumbnail_height, thumbnail_params,
                   plate_build_volumes, model_objects, glvolume_collection, colors_out, shader, Slic3r::GUI::Camera::EType::Ortho,
                   use_top_view, for_picking, ban_light);
                break;
            }
    default:
            BOOST_LOG_TRIVIAL(info) << boost::format("framebuffer_type: unknown");
            break;
    }
}

} // namespace

void Drawer::draw_plate(const PlateRequest& request, PlatePictures& out)
{
    Impl& d = *m_impl;
    const int i = request.plate_index;
    const auto render = [&d](ThumbnailData& data, const ThumbnailsParams& params, bool use_top_view, bool for_picking, bool ban_light) {
        render_framebuffer(data, params, d.plate_build_volumes, d.model->objects, d.glvolume_collection, d.colors_out, d.shader, use_top_view,
                           for_picking, ban_light);
    };
    if (request.main) {
        // Snapmaker_Orca.cpp 5612-5638: the default view (GLCanvas3D.hpp 1080).
        const ThumbnailsParams thumbnail_params = {{}, false, true, true, true, i};
        BOOST_LOG_TRIVIAL(info) << boost::format("plate %1%'s thumbnail, need to regenerate")%(i+1);
        render(out.main, thumbnail_params, false, false, false);
    }
    if (request.no_light) {
        // Snapmaker_Orca.cpp 5664-5692.
        const ThumbnailsParams thumbnail_params = { {}, false, true, false, true, i };
        BOOST_LOG_TRIVIAL(info) << boost::format("plate %1%'s no_light_thumbnail_file missed, need to regenerate")%(i+1);
        render(out.no_light, thumbnail_params, false, false, true);
    }
    if (request.top_pick) {
        // Snapmaker_Orca.cpp 5738-5778 (the skip_useless_pick test at 5742 is the caller's).
        const ThumbnailsParams thumbnail_params = { {}, false, true, false, true, i };
        render(out.top, thumbnail_params, true, false, false);
        render(out.pick, thumbnail_params, true, true, false);
    }
}

ThumbnailsGeneratorCallback Drawer::gcode_thumbnails()
{
    // Snapmaker_Orca.cpp 5193: the command line passes no thumbnail callback.
    return nullptr;
}

bool engine_draws_gcode_thumbnails() { return false; }

} // namespace pictures
} // namespace slicer_cli
