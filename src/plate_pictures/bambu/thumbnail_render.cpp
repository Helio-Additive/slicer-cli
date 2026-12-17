// Parts of references/BambuStudio/src/slic3r/GUI/GLCanvas3D.cpp at 7aff212,
// for the plate pictures: the static function the official command line calls
// (GLCanvas3D::render_thumbnail_framebuffer, BambuStudio.cpp 8870, 8905, 8975,
// 8980) and the ones it calls. They are free functions here, as GLCanvas3D.hpp
// needs the app. Edits, marked "slicer-cli:": the plate's build volume is
// passed in, where the upstream asks the PartPlateList (slicer-cli has no
// PartPlate); the ExtraThumbData argument and the branches and the pass the
// CLI never takes are left out. Everything else is the upstream text.
#include "thumbnail_render.hpp"

#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/Model.hpp"
#include "slic3r/GUI/3DScene.hpp"
#include "slic3r/GUI/GLShader.hpp"

#include <GL/glew.h>
#include <boost/log/trivial.hpp>
#include <boost/format.hpp>

std::array<float, 4> adjust_color_for_rendering(const std::array<float, 4> &colors); // 3DScene.cpp 77

namespace Slic3r {
namespace GUI {

// GLCanvas3D.cpp 12400-12415
static bool is_volume_in_plate_boundingbox(const GLVolume &v, int plate_idx, const BoundingBoxf3 &plate_build_volume)
{
    bool ret = v.printable;
    if (plate_idx >= 0) {
        bool          contained          = false;
        BoundingBoxf3 plate_bbox         = plate_build_volume;
        plate_bbox.min(2)                = -1e10;
        const BoundingBoxf3 &volume_bbox = v.transformed_convex_hull_bounding_box();
        if (plate_bbox.contains(volume_bbox) && (volume_bbox.max(2) > 0)) { contained = true; }
        ret &= contained;
    } else {
        ret &= (!v.shader_outside_printer_detection_enabled || !v.is_outside);
    }
    return ret;
}


static void _render_thumbnail_internal(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params,
    const std::vector<BoundingBoxf3>& plate_build_volumes, ModelObjectPtrs& model_objects, const GLVolumeCollection& volumes, std::vector<std::array<float, 4>>& extruder_colors,
    const std::shared_ptr<GLShaderProgram>& shader, Camera::EType camera_type, Camera::ViewAngleType camera_view_angle_type, bool for_picking, bool ban_light);

// GLCanvas3D.cpp 7971-8067
void render_thumbnail_framebuffer(const std::shared_ptr<OpenGLManager> &  p_ogl_manager,
                                              ThumbnailData &                         thumbnail_data,
                                              unsigned int                            w,
                                              unsigned int                            h,
                                              const ThumbnailsParams &                thumbnail_params,
                                              const std::vector<BoundingBoxf3> &      plate_build_volumes, // slicer-cli: was PartPlateList &partplate_list
                                              ModelObjectPtrs &                       model_objects,
                                              const GLVolumeCollection &              volumes,
                                              std::vector<std::array<float, 4>> &     extruder_colors,
                                              const std::shared_ptr<GLShaderProgram> &shader,
                                              Camera::EType                           camera_type,
                                              Camera::ViewAngleType                   camera_view_angle_type,
                                              bool                                    for_picking,
                                              bool                                    ban_light) // slicer-cli: no ExtraThumbData (the CLI passes the default)
{
    thumbnail_data.set(w, h);
    if (!thumbnail_data.is_valid())
        return;
    if (!p_ogl_manager) {
        return;
    }

    std::string thumbnail_fb_name{ "" };
    const auto fb_type = Slic3r::GUI::OpenGLManager::get_framebuffers_type();
    BOOST_LOG_TRIVIAL(info) << boost::format("framebuffer_type: %1%") % Slic3r::GUI::OpenGLManager::framebuffer_type_to_string(fb_type).c_str();
    EMSAAType msaa_type = EMSAAType::Disabled;
    const bool b_need_msaa = !for_picking && !thumbnail_params.disable_msaa;
    uint32_t samples = 0;
    if (fb_type != OpenGLManager::EFramebufferType::Unknown) {
        thumbnail_fb_name = "thumbnail_fb";
        if (b_need_msaa) {
            GLint max_samples;
            glsafe(::glGetIntegerv(GL_MAX_SAMPLES, &max_samples));
            if (max_samples >= 4) {
                msaa_type = EMSAAType::X4;
                samples = 4;
                BOOST_LOG_TRIVIAL(info) << boost::format("framebuffer msaa type: %1%") % "X4";
            }
            else if (max_samples == 2) {
                msaa_type = EMSAAType::X2;
                samples = 2;
                BOOST_LOG_TRIVIAL(info) << boost::format("framebuffer msaa type: %1%") % "X2";
            }
            else {
                BOOST_LOG_TRIVIAL(info) << boost::format("framebuffer msaa type: %1%") % "Disabled";
            }
        }
    }
    else if (p_ogl_manager->is_legacy_framebuffer_enabled()) {
        thumbnail_fb_name = OpenGLManager::s_back_frame;
    }

    if (thumbnail_fb_name.empty()) {
        return;
    }

    {
        OpenGLManager::FrameBufferModifier thumbnail_fb(*p_ogl_manager, thumbnail_fb_name, msaa_type);
        thumbnail_fb.set_width(w);
        thumbnail_fb.set_height(h);
    }
    // slicer-cli: the CLI's calls pass the default ExtraThumbData (GLVolumes,
    // CanvasView3D), which takes the last branch of 8033-8042; the custom and
    // assembly branches are left out.
    _render_thumbnail_internal(thumbnail_data, thumbnail_params, plate_build_volumes, model_objects, volumes, extruder_colors, shader, camera_type, camera_view_angle_type,
                               for_picking, ban_light);

    std::string write_to_framebuffer_name = thumbnail_fb_name;
    // slicer-cli: the FXAA pass for thumbnail_params.post_processing_enabled
    // (8045-8050) is left out: the CLI's ThumbnailsParams leave it false
    // (libslic3r/GCode/ThumbnailData.hpp 42).

    p_ogl_manager->read_pixel(write_to_framebuffer_name, 0, 0, w, h, EPixelFormat::RGBA, EPixelDataType::UByte, (void*)thumbnail_data.pixels.data());

    const auto& p_fb = p_ogl_manager->get_frame_buffer(thumbnail_fb_name);
    int fb_id = 0;
    if (p_fb) {
        fb_id = p_fb->get_gl_id();
    }

    BOOST_LOG_TRIVIAL(info) << boost::format("render_thumbnail prepare: w %1%, h %2%, samples  %3%, render_fbo %4%") % w % h % samples % fb_id;

#if ENABLE_THUMBNAIL_GENERATOR_DEBUG_OUTPUT
    debug_output_thumbnail(thumbnail_data);
#endif // ENABLE_THUMBNAIL_GENERATOR_DEBUG_OUTPUT

    BOOST_LOG_TRIVIAL(info) << boost::format("render_thumbnail prepare: finished");
}

// GLCanvas3D.cpp 12706-12929
static void _render_thumbnail_internal(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params,
    const std::vector<BoundingBoxf3>& plate_build_volumes, // slicer-cli: was PartPlateList& partplate_list
    ModelObjectPtrs& model_objects, const GLVolumeCollection& volumes, std::vector<std::array<float, 4>>& extruder_colors,
    const std::shared_ptr<GLShaderProgram>& shader,
    Camera::EType                      camera_type,
    Camera::ViewAngleType              camera_view_angle_type,
    bool                               for_picking,
    bool                               ban_light) // slicer-cli: no ExtraThumbData (unused here)
{
    //BBS modify visible calc function
    static std::array<float, 4>       curr_color;
    static const std::array<float, 4> orange = { 0.923f, 0.504f, 0.264f, 1.0f };
    static const std::array<float, 4> gray = { 0.64f, 0.64f, 0.64f, 1.0f };
    GLVolumePtrs                      visible_volumes;
    BoundingBoxf3                     plate_build_volume;
    if (thumbnail_params.use_plate_box) {
        int           plate_idx = thumbnail_params.plate_id;
        // slicer-cli: PartPlate::get_build_volume() of the plate, which the caller makes (plate_pictures.cpp).
        plate_build_volume      = plate_build_volumes[plate_idx];

        for (GLVolume* vol : volumes.volumes) {
            if (!vol->is_modifier
                && !vol->is_wipe_tower
                && (!thumbnail_params.parts_only || vol->composite_id.volume_id >= 0)
                && (vol->partly_inside || is_volume_in_plate_boundingbox(*vol, plate_idx, plate_build_volume))) {
                    visible_volumes.emplace_back(vol);
            }
        }

        BOOST_LOG_TRIVIAL(info) << boost::format("render_thumbnail: plate_idx %1% volumes size %2%, shader %3%, use_top_view=%4%, for_picking=%5%") % plate_idx %
            visible_volumes.size() % shader.get() % (int)camera_view_angle_type % for_picking;
    }
    else {
        visible_volumes = volumes.volumes;
    }
    //BoundingBoxf3 volumes_box = plate_build_volume;
    BoundingBoxf3 volumes_box;
    volumes_box.min.z() = 0;
    volumes_box.max.z() = 0;
    if (!visible_volumes.empty()) {
        for (const GLVolume* vol : visible_volumes) {
            volumes_box.merge(vol->transformed_bounding_box());
        }
    }
    volumes_box.min.z() = -Slic3r::BuildVolume::SceneEpsilon;
    double width = volumes_box.max.x() - volumes_box.min.x();
    double depth = volumes_box.max.y() - volumes_box.min.y();
    double height = volumes_box.max.z() - volumes_box.min.z();
    volumes_box.max.x() = volumes_box.max.x() + width * 0.1f;
    volumes_box.min.x() = volumes_box.min.x() - width * 0.1f;
    volumes_box.max.y() = volumes_box.max.y() + depth * 0.1f;
    volumes_box.min.y() = volumes_box.min.y() - depth * 0.1f;
    volumes_box.max.z() = volumes_box.max.z() + height * 0.2f;
    volumes_box.min.z() = volumes_box.min.z() - height * 0.2f;

    Camera camera;
    camera.set_type(camera_type);
    //BBS modify scene box to plate scene bounding box
    //plate_build_volume.min(2) = - plate_build_volume.max(2);
    if (thumbnail_params.use_plate_box) {
        camera.set_scene_box(plate_build_volume);
    }

    camera.apply_viewport(0, 0, thumbnail_data.width, thumbnail_data.height);

    //BoundingBoxf3 plate_box = plate->get_bounding_box(false);
    //plate_box.min.z() = 0.0;
    //plate_box.max.z() = 0.0;

    if (camera_view_angle_type == Camera::ViewAngleType::Top_Plate) {
        float center_x = (plate_build_volume.max(0) + plate_build_volume.min(0)) / 2;
        float center_y = (plate_build_volume.max(1) + plate_build_volume.min(1)) / 2;
        float distance_z = plate_build_volume.max(2) - plate_build_volume.min(2);
        Vec3d center(center_x, center_y, 0.f);
        double zoom_ratio, scale_x, scale_y;

        scale_x = ((double)thumbnail_data.width) / (plate_build_volume.max(0) - plate_build_volume.min(0));
        scale_y = ((double)thumbnail_data.height) / (plate_build_volume.max(1) - plate_build_volume.min(1));
        zoom_ratio = (scale_x <= scale_y) ? scale_x : scale_y;
        camera.look_at(center + distance_z * Vec3d::UnitZ(), center, Vec3d::UnitY());
        camera.set_zoom(zoom_ratio);
        //camera.select_view("top");
    }
    else {
        //camera.zoom_to_box(volumes_box);

        //const Vec3d& target = camera.get_target();
        //double distance = camera.get_distance();
        //camera.look_at(target - 0.707 * distance * Vec3d::UnitY() + 0.3 * distance * Vec3d::UnitZ(), target, Vec3d::UnitY() + Vec3d::UnitZ());

        //BBS: use original iso view for thumbnail
        camera.select_view(camera_view_angle_type);
        camera.zoom_to_box(volumes_box);
    }

    if (thumbnail_params.use_plate_box) {
        camera.apply_projection(plate_build_volume);
    }
    else {
        camera.apply_projection(volumes_box);
    }
    //double near_z = -1.0;
    //double far_z = -1.0;
    //camera.apply_projection(volumes_box, near_z, far_z);

    //GLShaderProgram* shader = wxGetApp().get_shader("gouraud_light");
    if (!shader) {
        BOOST_LOG_TRIVIAL(info) << boost::format("render_thumbnail with invalid shader");
        return;
    }

    //if (thumbnail_params.transparent_background)
    if (for_picking)
        glsafe(::glClearColor(0.f, 0.f, 0.f, 0.f));
    else {
        const auto& bg_color = thumbnail_params.background_color;
        glsafe(::glClearColor(bg_color.x(), bg_color.y(), bg_color.z(), bg_color.w()));
        //glsafe(::glClearColor(0.50f, 0.5f, 0.5f, 1.0f));
        //glsafe(::glClearColor(0.121568f, 0.121568f, 0.121568f, 1.0f));
        //glsafe(::glClearColor(0.17647f, 0.17647f, 0.17647f, 1.0f));
        //glsafe(::glClearColor(0.906f, 0.906f, 0.906f, 1.0f));
        //glsafe(::glClearColor(0.37647f, 0.37647f, 0.37647f, 0.5f)); too lite
        //glsafe(::glClearColor(0.0f, 0.0f, 0.0f, 0.0f));
    }

    glsafe(::glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT));
    glsafe(::glEnable(GL_DEPTH_TEST));
    if (ban_light) {
        glsafe(::glDisable(GL_BLEND));
    }

    const auto& view_matrix = camera.get_view_matrix();
    const auto& projection_matrix = camera.get_projection_matrix();
    shader->set_uniform("ban_light", ban_light);
    if (for_picking) {
        //if (OpenGLManager::can_multisample())
              // This flag is often ignored by NVIDIA drivers if rendering into a screen buffer.
        //    glsafe(::glDisable(GL_MULTISAMPLE));

        glsafe(::glDisable(GL_BLEND));

        static const GLfloat INV_255 = 1.0f / 255.0f;

        // do not cull backfaces to show broken geometry, if any
        glsafe(::glDisable(GL_CULL_FACE));

        for (GLVolume* vol : visible_volumes) {
            // Object picking mode. Render the object with a color encoding the object index.
            // we reserve color = (0,0,0) for occluders (as the printbed)
            // so we shift volumes' id by 1 to get the proper color
            //BBS: remove the bed picking logic
            unsigned int id = vol->model_object_ID;
            //unsigned int id = 1 + volume.second.first;
            unsigned int r = (id & (0x000000FF << 0)) >> 0;
            unsigned int g = (id & (0x000000FF << 8)) >> 8;
            unsigned int b = (id & (0x000000FF << 16)) >> 16;
            unsigned int a = 0xFF;

            const std::array<float, 4> color{ (GLfloat)r * INV_255, (GLfloat)g * INV_255, (GLfloat)b * INV_255, (GLfloat)a * INV_255 };
            shader->set_uniform("uniform_color", color);

            bool is_active = vol->is_active;
            vol->is_active = true;
            vol->picking = true;

            const Transform3d matrix = view_matrix * vol->world_matrix();
            shader->set_uniform("view_model_matrix", matrix);
            shader->set_uniform("projection_matrix", projection_matrix);
            shader->set_uniform("normal_matrix", (Matrix3d)matrix.matrix().block(0, 0, 3, 3).inverse().transpose());
            shader->set_uniform("volume_world_matrix", vol->world_matrix());
            vol->simple_render(shader, model_objects, extruder_colors);
            vol->is_active = is_active;
            vol->picking = false;
        }
        glsafe(::glEnable(GL_CULL_FACE));

        //if (OpenGLManager::can_multisample())
        //    glsafe(::glEnable(GL_MULTISAMPLE));
    }
    else {
        shader->set_uniform("emission_factor", 0.1f);
        for (GLVolume* vol : visible_volumes) {
            //BBS set render color for thumbnails
            curr_color[0] = vol->color[0];
            curr_color[1] = vol->color[1];
            curr_color[2] = vol->color[2];
            curr_color[3] = vol->color[3];

            std::array<float, 4> new_color = adjust_color_for_rendering(curr_color);
            if (ban_light) {
                new_color[3] = (255 - (vol->extruder_id - 1)) / 255.0f;
            }
            shader->set_uniform("uniform_color", new_color);
            shader->set_uniform("volume_world_matrix", vol->world_matrix());
            //BBS set all volume to orange
            //shader->set_uniform("uniform_color", orange);
            /*if (plate_idx > 0) {
                shader->set_uniform("uniform_color", orange);
            }
            else {
                shader->set_uniform("uniform_color", (vol->printable && !vol->is_outside) ? orange : gray);
            }*/
            // the volume may have been deactivated by an active gizmo
            bool is_active = vol->is_active;
            vol->is_active = true;
            const Transform3d matrix = view_matrix * vol->world_matrix();
            shader->set_uniform("view_model_matrix", matrix);
            shader->set_uniform("projection_matrix", projection_matrix);
            shader->set_uniform("normal_matrix", (Matrix3d)matrix.matrix().block(0, 0, 3, 3).inverse().transpose());
            vol->simple_render(shader, model_objects, extruder_colors, ban_light);
            vol->is_active = is_active;
        }
    }

    glsafe(::glDisable(GL_DEPTH_TEST));

    //don't render plate in thumbnail
    //plate->render( false, true, true);

    // restore background color
    //if (thumbnail_params.transparent_background)
    //    glsafe(::glClearColor(1.0f, 1.0f, 1.0f, 1.0f));
    BOOST_LOG_TRIVIAL(info) << boost::format("render_thumbnail: finished");
}

} // namespace GUI
} // namespace Slic3r
