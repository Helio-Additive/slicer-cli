// The declarations of GLCanvas3D::render_thumbnail_framebuffer and
// render_thumbnail_framebuffer_ext (references/SnapmakerOrca/src/slic3r/GUI/
// GLCanvas3D.hpp 1078-1083 at 4e2cec3) as free functions, with the plates'
// build volumes in place of the PartPlateList (thumbnail_render.cpp).
#pragma once

#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Color.hpp"
#include "libslic3r/GCode/ThumbnailData.hpp"
#include "libslic3r/Model.hpp"
#include "slic3r/GUI/Camera.hpp"
#include "slic3r/GUI/ThumbnailView.hpp"

#include <vector>

namespace Slic3r {
class GLVolumeCollection;
class GLShaderProgram;
namespace GUI {

void render_thumbnail_framebuffer(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,
    const std::vector<BoundingBoxf3>& plate_build_volumes, ModelObjectPtrs& model_objects, const GLVolumeCollection& volumes, std::vector<ColorRGBA>& extruder_colors,
    GLShaderProgram* shader, Camera::EType camera_type, bool use_top_view = false, bool for_picking = false, bool ban_light = false, ThumbnailView view = ThumbnailView::Iso);

void render_thumbnail_framebuffer_ext(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,
    const std::vector<BoundingBoxf3>& plate_build_volumes, ModelObjectPtrs& model_objects, const GLVolumeCollection& volumes, std::vector<ColorRGBA>& extruder_colors,
    GLShaderProgram* shader, Camera::EType camera_type, bool use_top_view = false, bool for_picking = false, bool ban_light = false, ThumbnailView view = ThumbnailView::Iso);

} // namespace GUI
} // namespace Slic3r
