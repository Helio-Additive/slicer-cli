// The declarations of GLCanvas3D::render_thumbnail_framebuffer and
// render_thumbnail_framebuffer_ext (references/OrcaSlicer/src/slic3r/GUI/
// GLCanvas3D.hpp 1216-1230 at 74449c7) as free functions, with the plates'
// build volumes in place of the PartPlateList (thumbnail_render.cpp).
#pragma once

#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Color.hpp"
#include "libslic3r/GCode/ThumbnailData.hpp"
#include "libslic3r/Model.hpp"
#include "slic3r/GUI/Camera.hpp"

#include <vector>

namespace Slic3r {
class GLVolumeCollection;
class GLShaderProgram;
namespace GUI {

void render_thumbnail_framebuffer(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,
                                  const std::vector<BoundingBoxf3>& plate_build_volumes, ModelObjectPtrs& model_objects,
                                  const GLVolumeCollection& volumes, std::vector<ColorRGBA>& extruder_colors,
                                  GLShaderProgram*      shader,
                                  Camera::EType         camera_type,
                                  Camera::ViewAngleType camera_view_angle_type = Camera::ViewAngleType::Iso,
                                  bool                  for_picking            = false,
                                  bool                  ban_light              = false);

void render_thumbnail_framebuffer_ext(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,
                                      const std::vector<BoundingBoxf3>& plate_build_volumes, ModelObjectPtrs& model_objects,
                                      const GLVolumeCollection& volumes, std::vector<ColorRGBA>& extruder_colors,
                                      GLShaderProgram*      shader,
                                      Camera::EType         camera_type,
                                      Camera::ViewAngleType camera_view_angle_type = Camera::ViewAngleType::Iso,
                                      bool                  for_picking            = false,
                                      bool                  ban_light              = false);

} // namespace GUI
} // namespace Slic3r
