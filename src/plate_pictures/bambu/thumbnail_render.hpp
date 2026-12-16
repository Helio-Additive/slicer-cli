// The declaration of GLCanvas3D::render_thumbnail_framebuffer
// (references/BambuStudio/src/slic3r/GUI/GLCanvas3D.hpp 1119-1128 at 56a57d0)
// as a free function, with the plate's build volumes in place of the
// PartPlateList (thumbnail_render.cpp).
#pragma once

#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/GCode/ThumbnailData.hpp"
#include "libslic3r/Model.hpp"
#include "slic3r/GUI/Camera.hpp"
#include "slic3r/GUI/OpenGLManager.hpp"

#include <array>
#include <memory>
#include <vector>

namespace Slic3r {
class GLVolumeCollection;
class GLShaderProgram;
namespace GUI {

void render_thumbnail_framebuffer(const std::shared_ptr<OpenGLManager>&   p_ogl_manager,
                                  ThumbnailData&                          thumbnail_data,
                                  unsigned int                            w,
                                  unsigned int                            h,
                                  const ThumbnailsParams&                 thumbnail_params,
                                  const std::vector<BoundingBoxf3>&       plate_build_volumes,
                                  ModelObjectPtrs&                        model_objects,
                                  const GLVolumeCollection&               volumes,
                                  std::vector<std::array<float, 4>>&      extruder_colors,
                                  const std::shared_ptr<GLShaderProgram>& shader,
                                  Camera::EType                           camera_type,
                                  Camera::ViewAngleType                   camera_view_angle_type = Camera::ViewAngleType::Iso,
                                  bool                                    for_picking            = false,
                                  bool                                    ban_light              = false);

} // namespace GUI
} // namespace Slic3r
