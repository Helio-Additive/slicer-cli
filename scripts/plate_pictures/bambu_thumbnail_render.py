# Rewrites src/plate_pictures/bambu/thumbnail_render.cpp from references/BambuStudio (run from the repository root).
src=open('references/BambuStudio/src/slic3r/GUI/GLCanvas3D.cpp').read().split('\n')
def rng(a,b): return '\n'.join(src[a-1:b])
fb=rng(7971,8067)
fb=fb.replace('void GLCanvas3D::render_thumbnail_framebuffer(','void render_thumbnail_framebuffer(')
o='                                              PartPlateList &                         partplate_list,\n'
assert o in fb
fb=fb.replace(o,'                                              const std::vector<BoundingBoxf3> &      plate_build_volumes, // slicer-cli: was PartPlateList &partplate_list\n')
o='''                                              bool                                    ban_light,
                                              const ExtraThumbData&                   extra_thumb_data)'''
assert o in fb
fb=fb.replace(o,'''                                              bool                                    ban_light) // slicer-cli: no ExtraThumbData (the CLI passes the default)''')
old=rng(8033,8042); assert old in fb and 'extra_thumb_data.render_type' in old
fb=fb.replace(old,'''    // slicer-cli: the CLI's calls pass the default ExtraThumbData (GLVolumes,
    // CanvasView3D), which takes the last branch of 8033-8042; the custom and
    // assembly branches are left out.
    _render_thumbnail_internal(thumbnail_data, thumbnail_params, plate_build_volumes, model_objects, volumes, extruder_colors, shader, camera_type, camera_view_angle_type,
                               for_picking, ban_light);''')
old=rng(8044,8050); assert old in fb and 'post_processing_enabled' in old
fb=fb.replace(old,'''    std::string write_to_framebuffer_name = thumbnail_fb_name;
    // slicer-cli: the FXAA pass for thumbnail_params.post_processing_enabled
    // (8045-8050) is left out: the CLI's ThumbnailsParams leave it false
    // (libslic3r/GCode/ThumbnailData.hpp 42).''')
it=rng(12706,12929)
o='void GLCanvas3D::_render_thumbnail_internal(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params,\n    PartPlateList& partplate_list,'
assert o in it
it=it.replace(o,'static void _render_thumbnail_internal(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params,\n    const std::vector<BoundingBoxf3>& plate_build_volumes, // slicer-cli: was PartPlateList& partplate_list\n   ')
o='''    bool                               ban_light,
    const ExtraThumbData&              extra_thumb_data)'''
assert o in it
it=it.replace(o,'''    bool                               ban_light) // slicer-cli: no ExtraThumbData (unused here)''')
old='''        PartPlate* plate = partplate_list.get_plate(plate_idx);
        plate_build_volume      = plate->get_build_volume();'''
assert old in it
it=it.replace(old,'''        // slicer-cli: PartPlate::get_build_volume() of the plate, which the caller makes (plate_pictures.cpp).
        plate_build_volume      = plate_build_volumes[plate_idx];''')
vb=rng(12400,12415).replace('bool GLCanvas3D::is_volume_in_plate_boundingbox','static bool is_volume_in_plate_boundingbox')
out='''// Parts of references/BambuStudio/src/slic3r/GUI/GLCanvas3D.cpp at 7aff212,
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
'''+vb+'''

static void _render_thumbnail_internal(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params,
    const std::vector<BoundingBoxf3>& plate_build_volumes, ModelObjectPtrs& model_objects, const GLVolumeCollection& volumes, std::vector<std::array<float, 4>>& extruder_colors,
    const std::shared_ptr<GLShaderProgram>& shader, Camera::EType camera_type, Camera::ViewAngleType camera_view_angle_type, bool for_picking, bool ban_light);

// GLCanvas3D.cpp 7971-8067
'''+fb+'''

// GLCanvas3D.cpp 12706-12929
'''+it+'''

} // namespace GUI
} // namespace Slic3r
'''
open('src/plate_pictures/bambu/thumbnail_render.cpp','w').write(out)
