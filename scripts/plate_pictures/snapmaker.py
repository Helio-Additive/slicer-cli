import sys
sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from port import *
E='references/SnapmakerOrca/src/slic3r/GUI/'
P='src/plate_pictures/snapmaker/'
PIN='4e2cec3'
import os
os.makedirs(P, exist_ok=True)

src=open(E+'GLCanvas3D.cpp').read().split('\n')
it=rng(src,7512,7755)
it=sub(it,'void GLCanvas3D::render_thumbnail_internal(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params,\n    PartPlateList& partplate_list,',
       'static void render_thumbnail_internal(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params,\n    const std::vector<BoundingBoxf3>& plate_build_volumes, // slicer-cli: was PartPlateList& partplate_list\n   ')
it=sub(it,'''    PartPlate* plate = partplate_list.get_plate(plate_idx);
    BoundingBoxf3 plate_build_volume = plate->get_build_volume();''','''    // slicer-cli: PartPlate::get_build_volume() of the plate, which the caller makes (plate_pictures.cpp).
    BoundingBoxf3 plate_build_volume = plate_build_volumes[plate_idx];''')
fb=rng(src,7757,7864)
fb=sub(fb,'void GLCanvas3D::render_thumbnail_framebuffer(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,\n    PartPlateList& partplate_list,',
       'void render_thumbnail_framebuffer(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,\n    const std::vector<BoundingBoxf3>& plate_build_volumes, // slicer-cli: was PartPlateList& partplate_list\n   ')
fb=sub(fb,'render_thumbnail_internal(thumbnail_data, thumbnail_params, partplate_list,','render_thumbnail_internal(thumbnail_data, thumbnail_params, plate_build_volumes,')
fe=rng(src,7866,7968)
fe=sub(fe,'void GLCanvas3D::render_thumbnail_framebuffer_ext(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,\n    PartPlateList& partplate_list,',
       'void render_thumbnail_framebuffer_ext(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,\n    const std::vector<BoundingBoxf3>& plate_build_volumes, // slicer-cli: was PartPlateList& partplate_list\n   ')
fe=sub(fe,'render_thumbnail_internal(thumbnail_data, thumbnail_params, partplate_list,','render_thumbnail_internal(thumbnail_data, thumbnail_params, plate_build_volumes,')
fe=sub(fe,'glsafe(::glFramebufferTexture2D(GL_FRAMEBUFFER_EXT, GL_COLOR_ATTACHMENT0_EXT, GL_TEXTURE_2D, render_tex, 0));',
       'glsafe(::glFramebufferTexture2DEXT(GL_FRAMEBUFFER_EXT, GL_COLOR_ATTACHMENT0_EXT, GL_TEXTURE_2D, render_tex, 0)); // slicer-cli: was glFramebufferTexture2D, null in an EXT-only context; OrcaSlicer GLCanvas3D.cpp 7439 at 74449c7')
for t in (it,fb,fe):
    assert 'partplate_list' not in t.replace('was PartPlateList& partplate_list',''), t[:200]
    assert 'wxGetApp()' not in t.replace('//GLShaderProgram* shader = wxGetApp()','')
out=f'''// Parts of references/SnapmakerOrca/src/slic3r/GUI/GLCanvas3D.cpp at {PIN},
// for the plate pictures: the static functions the official command line calls
// (GLCanvas3D::render_thumbnail_framebuffer and _ext, Snapmaker_Orca.cpp
// 5621-5633, 5673-5685, 5757-5774) and render_thumbnail_internal. They are
// free functions here, as GLCanvas3D.hpp needs the app. Edit, marked
// "slicer-cli:": the plate's build volume is passed in, where the upstream
// asks the PartPlateList (slicer-cli has no PartPlate); the _ext function
// attaches its texture with glFramebufferTexture2DEXT, as OrcaSlicer does.
// Everything else is the upstream text.
#include "thumbnail_render.hpp"

#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/Model.hpp"
#include "slic3r/GUI/3DScene.hpp"
#include "slic3r/GUI/GLShader.hpp"
#include "slic3r/GUI/OpenGLManager.hpp"

#include <GL/glew.h>
#include <boost/log/trivial.hpp>
#include <boost/format.hpp>

Slic3r::ColorRGBA adjust_color_for_rendering(const Slic3r::ColorRGBA& colors); // 3DScene.cpp 98

namespace Slic3r {{
namespace GUI {{

// GLCanvas3D.cpp 7512-7755
{it}

// GLCanvas3D.cpp 7757-7864
{fb}

// GLCanvas3D.cpp 7866-7968
{fe}

}} // namespace GUI
}} // namespace Slic3r
'''
open(P+'thumbnail_render.cpp','w').write(out)

src=open(E+'3DScene.cpp').read().split('\n')
body=''
for a,b in [(41,69),(90,106),(108,199),(256,271),(295,325),(327,388),(390,584),(615,644)]:
    body+=f'\n// 3DScene.cpp {a}-{b}\n'+rng(src,a,b)+'\n'
body+='''
// slicer-cli: GLVolume::transformed_non_sinking_bounding_box (3DScene.cpp 586-613) left out: it reads the app's plater.

// slicer-cli: GLVolume::render (3DScene.cpp 646-659) is the desktop's draw path, which reads
// the app's shader and model (wxGetApp); it is never called for a picture. Defined empty
// because it is virtual (3DScene.hpp 359).
void GLVolume::render()
{
}
'''
for a,b in [(661,818),(828,828),(887,992),(1143,1156)]:
    body+=f'\n// 3DScene.cpp {a}-{b}\n'+rng(src,a,b)+'\n'
body+='''// slicer-cli: GLVolume::is_sinking (3DScene.cpp 820-826) left out: it reads the app's printer preset.

} // namespace Slic3r
'''
body=sub(body,'''                mmuseg_models[idx].init_from(its_per_color[idx]);''','''                // slicer-cli: a paint state no facet uses gives an empty set;
                // leave its model uninitialised (the draw loop skips those)
                // instead of hitting init_from's assert on empty geometry.
                if (its_per_color[idx].indices.empty())
                    continue;
                mmuseg_models[idx].init_from(its_per_color[idx]);''')
out=f'''// Parts of references/SnapmakerOrca/src/slic3r/GUI/3DScene.cpp at {PIN}, for
// the plate pictures: the GLVolumes the official command line loads
// (GLVolumeCollection::load_object_volume, Snapmaker_Orca.cpp 5547) and draws
// (GLVolume::simple_render, called by render_thumbnail_internal). Each block
// below is the upstream text of the lines it names. Left out: the desktop's
// draw and selection code, which needs the app (wxGetApp), and
// get_extruders_colors (72-88), which reads the app's plater.
#include <GL/glew.h>

#include "slic3r/GUI/3DScene.hpp"
#include "slic3r/GUI/GLShader.hpp"
#include "slic3r/GUI/MeshUtils.hpp"
// slicer-cli: GUI_App.hpp, GUI_Colors.hpp, Plater.hpp, BitmapCache.hpp, Camera.hpp and Frustum.hpp left out (wxWidgets).

#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/SLAPrint.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/QuadricEdgeCollapse.hpp"
#include "libslic3r/Color.hpp"

#include <thread>
#include <algorithm>
#include <assert.h>
#include <boost/log/trivial.hpp>
#include <Eigen/Dense>
{body}'''
open(P+'3DScene_volumes.cpp','w').write(out)

s=open(E+'OpenGLManager.cpp').read()
s=f'''// Copied from references/SnapmakerOrca/src/slic3r/GUI/OpenGLManager.cpp at
// {PIN} for the plate pictures. Edits, marked "slicer-cli:": the wxWidgets
// parts are left out (the wx includes, init_glcontext, create_wxglcanvas,
// detect_multisample and init_gl's message boxes; the CLI passes popup_error =
// false), and the destructor deletes no wxGLContext, which this program never
// makes. Everything else is the upstream text.
'''+s
s=sub(s,'#include "GUI.hpp"\n#include "I18N.hpp"\n','// slicer-cli: GUI.hpp and I18N.hpp left out (wxWidgets).\n')
a=s.index('#include <wx/glcanvas.h>'); b=s.index('namespace Slic3r {')
s=s[:a]+'// slicer-cli: <wx/glcanvas.h>, <wx/msgdlg.h>, <wx/thread.h>, <wx/platinfo.h> and MacDarkMode.hpp left out,\n// with <algorithm> and <cassert>, which only the buffer queue below uses.\n\n'+s[b:]
a=s.index('OpenGLManager::~OpenGLManager()'); b=s.index('bool OpenGLManager::init_gl(')
s=s[:a]+'''OpenGLManager::~OpenGLManager()
{
    m_shaders_manager.shutdown();

    if (!m_pendingBufferDeletes.empty()) {
        // No compatible canvas remains. The driver releases these buffers with the final shared context.
        BOOST_LOG_TRIVIAL(warning) << m_pendingBufferDeletes.size()
                                   << " pending buffer IDs will be released with the final OpenGL context";
        m_pendingBufferDeletes.clear();
    }
    // slicer-cli: no wxGLContext here.
}

'''+s[b:]
a=s.index('            // Complain about the OpenGL version.'); b=s.index('        if (valid_version)',a)
s=s[:a]+'            // slicer-cli: no message box (popup_error is false in the CLI).\n        }\n\n'+s[b:]
a=s.index('                BOOST_LOG_TRIVIAL(error) << "Unable to load shaders: "<<error<< std::endl;'); b=s.index('#ifdef _WIN32',a)
s=s[:a]+'                BOOST_LOG_TRIVIAL(error) << "Unable to load shaders: "<<error<< std::endl;\n                // slicer-cli: no message box (popup_error is false in the CLI).\n            }\n        }\n\n'+s[b:]
a=s.index('wxGLContext* OpenGLManager::init_glcontext'); b=s.rindex('} // namespace GUI')
s=s[:a]+'''// slicer-cli: init_glcontext, create_wxglcanvas and detect_multisample left out
// (wxGLCanvas), and the buffer delete queue (EnqueueBufferDeletes,
// FlushPendingBufferDeletes), which only the desktop's paint tools and canvas
// call (wxIsMainThread). With no canvas the multisample state stays Unknown, as in the
// official command line, so can_multisample() is false.

'''+s[b:]
s=sub(s,"    return (Slic3r::GUI::mac_max_scaling_factor() > 1.0) ? std::min(m_max_tex_size, 8192) : std::min(m_max_tex_size / 2, 4096);",
"    // slicer-cli: was (mac_max_scaling_factor() > 1.0 ? ...), which asks the app's\n    // screen (MacDarkMode.mm); with no screen, the limits of a non-retina one.\n    return std::min(m_max_tex_size / 2, 4096);")
open(P+'OpenGLManager.cpp','w').write(s)

s=open(E+'GLShadersManager.cpp').read()
s=f'''// Copied from references/SnapmakerOrca/src/slic3r/GUI/GLShadersManager.cpp at
// {PIN} for the plate pictures. Edits, marked "slicer-cli:": the OpenGL
// version is read from OpenGLManager::get_gl_info() where the upstream asks
// wxGetApp() (which forwards to the same call, GUI_App.cpp), and the macOS
// version test asks the system rather than wxPlatformInfo. Everything else is
// the upstream text.
'''+s
s=sub(s,'#include "GUI_App.hpp"\n','// slicer-cli: GUI_App.hpp left out (wxWidgets).\n#include "OpenGLManager.hpp"\n#ifdef __APPLE__\n#include <sys/sysctl.h>\n#endif\n#include <cstdlib>\n')
s=s.replace('GUI::wxGetApp().is_gl_version_greater_or_equal_to(','GUI::OpenGLManager::get_gl_info().is_version_greater_or_equal_to(')
assert 'GUI::wxGetApp' not in s
s=sub(s,'wxPlatformInfo::Get().GetOSMajorVersion() < 12','slicer_cli_macos_major_version() < 12 /* slicer-cli: was wxPlatformInfo::Get().GetOSMajorVersion() */')
s=sub(s,'namespace Slic3r {\n','''// slicer-cli: the macOS major version wxPlatformInfo gives the upstream
// (kern.osproductversion, "14.5" -> 14); 0 elsewhere.
static int slicer_cli_macos_major_version()
{
#ifdef __APPLE__
    char version[32] = {};
    size_t size = sizeof(version);
    if (sysctlbyname("kern.osproductversion", version, &size, nullptr, 0) == 0)
        return std::atoi(version);
#endif
    return 0;
}

namespace Slic3r {
''')
open(P+'GLShadersManager.cpp','w').write(s)

s=open(E+'Camera.cpp').read()
s=f'''// Copied from references/SnapmakerOrca/src/slic3r/GUI/Camera.cpp at {PIN}
// for the plate pictures. Edits, marked "slicer-cli:": no app config (set_type's
// write for enable_update_config_on_type_change, which the thumbnail camera
// never sets; auto_type, which only the desktop calls), and the app's headers
// are left out. Everything else is the upstream text.
'''+s
s=sub(s,'#include "GUI_App.hpp"\n','// slicer-cli: GUI_App.hpp left out (wxWidgets).\n')
s=sub(s,'#include "Mouse3DController.hpp"\n#include "Plater.hpp"\n','// slicer-cli: Mouse3DController.hpp and Plater.hpp left out (wxWidgets).\n')
s=sub(s,'''        if (m_update_config_on_type_change_enabled) {
            wxGetApp().app_config->set_bool("use_perspective_camera", m_type == EType::Perspective);
        }
''','''        // slicer-cli: the app config write for m_update_config_on_type_change_enabled left out.
''')
s=drop_func(s,'void Camera::auto_type(EType preferred_type)','''Camera::auto_type reads the app config; only the desktop calls it.
void Camera::auto_type(EType)
{
}''')
open(P+'Camera.cpp','w').write(s)

s=open(E+'GLModel.cpp').read()
s=f'''// Copied from references/SnapmakerOrca/src/slic3r/GUI/GLModel.cpp at {PIN}
// for the plate pictures. Edit, marked "slicer-cli:": GLModel::render draws with
// the shader in use, which the upstream asks the app for (wxGetApp(), whose
// get_current_shader is its OpenGLManager's, GUI_App.hpp 811); here it asks the
// OpenGLManager the command line made (plate_pictures.cpp). Everything else is
// the upstream text.
'''+s
s=sub(s,'#include "GUI_App.hpp"\n','// slicer-cli: GUI_App.hpp left out (wxWidgets).\n#include "OpenGLManager.hpp"\nnamespace slicer_cli { namespace pictures { Slic3r::GUI::OpenGLManager* current_opengl_manager(); } }\n')
s=s.replace('GLShaderProgram* shader = wxGetApp().get_current_shader();','GLShaderProgram* shader = slicer_cli::pictures::current_opengl_manager()->get_current_shader(); // slicer-cli: was wxGetApp().get_current_shader()')
assert 'wxGetApp' not in s.replace('was wxGetApp().get_current_shader()','').replace('(wxGetApp(), whose',''), [l for l in s.split('\n') if 'wxGetApp' in l]
open(P+'GLModel.cpp','w').write(s)
print('ok')
