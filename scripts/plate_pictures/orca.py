import sys
sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from port import *
E='references/OrcaSlicer/src/slic3r/GUI/'
P='src/plate_pictures/orca/'
PIN='f92a7c0'

# GLCanvas3D thumbnail functions
src=open(E+'GLCanvas3D.cpp').read().split('\n')
it=rng(src,7038,7274)
it=sub(it,'void GLCanvas3D::render_thumbnail_internal(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params,\n    PartPlateList& partplate_list,',
       'static void render_thumbnail_internal(ThumbnailData& thumbnail_data, const ThumbnailsParams& thumbnail_params,\n    const std::vector<BoundingBoxf3>& plate_build_volumes, // slicer-cli: was PartPlateList& partplate_list\n   ')
it=sub(it,'''        PartPlate *   plate              = partplate_list.get_plate(plate_idx);
        plate_build_volume = plate->get_build_volume();''','''        // slicer-cli: PartPlate::get_build_volume() of the plate, which the caller makes (plate_pictures.cpp).
        plate_build_volume = plate_build_volumes[plate_idx];''')
it=sub(it,'''
    // Puts the canvas viewport back in place of the thumbnail one set above. The CLI renders
    // thumbnails with no application and no plater, so there is no canvas viewport to restore.
    if (wxTheApp != nullptr)
        if (Plater *plater = wxGetApp().plater(); plater != nullptr)
            plater->get_camera().apply_viewport();''','''
    // slicer-cli: the canvas viewport restore (wxTheApp, plater) is left out: there is no app, as in the CLI.''')
fb=rng(src,7276,7387)
fb=sub(fb,'void GLCanvas3D::render_thumbnail_framebuffer(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,\n    PartPlateList& partplate_list,',
       'void render_thumbnail_framebuffer(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,\n    const std::vector<BoundingBoxf3>& plate_build_volumes, // slicer-cli: was PartPlateList& partplate_list\n   ')
fb=sub(fb,'render_thumbnail_internal(thumbnail_data, thumbnail_params, partplate_list,','render_thumbnail_internal(thumbnail_data, thumbnail_params, plate_build_volumes,')
fe=rng(src,7389,7496)
fe=sub(fe,'void GLCanvas3D::render_thumbnail_framebuffer_ext(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,\n    PartPlateList& partplate_list,',
       'void render_thumbnail_framebuffer_ext(ThumbnailData& thumbnail_data, unsigned int w, unsigned int h, const ThumbnailsParams& thumbnail_params,\n    const std::vector<BoundingBoxf3>& plate_build_volumes, // slicer-cli: was PartPlateList& partplate_list\n   ')
fe=sub(fe,'render_thumbnail_internal(thumbnail_data, thumbnail_params, partplate_list,','render_thumbnail_internal(thumbnail_data, thumbnail_params, plate_build_volumes,')
for t in (fb,fe):
    assert 'partplate_list,' not in t.replace('was PartPlateList& partplate_list','')
out=f'''// Parts of references/OrcaSlicer/src/slic3r/GUI/GLCanvas3D.cpp at {PIN}, for
// the plate pictures: the static functions the official command line calls
// (GLCanvas3D::render_thumbnail_framebuffer and _ext, OrcaSlicer.cpp 7706,
// 7714, 7758, 7768, 7846-7871) and render_thumbnail_internal. They are free
// functions here, as GLCanvas3D.hpp needs the app. Edits, marked
// "slicer-cli:": the plate's build volume is passed in, where the upstream
// asks the PartPlateList (slicer-cli has no PartPlate), and the canvas
// viewport restore, which needs the app, is left out. Everything else is the
// upstream text.
#include "thumbnail_render.hpp"

#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/Model.hpp"
#include "slic3r/GUI/3DScene.hpp"
#include "slic3r/GUI/GLShader.hpp"
#include "slic3r/GUI/OpenGLManager.hpp"

#include <glad/gl.h>
#include <boost/log/trivial.hpp>
#include <boost/format.hpp>

Slic3r::ColorRGBA adjust_color_for_rendering(const Slic3r::ColorRGBA &colors); // 3DScene.cpp 114

namespace Slic3r {{
namespace GUI {{

// GLCanvas3D.cpp 7038-7274
{it}

// GLCanvas3D.cpp 7276-7387
{fb}

// GLCanvas3D.cpp 7389-7496
{fe}

}} // namespace GUI
}} // namespace Slic3r
'''
open(P+'thumbnail_render.cpp','w').write(out)

# 3DScene subset
src=open(E+'3DScene.cpp').read().split('\n')
parts=[(75,125),(127,128),(187,217),(242,326),(328,407),(409,447),(449,493),(510,537)]
body=''
for a,b in parts:
    body+=f'\n// 3DScene.cpp {a}-{b}\n'+rng(src,a,b)+'\n'
body+='''
// slicer-cli: GLVolume::transformed_non_sinking_bounding_box (3DScene.cpp 495-508) left out: it reads the app's model.

// slicer-cli: GLVolume::render and render_with_outline (3DScene.cpp 539-705) are the desktop's
// draw path, which reads the app's shader and model (wxGetApp); they are never called for a
// picture. Defined empty because they are virtual (3DScene.hpp 367-370).
void GLVolume::render()
{
}

void GLVolume::render_with_outline(const GUI::Size&)
{
}
'''
for a,b in [(707,813),(815,816),(826,829),(895,945)]:
    body+=f'\n// 3DScene.cpp {a}-{b}\n'+rng(src,a,b)+'\n'
body+='''// slicer-cli: GLVolume::is_sinking (3DScene.cpp 818-824) left out: it reads the app's printer preset.

} // namespace Slic3r
'''
body=sub(body,'''                mmuseg_models[idx].init_from(its_per_color[idx]);''','''                // slicer-cli: a paint state no facet uses gives an empty set;
                // leave its model uninitialised (the draw loop skips those)
                // instead of hitting init_from's assert on empty geometry.
                if (its_per_color[idx].indices.empty())
                    continue;
                mmuseg_models[idx].init_from(its_per_color[idx]);''')
out=f'''// Parts of references/OrcaSlicer/src/slic3r/GUI/3DScene.cpp at {PIN}, for
// the plate pictures: the GLVolumes the official command line loads
// (GLVolumeCollection::load_object_volume, OrcaSlicer.cpp 7632) and draws
// (GLVolume::simple_render, called by render_thumbnail_internal). Each block
// below is the upstream text of the lines it names. Left out: the desktop's
// draw and selection code, which needs the app (wxGetApp).
#include <glad/gl.h>

#include "slic3r/GUI/3DScene.hpp"
#include "slic3r/GUI/GLShader.hpp"
#include "slic3r/GUI/MeshUtils.hpp"
// slicer-cli: GUI_App.hpp, GUI_Colors.hpp, Plater.hpp, PartPlate.hpp, BitmapCache.hpp, Camera.hpp,
// ImGuiWrapper.hpp and GUI_ObjectList.hpp left out (wxWidgets).

#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/SLAPrint.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/Color.hpp"

#include <algorithm>
#include <assert.h>
#include <boost/log/trivial.hpp>
#include <Eigen/Dense>
{body}'''
open(P+'3DScene_volumes.cpp','w').write(out)

# OpenGLManager
s=open(E+'OpenGLManager.cpp').read()
s=f'''// Copied from references/OrcaSlicer/src/slic3r/GUI/OpenGLManager.cpp at
// {PIN} for the plate pictures. Edits, marked "slicer-cli:": the wxWidgets
// parts are left out (the wx includes, init_glcontext, the make-current
// failure report, create_wxglcanvas, is_scene_canvas, detect_multisample and
// init_gl's message boxes; the CLI passes popup_error = false), and init_gl
// loads the GL functions through the context slicer-cli made
// (cli_gl_context.cpp), as the upstream does for its own EGL context
// (263-275), where it would open libGL itself. Everything else is the
// upstream text.
'''+s
s=sub(s,'#include "GUI.hpp"\n#include "I18N.hpp"\n#include "format.hpp"\n','// slicer-cli: GUI.hpp, I18N.hpp and format.hpp left out (wxWidgets).\n#include "cli_gl_context.hpp"\n')
a=s.index('#include <wx/gdicmn.h>'); b=s.index('namespace Slic3r {')
s=s[:a]+'// slicer-cli: the wx includes, GUI_Init.hpp, MacDarkMode.hpp, <windows.h> and LinuxDisplayBackend.hpp left out.\n#include "slic3r/GUI/GLShadersManager.hpp"\n\n'+s[b:]
s=sub(s,'''    m_shaders_manager.shutdown();

    if (m_context != nullptr)
        delete m_context;
}''','''    m_shaders_manager.shutdown();
    // slicer-cli: no wxGLContext here.
}''')
a=s.index('#if defined(__WXGTK__) && defined(wxHAS_EGL)\n        if (is_running_on_wayland())')
b=s.index('        if (version == 0) {',a)
s=s[:a]+'''        // slicer-cli: the functions come through the context's own loader, as the
        // upstream loads them for its EGL context (eglGetProcAddress).
        version = gladLoadGL((GLADloadfunc)slicer_cli::gl_get_proc_address);
'''+s[b:]
a=s.index('            // Complain about the OpenGL version.'); b=s.index('        if (valid_version)',a)
s=s[:a]+'            // slicer-cli: no message box (popup_error is false in the CLI).\n        }\n\n'+s[b:]
a=s.index('                BOOST_LOG_TRIVIAL(error) << "Unable to load shaders: "<<error<< std::endl;'); b=s.index('#ifdef _WIN32',a)
s=s[:a]+'                BOOST_LOG_TRIVIAL(error) << "Unable to load shaders: "<<error<< std::endl;\n                // slicer-cli: no message box (popup_error is false in the CLI).\n            }\n        }\n\n'+s[b:]
# everything from init_glcontext up to the end of the file's wx functions
a=s.index('wxGLContext* OpenGLManager::init_glcontext')
b=s.rindex('} // namespace GUI')
s=s[:a]+'''// slicer-cli: init_glcontext, the make-current failure report, create_wxglcanvas,
// is_scene_canvas and detect_multisample left out (wxGLCanvas). With no canvas
// the multisample state stays Unknown, as in the official command line, so
// can_multisample() is false.

'''+s[b:]
s=sub(s,"    return (Slic3r::GUI::mac_max_scaling_factor() > 1.0) ? std::min(m_max_tex_size, 8192) : std::min(m_max_tex_size / 2, 4096);",
"    // slicer-cli: was (mac_max_scaling_factor() > 1.0 ? ...), which asks the app's\n    // screen (MacDarkMode.mm); with no screen, the limits of a non-retina one.\n    return std::min(m_max_tex_size / 2, 4096);")
open(P+'OpenGLManager.cpp','w').write(s)

# GLShadersManager
s=open(E+'GLShadersManager.cpp').read()
s=f'''// Copied from references/OrcaSlicer/src/slic3r/GUI/GLShadersManager.cpp at
// {PIN} for the plate pictures. Edits, marked "slicer-cli:": the OpenGL
// version is read from OpenGLManager::get_gl_info() where the upstream asks
// wxGetApp() (which forwards to the same call, GUI_App.cpp), and the macOS
// version test asks the system rather than wxPlatformInfo. Everything else is
// the upstream text.
'''+s
s=sub(s,'#include "GUI_App.hpp"\n','// slicer-cli: GUI_App.hpp left out (wxWidgets).\n#ifdef __APPLE__\n#include <sys/sysctl.h>\n#endif\n')
s=sub(s,'GUI::wxGetApp().is_gl_version_greater_or_equal_to(3, 1)','GUI::OpenGLManager::get_gl_info().is_version_greater_or_equal_to(3, 1) /* slicer-cli: was GUI::wxGetApp() */')
s=sub(s,'GUI::wxGetApp().is_gl_version_greater_or_equal_to(3, 3)','GUI::OpenGLManager::get_gl_info().is_version_greater_or_equal_to(3, 3) /* slicer-cli: was GUI::wxGetApp() */')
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

# Camera
s=open(E+'Camera.cpp').read()
s=f'''// Copied from references/OrcaSlicer/src/slic3r/GUI/Camera.cpp at {PIN} for
// the plate pictures. Edits, marked "slicer-cli:": no app config (set_type's
// write for enable_update_config_on_type_change, which the thumbnail camera
// never sets; auto_type returns as the upstream does with no app), and the
// app's headers are left out. Everything else is the upstream text.
'''+s
s=sub(s,'#include "GUI_App.hpp"\n','// slicer-cli: GUI_App.hpp left out (wxWidgets).\n')
s=sub(s,'#include "Mouse3DController.hpp"\n#include "Plater.hpp"\n','// slicer-cli: Mouse3DController.hpp and Plater.hpp left out (wxWidgets).\n')
s=sub(s,'''        if (m_update_config_on_type_change_enabled) {
            wxGetApp().app_config->set_bool("use_perspective_camera", m_type == EType::Perspective);
        }
''','''        // slicer-cli: the app config write for m_update_config_on_type_change_enabled left out.
''')
s=drop_func(s,'void Camera::auto_type(EType preferred_type)','''Camera::auto_type: with no app (wxApp::GetInstance() == nullptr, as in the CLI) the upstream returns at once.
void Camera::auto_type(EType)
{
}''')
open(P+'Camera.cpp','w').write(s)

# GLModel
s=open(E+'GLModel.cpp').read()
s=f'''// Copied from references/OrcaSlicer/src/slic3r/GUI/GLModel.cpp at {PIN} for
// the plate pictures. Edits, marked "slicer-cli:": with no app the smooth
// normals are off and no current shader is asked for, as the upstream does
// when wxApp::GetInstance() is null (the CLI); render_instanced, which only the
// desktop calls, asks no app either. Everything else is the upstream text.
'''+s
s=sub(s,'#include "GUI_App.hpp"\n','// slicer-cli: GUI_App.hpp left out (wxWidgets).\n')
s=sub(s,'''    const bool smooth_normals_enabled = wxApp::GetInstance() != nullptr && wxGetApp().app_config != nullptr &&
                                        wxGetApp().app_config->get_bool(SETTING_OPENGL_PHONG_SMOOTH_NORMALS);''','''    const bool smooth_normals_enabled = false; // slicer-cli: no app (wxApp::GetInstance() == nullptr)''')
s=sub(s,'''    if (shader == nullptr && wxApp::GetInstance() != nullptr)
        shader = wxGetApp().get_current_shader();
''','''    // slicer-cli: no app, so no current shader to fall back on (wxApp::GetInstance() == nullptr).
''')
s=sub(s,'''    GLShaderProgram* shader = wxGetApp().get_current_shader();
    if (shader == nullptr || !boost::algorithm::iends_with''','''    GLShaderProgram* shader = nullptr; // slicer-cli: was wxGetApp().get_current_shader(); not called for pictures
    if (shader == nullptr || !boost::algorithm::iends_with''')
open(P+'GLModel.cpp','w').write(s)
print('ok')
