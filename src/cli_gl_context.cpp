// cli_gl_context.cpp — see cli_gl_context.hpp.
#include "cli_gl_context.hpp"

#include <glad/gl.h>

#include <boost/log/trivial.hpp>

#if defined(__linux__)
#define EGL_NO_X11
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <dlfcn.h>
#else
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#endif

namespace slicer_cli {
namespace {

using LoadFunc = void* (*)(const char*);
LoadFunc g_load = nullptr;   // the context's loader, once current

// The context the official command lines ask for. Bambu Studio and Snapmaker
// Orca pass glfwGetVersion() (BambuStudio.cpp 6659-6673, Snapmaker_Orca.cpp
// 5470-5482), which is 3.3 with the GLFW 3.3.7 their deps build
// (deps/GLFW/GLFW.cmake); OrcaSlicer asks for 3.3 itself (OrcaSlicer.cpp
// 7555-7557). slicer-cli asks for 3.3 on every engine, whatever GLFW it links.
constexpr int kGlMajor = 3;
constexpr int kGlMinor = 3;

const char* const kTurnOff = " Pass --no-plate-pictures to skip the pictures without this note.";

#if defined(__linux__)

const char* const kInstall =
    " Install libEGL with Mesa's EGL and DRI drivers (Debian/Ubuntu: libegl1 libegl-mesa0 libgl1-mesa-dri; "
    "Fedora/RHEL: mesa-libEGL mesa-dri-drivers; Arch: mesa).";

bool make_current(std::string& why) {
    // Kept open for the whole run: the GL functions glad loads live in it.
    void* egl = dlopen("libEGL.so.1", RTLD_NOW | RTLD_LOCAL);
    if (egl == nullptr) {
        why = std::string("libEGL.so.1 could not be opened (") + dlerror() + ")." + kInstall + kTurnOff;
        return false;
    }
    const auto get_proc = reinterpret_cast<PFNEGLGETPROCADDRESSPROC>(dlsym(egl, "eglGetProcAddress"));
    if (get_proc == nullptr) {
        why = std::string("libEGL.so.1 has no eglGetProcAddress.") + kInstall + kTurnOff;
        return false;
    }
    const auto get_platform_display =
        reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(get_proc("eglGetPlatformDisplayEXT"));
    const auto get_display  = reinterpret_cast<PFNEGLGETDISPLAYPROC>(get_proc("eglGetDisplay"));
    const auto initialize   = reinterpret_cast<PFNEGLINITIALIZEPROC>(get_proc("eglInitialize"));
    const auto bind_api     = reinterpret_cast<PFNEGLBINDAPIPROC>(get_proc("eglBindAPI"));
    const auto create       = reinterpret_cast<PFNEGLCREATECONTEXTPROC>(get_proc("eglCreateContext"));
    const auto make_cur     = reinterpret_cast<PFNEGLMAKECURRENTPROC>(get_proc("eglMakeCurrent"));
    const auto query_string = reinterpret_cast<PFNEGLQUERYSTRINGPROC>(get_proc("eglQueryString"));
    if (initialize == nullptr || bind_api == nullptr || create == nullptr || make_cur == nullptr) {
        why = std::string("libEGL.so.1 lacks the EGL 1.4 functions.") + kInstall + kTurnOff;
        return false;
    }
    // Mesa's surfaceless platform needs no display server and no GPU (it falls
    // back to llvmpipe); the default display is the second try, for a driver
    // that has no surfaceless platform.
    EGLDisplay display = EGL_NO_DISPLAY;
    EGLint major = 0, minor = 0;
    if (get_platform_display != nullptr) {
        display = get_platform_display(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
        if (display != EGL_NO_DISPLAY && !initialize(display, &major, &minor))
            display = EGL_NO_DISPLAY;
    }
    if (display == EGL_NO_DISPLAY && get_display != nullptr) {
        display = get_display(EGL_DEFAULT_DISPLAY);
        if (display != EGL_NO_DISPLAY && !initialize(display, &major, &minor))
            display = EGL_NO_DISPLAY;
    }
    if (display == EGL_NO_DISPLAY) {
        why = std::string("EGL found no display to draw on: neither Mesa's surfaceless platform nor a default display started.") +
              kInstall + kTurnOff;
        return false;
    }
    if (query_string != nullptr)
        BOOST_LOG_TRIVIAL(info) << "EGL " << major << "." << minor << " vendor " << (query_string(display, EGL_VENDOR) ? query_string(display, EGL_VENDOR) : "?");
    if (!bind_api(EGL_OPENGL_API)) {
        why = std::string("EGL does not offer desktop OpenGL.") + kInstall + kTurnOff;
        return false;
    }
    // A compatibility profile, as the official command lines ask GLFW for one
    // off macOS (BambuStudio.cpp 6684-6686); then whatever the driver offers,
    // as OrcaSlicer retries (OrcaSlicer.cpp 7570-7578).
    const EGLint attribs[] = {EGL_CONTEXT_MAJOR_VERSION, kGlMajor, EGL_CONTEXT_MINOR_VERSION, kGlMinor,
                              EGL_CONTEXT_OPENGL_PROFILE_MASK, EGL_CONTEXT_OPENGL_COMPATIBILITY_PROFILE_BIT, EGL_NONE};
    EGLContext context = create(display, static_cast<EGLConfig>(nullptr), EGL_NO_CONTEXT, attribs);
    if (context == EGL_NO_CONTEXT)
        context = create(display, static_cast<EGLConfig>(nullptr), EGL_NO_CONTEXT, nullptr);
    if (context == EGL_NO_CONTEXT) {
        why = std::string("EGL could not make an OpenGL context without a surface (EGL_KHR_no_config_context and "
                          "EGL_KHR_surfaceless_context are needed).") + kInstall + kTurnOff;
        return false;
    }
    if (!make_cur(display, EGL_NO_SURFACE, EGL_NO_SURFACE, context)) {
        why = std::string("EGL could not make the OpenGL context current.") + kInstall + kTurnOff;
        return false;
    }
    g_load = reinterpret_cast<LoadFunc>(get_proc);
    if (gladLoadGL(reinterpret_cast<GLADloadfunc>(get_proc)) == 0) {
        why = std::string("The OpenGL functions could not be loaded through EGL.") + kInstall + kTurnOff;
        return false;
    }
    return true;
}

#else // macOS, Windows

void glfw_callback(int error_code, const char* description) {
    // BambuStudio.cpp 679-682.
    BOOST_LOG_TRIVIAL(error) << "glfw callback, error code " << error_code << ", description " << (description ? description : "");
}

bool make_current(std::string& why) {
    // BambuStudio.cpp 6663-6699 at 56a57d0; OrcaSlicer.cpp 7545-7590 at f92a7c0.
    glfwSetErrorCallback(glfw_callback);
    if (glfwInit() == GLFW_FALSE) {
        const char* msg = nullptr;
        glfwGetError(&msg);
        why = std::string("GLFW could not start (") + (msg ? msg : "no reason given") + ")." + kTurnOff;
        return false;
    }
#if defined(__APPLE__) && defined(ENGINE_SNAPMAKER)
    // slicer-cli: Snapmaker Orca's 140 shaders write gl_FragColor
    // (resources/shaders/140/thumbnail.fs 17-19), which a macOS core profile
    // refuses, so the core 3.x context Snapmaker_Orca.cpp 5482-5493 asks for
    // compiles none of them. Its desktop app draws on macOS in the legacy
    // context its canvas gets (OpenGLManager.cpp 348-361 ask no core profile),
    // where its OpenGLManager takes the 110 shaders and draws without vertex
    // array objects (VertexArraysSupported). The pictures do the same here.
#else
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, kGlMajor);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, kGlMinor);
#endif
    glfwWindowHint(GLFW_RED_BITS, 8);
    glfwWindowHint(GLFW_GREEN_BITS, 8);
    glfwWindowHint(GLFW_BLUE_BITS, 8);
    glfwWindowHint(GLFW_ALPHA_BITS, 8);
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
#if defined(__APPLE__) && defined(ENGINE_SNAPMAKER)
    // (the legacy context: no profile asked)
#elif defined(__APPLE__)
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#else
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_COMPAT_PROFILE);
#endif
    GLFWwindow* window = glfwCreateWindow(640, 480, "base_window", nullptr, nullptr);
#ifndef __APPLE__
    if (window == nullptr) {
        // OrcaSlicer.cpp 7570-7578: take whatever the driver offers.
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 1);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_ANY_PROFILE);
        window = glfwCreateWindow(640, 480, "base_window", nullptr, nullptr);
    }
#endif
    if (window == nullptr) {
        const char* msg = nullptr;
        glfwGetError(&msg);
        why = std::string("No OpenGL context could be made (") + (msg ? msg : "no reason given") +
              "): the system has no OpenGL 3.3 driver for this session; install or update the graphics driver." + kTurnOff;
        return false;
    }
    glfwMakeContextCurrent(window);
    g_load = reinterpret_cast<LoadFunc>(glfwGetProcAddress);
    if (gladLoadGL(reinterpret_cast<GLADloadfunc>(glfwGetProcAddress)) == 0) {
        why = std::string("The OpenGL functions could not be loaded.") + kTurnOff;
        return false;
    }
    return true;
}

#endif

} // namespace

bool make_gl_context_current(std::string& why) {
    static int state = 0;   // 0 not tried, 1 current, -1 failed
    static std::string first_why;
    if (state == 0) {
        state = make_current(first_why) ? 1 : -1;
#if defined(__APPLE__) && defined(ENGINE_SNAPMAKER)
        // Snapmaker Orca's legacy macOS context (above): framebuffers from
        // OpenGL 3.0 or an extension (OpenGLManager::init_gl picks its
        // framebuffer type from these), and its draw takes no vertex arrays.
        const bool usable = GLAD_GL_VERSION_3_0 || GLAD_GL_ARB_framebuffer_object || GLAD_GL_EXT_framebuffer_object;
        const char* const needs = "OpenGL 3.0 or framebuffer objects";
#else
        // OpenGL 3.0: the copied renderers draw into a framebuffer with vertex
        // array objects, and OrcaSlicer's manager takes a context without
        // GL_ARB_compatibility for a core profile (OpenGLManager.cpp 147 at
        // f92a7c0), whose draw calls glGenVertexArrays, which an older
        // context does not load.
        const bool usable = GLAD_GL_VERSION_3_0;
        const char* const needs = "OpenGL 3.0";
#endif
        if (state > 0 && !usable) {
            first_why = "The OpenGL driver offers " + gl_context_description() + "; plate pictures need " + needs +
                        ". Install or update the graphics driver." + kTurnOff;
            state = -1;
        }
        if (state > 0)
            BOOST_LOG_TRIVIAL(info) << "plate pictures: OpenGL " << gl_context_description();
        else
            BOOST_LOG_TRIVIAL(error) << "plate pictures: " << first_why;
    }
    why = first_why;
    return state > 0;
}

void* gl_get_proc_address(const char* name) {
    return g_load != nullptr ? g_load(name) : nullptr;
}

std::string gl_context_description() {
    const auto str = [](GLenum name) {
        const GLubyte* s = glad_glGetString ? glGetString(name) : nullptr;
        return s ? std::string(reinterpret_cast<const char*>(s)) : std::string("?");
    };
    return str(GL_RENDERER) + ", OpenGL " + str(GL_VERSION);
}

} // namespace slicer_cli
