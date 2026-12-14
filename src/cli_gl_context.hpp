// cli_gl_context.hpp — the OpenGL context the plate pictures are drawn in.
#pragma once

#include <string>

namespace slicer_cli {

/// Makes an OpenGL context current on this thread and loads the GL functions
/// (glad), once per run; later calls return the first answer. One way per
/// system:
///   - macOS and Windows: a hidden GLFW window, as the official command lines
///     make it (BambuStudio.cpp 6663-6700 at 56a57d0, OrcaSlicer.cpp 7545-7590
///     at f92a7c0, Snapmaker_Orca.cpp 5472-5509 at bac6fd5), on the system's
///     OpenGL.
///   - Linux: an EGL context on Mesa's surfaceless platform, so a machine with
///     no display and no GPU draws with llvmpipe. The official command lines ask
///     GLFW for an OSMesa context there; Mesa removed OSMesa in 25.1.
///     libEGL.so.1 is opened at run time: the program starts without it.
/// Returns false with `why` set to a sentence that names the cause and what to
/// install, or the flag that turns drawing off.
bool make_gl_context_current(std::string& why);

/// The GL function loader of the current context (eglGetProcAddress or
/// glfwGetProcAddress), for a copied OpenGLManager::init_gl that loads glad
/// itself; nullptr before make_gl_context_current succeeded.
void* gl_get_proc_address(const char* name);

/// The GL_RENDERER and GL_VERSION strings of the current context, for the
/// event that reports the pictures ("llvmpipe (LLVM 15.0.7, 128 bits)").
std::string gl_context_description();

} // namespace slicer_cli
