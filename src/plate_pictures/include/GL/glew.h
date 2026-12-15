// GL/glew.h for the plate picture port (src/plate_pictures).
//
// The Bambu Studio and Snapmaker Orca GUI files copied into
// src/plate_pictures/<engine>/ include <GL/glew.h>. slicer-cli loads OpenGL
// with glad instead (references/OrcaSlicer/src/glad at f92a7c0, OrcaSlicer's own
// loader, OpenGLManager.cpp 16 and 263-281 there): GLEW's glewInit asks GLX for
// a display and fails on the EGL context the Linux build makes with no display
// (src/cli_gl_context.cpp), while glad takes the context's own
// eglGetProcAddress / glfwGetProcAddress. This header maps the few GLEW names
// those files use onto glad, so the copied code keeps its upstream text.
#pragma once

#include <glad/gl.h>

#define GLEW_OK 0
#define GLEW_VERSION_3_0 GLAD_GL_VERSION_3_0
#define GLEW_ARB_framebuffer_object GLAD_GL_ARB_framebuffer_object
#define GLEW_EXT_framebuffer_object GLAD_GL_EXT_framebuffer_object
#define GLEW_EXT_texture_compression_s3tc GLAD_GL_EXT_texture_compression_s3tc
#define GLEW_EXT_texture_filter_anisotropic GLAD_GL_EXT_texture_filter_anisotropic
// OrcaSlicer's glad does not load the two vertex array object extensions; the
// copied OpenGLManager::init_gl tries them only below OpenGL 3.0, where the
// core VAO is missing, and slicer-cli asks for a 3.3 context.
#define GLEW_APPLE_vertex_array_object 0
#define GLEW_ARB_vertex_array_object 0
// So the APPLE branch the copied OpenGLManager keeps for that case compiles;
// with the extension reported missing it is never taken.
#define glGenVertexArraysAPPLE glGenVertexArrays
#define glBindVertexArrayAPPLE glBindVertexArray
#define glDeleteVertexArraysAPPLE glDeleteVertexArrays

// GLEW includes GL/glu.h; the copied OpenGLManager uses this one value of it
// (GLU's GLU_INVALID_ENUM) as a "no target" mark.
#ifndef GLU_INVALID_ENUM
#define GLU_INVALID_ENUM 100900
#endif

// The context is current and glad is loaded (slicer_cli::make_gl_context_current) before any
// copied init_gl runs, so glewInit has nothing left to do.
static int glewExperimental = 1;
inline int glewInit() { return GLAD_GL_VERSION_2_0 ? GLEW_OK : 1; }
