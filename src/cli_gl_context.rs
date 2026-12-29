//! src/cli_gl_context.cpp: the one OpenGL context of a run, tried once, and the sentences of a run that gets none.
//!
//! The C++ asks GLFW for a hidden window on macOS and Windows; here the context is made without that library, with the same
//! format and version (crates/gl-offscreen).

use std::sync::OnceLock;

use gl_offscreen::{Context, Info, Profile, StartError};

use crate::plate_pictures::Renderer;

const TURN_OFF: &str = " Pass --no-plate-pictures to skip the pictures without this note.";

/// What to install, on Linux.
const INSTALL: &str = " Install libEGL with Mesa's EGL and DRI drivers (Debian/Ubuntu: libegl1 libegl-mesa0 libgl1-mesa-dri; \
                       Fedora/RHEL: mesa-libEGL mesa-dri-drivers; Arch: mesa).";

/// `make_gl_context_current`: the context, or why there is none. It is made on the first call; [`Context::enter`] makes it the
/// current one of a thread.
pub(crate) fn gl_context(renderer: Renderer) -> Result<&'static Context, String> {
    static CONTEXT: OnceLock<Result<Context, String>> = OnceLock::new();
    CONTEXT.get_or_init(|| start(renderer)).as_ref().map_err(Clone::clone)
}

fn start(renderer: Renderer) -> Result<Context, String> {
    // Snapmaker Orca's 140 shaders write gl_FragColor, which a macOS core profile refuses; its desktop app draws on macOS in
    // the legacy context, with the 110 shaders and without vertex array objects.
    let legacy = cfg!(target_os = "macos") && renderer == Renderer::SnapmakerOrca;
    let context = Context::start(if legacy { Profile::Legacy } else { Profile::Gl33 }).map_err(|error| sentence(&error))?;
    let info = context.info();
    let core30 = info.number >= (3, 0);
    let (usable, needs) = if legacy {
        let framebuffers = ["GL_ARB_framebuffer_object", "GL_EXT_framebuffer_object"].iter().any(|name| info.extensions.contains(*name));
        (core30 || framebuffers, "OpenGL 3.0 or framebuffer objects")
    } else {
        // The renderers draw into a framebuffer with vertex array objects.
        (core30, "OpenGL 3.0")
    };
    if usable {
        return Ok(context);
    }
    Err(format!("The OpenGL driver offers {}; plate pictures need {needs}. Install or update the graphics driver.{TURN_OFF}", gl_context_description(info)))
}

fn sentence(error: &StartError) -> String {
    if cfg!(any(target_os = "macos", target_os = "windows")) {
        return match error {
            StartError::Library(why) | StartError::NoContext(why) => {
                let why = if why.is_empty() { "no reason given" } else { why };
                format!(
                    "No OpenGL context could be made ({why}): the system has no OpenGL 3.3 driver for this session; install or update the \
                     graphics driver.{TURN_OFF}"
                )
            }
            _ => format!("The OpenGL functions could not be loaded.{TURN_OFF}"),
        };
    }
    let what = match error {
        StartError::Library(why) => format!("libEGL.so.1 could not be opened ({why})."),
        StartError::NoGetProcAddress => "libEGL.so.1 has no eglGetProcAddress.".to_owned(),
        StartError::OldEgl => "libEGL.so.1 lacks the EGL 1.4 functions.".to_owned(),
        StartError::NoDisplay => "EGL found no display to draw on: neither Mesa's surfaceless platform nor a default display started.".to_owned(),
        StartError::NoDesktopGl => "EGL does not offer desktop OpenGL.".to_owned(),
        StartError::NoContext(_) => "EGL could not make an OpenGL context without a surface (EGL_KHR_no_config_context and \
                                     EGL_KHR_surfaceless_context are needed)."
            .to_owned(),
        StartError::NotCurrent => "EGL could not make the OpenGL context current.".to_owned(),
        StartError::NoFunctions => "The OpenGL functions could not be loaded through EGL.".to_owned(),
    };
    format!("{what}{INSTALL}{TURN_OFF}")
}

/// `gl_context_description`
pub(crate) fn gl_context_description(info: &Info) -> String {
    let or_unknown = |text: &Option<String>| text.clone().unwrap_or_else(|| "?".to_owned());
    format!("{}, OpenGL {}", or_unknown(&info.renderer), or_unknown(&info.version))
}
