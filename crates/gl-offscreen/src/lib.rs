//! An OpenGL context nobody sees, and the OpenGL calls that draw the plate pictures into a framebuffer of their own.
//!
//! The command line's own crate forbids `unsafe`; what a graphics driver needs of it is here: the context
//! ([`Context::start`], one file per operating system) and the functions of the driver, looked up by name when the context
//! starts ([`Gl`]). No library is linked: the system's OpenGL is opened when a picture is wanted.

use std::sync::{Mutex, MutexGuard, PoisonError};

mod functions;
#[cfg(target_os = "macos")]
#[path = "cgl.rs"]
mod system;
#[cfg(target_os = "windows")]
#[path = "wgl.rs"]
mod system;
#[cfg(not(any(target_os = "macos", target_os = "windows")))]
#[path = "egl.rs"]
mod system;

pub use functions::{Capability, DepthBuffer, FramebufferNames, Gl, Indices, Mesh, Program, Target, VertexArray};

/// Which context to ask the system for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Profile {
    /// OpenGL 3.3: the core profile on macOS, the compatibility profile elsewhere.
    Gl33,
    /// macOS: the legacy context, OpenGL 2.1. The other systems have no such difference and take [`Profile::Gl33`].
    Legacy,
}

/// Why no context could be made.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StartError {
    /// The system's library could not be opened, with the system's reason.
    Library(String),
    /// EGL: `eglGetProcAddress` is missing.
    NoGetProcAddress,
    /// EGL: a function of EGL 1.4 is missing.
    OldEgl,
    /// EGL: no display started.
    NoDisplay,
    /// EGL: no desktop OpenGL.
    NoDesktopGl,
    /// No context, with the system's reason where it gives one.
    NoContext(String),
    /// The context did not become the current one.
    NotCurrent,
    /// The functions of OpenGL are not there.
    NoFunctions,
}

/// What the driver says of itself.
#[derive(Debug, Clone, Default)]
pub struct Info {
    /// `GL_RENDERER`
    pub renderer: Option<String>,
    /// `GL_VERSION`
    pub version: Option<String>,
    /// The version in numbers.
    pub number: (u32, u32),
    pub extensions: std::collections::BTreeSet<String>,
}

/// A context. It is current on a thread only while a [`Current`] of it lives, so that a run may draw on more than one thread.
pub struct Context {
    system: system::Context,
    info: Info,
    gl: Option<Gl>,
    /// Held while the context is current: a context is current on one thread at a time.
    in_use: Mutex<()>,
}

/// The context is current on this thread until this is dropped. The guard keeps it from being handed to another thread.
pub struct Current<'a> {
    context: &'a Context,
    gl: &'a Gl,
    _in_use: MutexGuard<'a, ()>,
}

impl Context {
    pub fn start(profile: Profile) -> Result<Self, StartError> {
        let system = system::Context::create(profile)?;
        if !system.make_current() {
            return Err(StartError::NotCurrent);
        }
        let loaded = functions::info(&|name| system.function(name)).map(|info| (info, Gl::load(&|name| system.function(name))));
        system.release();
        let (info, gl) = loaded.ok_or(StartError::NoFunctions)?;
        Ok(Self { system, info, gl, in_use: Mutex::new(()) })
    }

    pub fn info(&self) -> &Info {
        &self.info
    }

    /// Makes the context the current one of this thread; `None` when the system refuses or the driver lacks the functions of
    /// OpenGL 2.0. Waits for another thread that draws; a thread that already is in the context must not enter it again.
    pub fn enter(&self) -> Option<Current<'_>> {
        let gl = self.gl.as_ref()?;
        let in_use = self.in_use.lock().unwrap_or_else(PoisonError::into_inner);
        self.system.make_current().then_some(Current { context: self, gl, _in_use: in_use })
    }
}

impl std::ops::Deref for Current<'_> {
    type Target = Gl;
    fn deref(&self) -> &Gl {
        self.gl
    }
}

impl Drop for Current<'_> {
    fn drop(&mut self) {
        self.context.system.release();
    }
}

/// The address a loader gives for a name; null when there is none.
type Loader<'a> = &'a dyn Fn(&str) -> *const std::ffi::c_void;
