//! Linux: src/cli_gl_context.cpp:40-129. libEGL is opened at run time, and the context has no surface: Mesa's surfaceless
//! platform needs no display server and no GPU; the default display is the second try, for a driver without that platform.

use std::ffi::{c_char, c_int, c_uint, c_void, CString};

use libloading::{Library, Symbol};

use crate::{Profile, StartError};

type Handle = *mut c_void;
type GetProcAddress = unsafe extern "C" fn(*const c_char) -> *const c_void;
type MakeCurrent = unsafe extern "C" fn(Handle, Handle, Handle, Handle) -> c_uint;

const PLATFORM_SURFACELESS_MESA: c_uint = 0x31DD;
const OPENGL_API: c_uint = 0x30A2;
const CONTEXT_MAJOR_VERSION: c_int = 0x3098;
const CONTEXT_MINOR_VERSION: c_int = 0x30FB;
const CONTEXT_OPENGL_PROFILE_MASK: c_int = 0x30FD;
const CONTEXT_OPENGL_COMPATIBILITY_PROFILE_BIT: c_int = 0x2;
const NONE: c_int = 0x3038;

pub(crate) struct Context {
    display: Handle,
    context: Handle,
    make_current: MakeCurrent,
    get_proc: GetProcAddress,
    /// Kept open for the whole run: the functions of OpenGL live in it.
    _library: Library,
}

// SAFETY: an EGL context may be current on any thread, one at a time; `crate::Current` makes it so and ends it.
unsafe impl Send for Context {}
// SAFETY: as above; the fields are only read.
unsafe impl Sync for Context {}

impl Context {
    pub(crate) fn create(_profile: Profile) -> Result<Self, StartError> {
        // SAFETY: the functions are declared in egl.h and eglext.h as they are here, every attribute list ends with EGL_NONE,
        // and every pointer given is to a local that outlives the call.
        unsafe {
            let library = Library::new("libEGL.so.1").map_err(|e| StartError::Library(e.to_string()))?;
            let get_proc: GetProcAddress = {
                let symbol: Symbol<GetProcAddress> = library.get(b"eglGetProcAddress\0").map_err(|_| StartError::NoGetProcAddress)?;
                *symbol
            };
            let function = |name: &str| look_up(get_proc, name);
            let platform_display = function("eglGetPlatformDisplayEXT");
            let get_display = function("eglGetDisplay");
            let (initialize, bind_api) = (function("eglInitialize"), function("eglBindAPI"));
            let (create, make_current) = (function("eglCreateContext"), function("eglMakeCurrent"));
            if initialize.is_null() || bind_api.is_null() || create.is_null() || make_current.is_null() {
                return Err(StartError::OldEgl);
            }
            let initialize: unsafe extern "C" fn(Handle, *mut c_int, *mut c_int) -> c_uint = std::mem::transmute(initialize);
            let bind_api: unsafe extern "C" fn(c_uint) -> c_uint = std::mem::transmute(bind_api);
            let create: unsafe extern "C" fn(Handle, Handle, Handle, *const c_int) -> Handle = std::mem::transmute(create);
            let make_current: MakeCurrent = std::mem::transmute(make_current);

            let started = |display: Handle| {
                let (mut major, mut minor) = (0, 0);
                !display.is_null() && initialize(display, &mut major, &mut minor) != 0
            };
            let mut display = std::ptr::null_mut();
            if !platform_display.is_null() {
                let of_platform: unsafe extern "C" fn(c_uint, Handle, *const c_int) -> Handle = std::mem::transmute(platform_display);
                display = of_platform(PLATFORM_SURFACELESS_MESA, std::ptr::null_mut(), std::ptr::null());
            }
            if !started(display) {
                display = std::ptr::null_mut();
                if !get_display.is_null() {
                    let default: unsafe extern "C" fn(Handle) -> Handle = std::mem::transmute(get_display);
                    display = default(std::ptr::null_mut());
                }
                if !started(display) {
                    return Err(StartError::NoDisplay);
                }
            }
            if bind_api(OPENGL_API) == 0 {
                return Err(StartError::NoDesktopGl);
            }
            // A compatibility profile, then whatever the driver offers.
            let attributes = [
                CONTEXT_MAJOR_VERSION,
                3,
                CONTEXT_MINOR_VERSION,
                3,
                CONTEXT_OPENGL_PROFILE_MASK,
                CONTEXT_OPENGL_COMPATIBILITY_PROFILE_BIT,
                NONE,
            ];
            let none = std::ptr::null_mut();
            let mut context = create(display, none, none, attributes.as_ptr());
            if context.is_null() {
                context = create(display, none, none, std::ptr::null());
            }
            if context.is_null() {
                return Err(StartError::NoContext(String::new()));
            }
            Ok(Self { display, context, make_current, get_proc, _library: library })
        }
    }

    pub(crate) fn make_current(&self) -> bool {
        // SAFETY: the display and the context live as long as the process, and no other thread holds the context
        // (`crate::Current`).
        unsafe { (self.make_current)(self.display, std::ptr::null_mut(), std::ptr::null_mut(), self.context) != 0 }
    }

    pub(crate) fn release(&self) {
        // SAFETY: no surface and no context end the current one.
        unsafe { (self.make_current)(self.display, std::ptr::null_mut(), std::ptr::null_mut(), std::ptr::null_mut()) };
    }

    pub(crate) fn function(&self, name: &str) -> *const c_void {
        // SAFETY: only the address is taken.
        unsafe { look_up(self.get_proc, name) }
    }
}

unsafe fn look_up(get_proc: GetProcAddress, name: &str) -> *const c_void {
    CString::new(name).map_or(std::ptr::null(), |name| get_proc(name.as_ptr()))
}
