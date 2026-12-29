//! macOS: a context of CGL, the layer the NSOpenGLContext of a GLFW window stands on. The pixel format is the one GLFW asks for
//! (nsgl_context.m), so the same renderer draws; there is no window and no window server is needed.

use std::ffi::{c_char, c_int, c_void, CStr};

use libloading::{Library, Symbol};

use crate::{Profile, StartError};

type PixelFormat = *mut c_void;
type ContextObject = *mut c_void;

const PFA_DOUBLE_BUFFER: c_int = 5;
const PFA_COLOR_SIZE: c_int = 8;
const PFA_ALPHA_SIZE: c_int = 11;
const PFA_DEPTH_SIZE: c_int = 12;
const PFA_STENCIL_SIZE: c_int = 13;
const PFA_ACCELERATED: c_int = 73;
const PFA_CLOSEST_POLICY: c_int = 74;
const PFA_OPENGL_PROFILE: c_int = 99;
const PROFILE_3_2_CORE: c_int = 0x3200;

pub(crate) struct Context {
    context: ContextObject,
    set_current: unsafe extern "C" fn(ContextObject) -> c_int,
    library: Library,
}

// SAFETY: a CGL context may be current on any thread, one at a time; `crate::Current` makes it so and ends it.
unsafe impl Send for Context {}
// SAFETY: as above; the fields are only read.
unsafe impl Sync for Context {}

impl Context {
    pub(crate) fn create(profile: Profile) -> Result<Self, StartError> {
        // SAFETY: the system's own framework; the functions are declared in its CGLTypes.h and OpenGL.h as they are here, the
        // attributes end with 0, and every pointer given is to a local that outlives the call.
        unsafe {
            let library = Library::new("/System/Library/Frameworks/OpenGL.framework/OpenGL").map_err(|e| StartError::Library(e.to_string()))?;
            let missing = |_| StartError::NoFunctions;
            let choose: Symbol<unsafe extern "C" fn(*const c_int, *mut PixelFormat, *mut c_int) -> c_int> =
                library.get(b"CGLChoosePixelFormat\0").map_err(missing)?;
            let destroy: Symbol<unsafe extern "C" fn(PixelFormat) -> c_int> = library.get(b"CGLDestroyPixelFormat\0").map_err(missing)?;
            let create: Symbol<unsafe extern "C" fn(PixelFormat, ContextObject, *mut ContextObject) -> c_int> =
                library.get(b"CGLCreateContext\0").map_err(missing)?;
            let error: Symbol<unsafe extern "C" fn(c_int) -> *const c_char> = library.get(b"CGLErrorString\0").map_err(missing)?;
            let set_current = *library.get::<unsafe extern "C" fn(ContextObject) -> c_int>(b"CGLSetCurrentContext\0").map_err(missing)?;
            let reason = |code: c_int| {
                let text = error(code);
                StartError::NoContext(if text.is_null() { String::new() } else { CStr::from_ptr(text).to_string_lossy().into_owned() })
            };
            let mut attributes = vec![PFA_ACCELERATED, PFA_CLOSEST_POLICY];
            if profile == Profile::Gl33 {
                attributes.extend([PFA_OPENGL_PROFILE, PROFILE_3_2_CORE]);
            }
            attributes.extend([PFA_COLOR_SIZE, 24, PFA_ALPHA_SIZE, 8, PFA_DEPTH_SIZE, 24, PFA_STENCIL_SIZE, 8, PFA_DOUBLE_BUFFER, 0]);
            let (mut format, mut found) = (std::ptr::null_mut(), 0);
            let code = choose(attributes.as_ptr(), &mut format, &mut found);
            if code != 0 {
                return Err(reason(code));
            }
            if format.is_null() {
                return Err(StartError::NoContext("Failed to find a suitable pixel format".to_owned()));
            }
            let mut context = std::ptr::null_mut();
            let code = create(format, std::ptr::null_mut(), &mut context);
            destroy(format);
            if code != 0 || context.is_null() {
                return Err(reason(code));
            }
            Ok(Self { context, set_current, library })
        }
    }

    pub(crate) fn make_current(&self) -> bool {
        // SAFETY: the context lives as long as the process, and no other thread holds it (`crate::Current`).
        unsafe { (self.set_current)(self.context) == 0 }
    }

    pub(crate) fn release(&self) {
        // SAFETY: a null context ends the current one.
        unsafe { (self.set_current)(std::ptr::null_mut()) };
    }

    pub(crate) fn function(&self, name: &str) -> *const c_void {
        // SAFETY: only the address is taken.
        unsafe { self.library.get::<*const c_void>(name.as_bytes()).map_or(std::ptr::null(), |symbol| symbol.try_as_raw_ptr().map_or(std::ptr::null(), |p| p.cast_const())) }
    }
}
