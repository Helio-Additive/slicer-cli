//! Windows: the context of a window that is never shown, as src/cli_gl_context.cpp:141-190 has GLFW make one: 8 bits a channel,
//! OpenGL 3.3 in the compatibility profile, then whatever the driver offers.

use std::ffi::{c_char, c_int, c_void, CString};

use libloading::Library;

use crate::{Profile, StartError};

type Handle = *mut c_void;

const CS_OWNDC: u32 = 0x0020;
const WS_OVERLAPPEDWINDOW: u32 = 0x00CF_0000;
const PFD_DOUBLEBUFFER: u32 = 0x1;
const PFD_DRAW_TO_WINDOW: u32 = 0x4;
const PFD_SUPPORT_OPENGL: u32 = 0x20;
const CONTEXT_MAJOR_VERSION: c_int = 0x2091;
const CONTEXT_MINOR_VERSION: c_int = 0x2092;
const CONTEXT_PROFILE_MASK: c_int = 0x9126;
const CONTEXT_COMPATIBILITY_PROFILE_BIT: c_int = 0x2;

/// `WNDCLASSEXW`
#[repr(C)]
struct WindowClass {
    size: u32,
    style: u32,
    procedure: *const c_void,
    class_extra: c_int,
    window_extra: c_int,
    instance: Handle,
    icon: Handle,
    cursor: Handle,
    background: Handle,
    menu_name: *const u16,
    class_name: *const u16,
    small_icon: Handle,
}

/// `PIXELFORMATDESCRIPTOR`
#[repr(C)]
#[derive(Default)]
struct PixelFormat {
    size: u16,
    version: u16,
    flags: u32,
    pixel_type: u8,
    color_bits: u8,
    color_shifts: [u8; 6],
    alpha_bits: u8,
    alpha_shift: u8,
    accum: [u8; 5],
    depth_bits: u8,
    stencil_bits: u8,
    aux_buffers: u8,
    layer_type: u8,
    reserved: u8,
    masks: [u32; 3],
}

type WglMakeCurrent = unsafe extern "system" fn(Handle, Handle) -> c_int;
type WglGetProcAddress = unsafe extern "system" fn(*const c_char) -> *const c_void;
type WglCreateContextAttribs = unsafe extern "system" fn(Handle, Handle, *const c_int) -> Handle;

pub(crate) struct Context {
    device: Handle,
    context: Handle,
    make_current: WglMakeCurrent,
    get_proc: WglGetProcAddress,
    opengl: Library,
    _user: Library,
    _gdi: Library,
}

// SAFETY: a WGL context may be current on any thread, one at a time; `crate::Current` makes it so and ends it. The window has a
// device context of its own (CS_OWNDC).
unsafe impl Send for Context {}
// SAFETY: as above; the fields are only read.
unsafe impl Sync for Context {}

unsafe fn function<T: Copy>(library: &Library, name: &[u8]) -> Result<T, StartError> {
    library.get::<T>(name).map(|symbol| *symbol).map_err(|_| StartError::NoFunctions)
}

impl Context {
    pub(crate) fn create(_profile: Profile) -> Result<Self, StartError> {
        let system_error = || StartError::NoContext(std::io::Error::last_os_error().to_string());
        // SAFETY: the functions and structures are declared in winuser.h, wingdi.h and wglext.h as they are here; every pointer
        // given is to a local that outlives the call, and the handles are used only where they are not null.
        unsafe {
            let open = |name: &str| Library::new(name).map_err(|e| StartError::Library(e.to_string()));
            let (user, gdi, opengl) = (open("user32.dll")?, open("gdi32.dll")?, open("opengl32.dll")?);
            let register: unsafe extern "system" fn(*const WindowClass) -> u16 = function(&user, b"RegisterClassExW\0")?;
            let procedure: *const c_void = {
                let default: unsafe extern "system" fn(Handle, u32, usize, isize) -> isize = function(&user, b"DefWindowProcW\0")?;
                default as *const c_void
            };
            type CreateWindow =
                unsafe extern "system" fn(u32, *const u16, *const u16, u32, c_int, c_int, c_int, c_int, Handle, Handle, Handle, *const c_void) -> Handle;
            let create_window: CreateWindow = function(&user, b"CreateWindowExW\0")?;
            let get_dc: unsafe extern "system" fn(Handle) -> Handle = function(&user, b"GetDC\0")?;
            let choose: unsafe extern "system" fn(Handle, *const PixelFormat) -> c_int = function(&gdi, b"ChoosePixelFormat\0")?;
            let set_format: unsafe extern "system" fn(Handle, c_int, *const PixelFormat) -> c_int = function(&gdi, b"SetPixelFormat\0")?;
            let create: unsafe extern "system" fn(Handle) -> Handle = function(&opengl, b"wglCreateContext\0")?;
            let delete: unsafe extern "system" fn(Handle) -> c_int = function(&opengl, b"wglDeleteContext\0")?;
            let make_current: WglMakeCurrent = function(&opengl, b"wglMakeCurrent\0")?;
            let get_proc: WglGetProcAddress = function(&opengl, b"wglGetProcAddress\0")?;

            let name: Vec<u16> = "slicer_cli_base_window\0".encode_utf16().collect();
            let null = std::ptr::null_mut();
            let class = WindowClass {
                size: std::mem::size_of::<WindowClass>() as u32,
                style: CS_OWNDC,
                procedure,
                class_extra: 0,
                window_extra: 0,
                instance: null,
                icon: null,
                cursor: null,
                background: null,
                menu_name: std::ptr::null(),
                class_name: name.as_ptr(),
                small_icon: null,
            };
            if register(&class) == 0 {
                return Err(system_error());
            }
            let window = create_window(0, name.as_ptr(), name.as_ptr(), WS_OVERLAPPEDWINDOW, 0, 0, 640, 480, null, null, null, std::ptr::null());
            if window.is_null() {
                return Err(system_error());
            }
            let device = get_dc(window);
            let format = PixelFormat {
                size: std::mem::size_of::<PixelFormat>() as u16,
                version: 1,
                flags: PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER,
                color_bits: 24,
                alpha_bits: 8,
                depth_bits: 24,
                stencil_bits: 8,
                ..Default::default()
            };
            let chosen = choose(device, &format);
            if chosen == 0 || set_format(device, chosen, &format) == 0 {
                return Err(system_error());
            }
            // The function that makes a context of a version is given by a context of any version.
            let mut context = create(device);
            if context.is_null() || make_current(device, context) == 0 {
                return Err(system_error());
            }
            let with_attributes = get_proc(c"wglCreateContextAttribsARB".as_ptr());
            if usable(with_attributes) {
                let with_attributes: WglCreateContextAttribs = std::mem::transmute(with_attributes);
                let attributes =
                    [CONTEXT_MAJOR_VERSION, 3, CONTEXT_MINOR_VERSION, 3, CONTEXT_PROFILE_MASK, CONTEXT_COMPATIBILITY_PROFILE_BIT, 0];
                let of_version = with_attributes(device, null, attributes.as_ptr());
                if !of_version.is_null() {
                    make_current(null, null);
                    delete(context);
                    context = of_version;
                }
            }
            make_current(null, null);
            Ok(Self { device, context, make_current, get_proc, opengl, _user: user, _gdi: gdi })
        }
    }

    pub(crate) fn make_current(&self) -> bool {
        // SAFETY: the device and the context live as long as the process, and no other thread holds the context
        // (`crate::Current`).
        unsafe { (self.make_current)(self.device, self.context) != 0 }
    }

    pub(crate) fn release(&self) {
        // SAFETY: a null context ends the current one.
        unsafe { (self.make_current)(std::ptr::null_mut(), std::ptr::null_mut()) };
    }

    pub(crate) fn function(&self, name: &str) -> *const c_void {
        let Ok(name) = CString::new(name) else { return std::ptr::null() };
        // SAFETY: only the address is taken. The functions of OpenGL 1.1 are in the library itself.
        unsafe {
            let found = (self.get_proc)(name.as_ptr());
            if usable(found) {
                return found;
            }
            self.opengl.get::<*const c_void>(name.as_bytes_with_nul()).map_or(std::ptr::null(), |symbol| {
                symbol.try_as_raw_ptr().map_or(std::ptr::null(), |p| p.cast_const())
            })
        }
    }
}

/// Some drivers say "not there" with 1, 2, 3 or -1 (wglGetProcAddress).
fn usable(address: *const c_void) -> bool {
    !matches!(address as isize, -1..=3)
}
