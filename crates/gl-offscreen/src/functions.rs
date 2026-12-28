//! The functions of OpenGL the plate pictures call, and a safe interface to them. A wrong call to OpenGL sets an error and draws
//! nothing; what could read or write memory of ours (buffers, indices, the pixels read back) is checked here.

use std::ffi::{c_char, c_int, c_uint, c_void, CStr, CString};

use crate::{Info, Loader};

type Enum = c_uint;

const VENDOR_EXTENSIONS: Enum = 0x1F03;
const NUM_EXTENSIONS: Enum = 0x821D;
const RENDERER: Enum = 0x1F01;
const VERSION: Enum = 0x1F02;
const COLOR_BUFFER_BIT: c_uint = 0x4000;
const DEPTH_BUFFER_BIT: c_uint = 0x100;
const TRIANGLES: Enum = 0x4;
const FLOAT: Enum = 0x1406;
const UNSIGNED_BYTE: Enum = 0x1401;
const UNSIGNED_SHORT: Enum = 0x1403;
const UNSIGNED_INT: Enum = 0x1405;
const ARRAY_BUFFER: Enum = 0x8892;
const ELEMENT_ARRAY_BUFFER: Enum = 0x8893;
const STATIC_DRAW: Enum = 0x88E4;
const VERTEX_SHADER: Enum = 0x8B31;
const FRAGMENT_SHADER: Enum = 0x8B30;
const COMPILE_STATUS: Enum = 0x8B81;
const LINK_STATUS: Enum = 0x8B82;
const CW: Enum = 0x0900;
const CCW: Enum = 0x0901;
const BACK: Enum = 0x0405;
const TEXTURE_2D: Enum = 0x0DE1;
const TEXTURE_MAG_FILTER: Enum = 0x2800;
const TEXTURE_MIN_FILTER: Enum = 0x2801;
const LINEAR: c_int = 0x2601;
const RGBA: Enum = 0x1908;
const RGBA8: c_int = 0x8058;
const DEPTH_COMPONENT: Enum = 0x1902;
const DEPTH24_STENCIL8: Enum = 0x88F0;
const FRAMEBUFFER: Enum = 0x8D40;
const RENDERBUFFER: Enum = 0x8D41;
const COLOR_ATTACHMENT0: Enum = 0x8CE0;
const DEPTH_ATTACHMENT: Enum = 0x8D00;
const STENCIL_ATTACHMENT: Enum = 0x8D20;
const DEPTH_STENCIL_ATTACHMENT: Enum = 0x821A;
const FRAMEBUFFER_COMPLETE: Enum = 0x8CD5;

/// The functions of a struct, by the name OpenGL has for each; `None` when one is missing.
macro_rules! functions {
    ($(#[$meta:meta])* $table:ident { $($field:ident = $name:literal : fn($($arg:ty),*) $(-> $ret:ty)?;)* }) => {
        $(#[$meta])*
        struct $table { $($field: unsafe extern "system" fn($($arg),*) $(-> $ret)?,)* }
        impl $table {
            fn load(loader: Loader<'_>, suffix: &str) -> Option<Self> {
                Some(Self { $($field: {
                    let address = loader(&format!(concat!($name, "{}"), suffix));
                    if address.is_null() {
                        return None;
                    }
                    // SAFETY: OpenGL declares the function of this name with these arguments.
                    unsafe { std::mem::transmute::<*const c_void, unsafe extern "system" fn($($arg),*) $(-> $ret)?>(address) }
                },)* })
            }
        }
    };
}

functions! {
    /// OpenGL 1.0.
    Queries {
        get_string = "glGetString": fn(Enum) -> *const u8;
        get_integerv = "glGetIntegerv": fn(Enum, *mut c_int);
    }
}

functions! {
    /// OpenGL 2.0.
    Functions {
        viewport = "glViewport": fn(c_int, c_int, c_int, c_int);
        clear_color = "glClearColor": fn(f32, f32, f32, f32);
        clear = "glClear": fn(c_uint);
        enable = "glEnable": fn(Enum);
        disable = "glDisable": fn(Enum);
        front_face = "glFrontFace": fn(Enum);
        cull_face = "glCullFace": fn(Enum);
        gen_textures = "glGenTextures": fn(c_int, *mut c_uint);
        delete_textures = "glDeleteTextures": fn(c_int, *const c_uint);
        bind_texture = "glBindTexture": fn(Enum, c_uint);
        tex_image_2d = "glTexImage2D": fn(Enum, c_int, c_int, c_int, c_int, c_int, Enum, Enum, *const c_void);
        tex_parameteri = "glTexParameteri": fn(Enum, Enum, c_int);
        gen_buffers = "glGenBuffers": fn(c_int, *mut c_uint);
        delete_buffers = "glDeleteBuffers": fn(c_int, *const c_uint);
        bind_buffer = "glBindBuffer": fn(Enum, c_uint);
        buffer_data = "glBufferData": fn(Enum, isize, *const c_void, Enum);
        create_shader = "glCreateShader": fn(Enum) -> c_uint;
        shader_source = "glShaderSource": fn(c_uint, c_int, *const *const c_char, *const c_int);
        compile_shader = "glCompileShader": fn(c_uint);
        get_shaderiv = "glGetShaderiv": fn(c_uint, Enum, *mut c_int);
        delete_shader = "glDeleteShader": fn(c_uint);
        create_program = "glCreateProgram": fn() -> c_uint;
        attach_shader = "glAttachShader": fn(c_uint, c_uint);
        bind_attrib_location = "glBindAttribLocation": fn(c_uint, c_uint, *const c_char);
        link_program = "glLinkProgram": fn(c_uint);
        get_programiv = "glGetProgramiv": fn(c_uint, Enum, *mut c_int);
        delete_program = "glDeleteProgram": fn(c_uint);
        use_program = "glUseProgram": fn(c_uint);
        get_uniform_location = "glGetUniformLocation": fn(c_uint, *const c_char) -> c_int;
        uniform_1i = "glUniform1i": fn(c_int, c_int);
        uniform_1f = "glUniform1f": fn(c_int, f32);
        uniform_4fv = "glUniform4fv": fn(c_int, c_int, *const f32);
        uniform_matrix_3fv = "glUniformMatrix3fv": fn(c_int, c_int, u8, *const f32);
        uniform_matrix_4fv = "glUniformMatrix4fv": fn(c_int, c_int, u8, *const f32);
        get_attrib_location = "glGetAttribLocation": fn(c_uint, *const c_char) -> c_int;
        vertex_attrib_pointer = "glVertexAttribPointer": fn(c_uint, c_int, Enum, u8, c_int, *const c_void);
        enable_vertex_attrib_array = "glEnableVertexAttribArray": fn(c_uint);
        disable_vertex_attrib_array = "glDisableVertexAttribArray": fn(c_uint);
        draw_elements = "glDrawElements": fn(Enum, c_int, Enum, *const c_void);
        draw_buffers = "glDrawBuffers": fn(c_int, *const Enum);
        read_pixels = "glReadPixels": fn(c_int, c_int, c_int, c_int, Enum, Enum, *mut c_void);
    }
}

functions! {
    /// OpenGL 3.0 and `GL_ARB_framebuffer_object`, or `GL_EXT_framebuffer_object` with its suffix.
    Framebuffers {
        gen_framebuffers = "glGenFramebuffers": fn(c_int, *mut c_uint);
        delete_framebuffers = "glDeleteFramebuffers": fn(c_int, *const c_uint);
        bind_framebuffer = "glBindFramebuffer": fn(Enum, c_uint);
        framebuffer_texture_2d = "glFramebufferTexture2D": fn(Enum, Enum, Enum, c_uint, c_int);
        gen_renderbuffers = "glGenRenderbuffers": fn(c_int, *mut c_uint);
        delete_renderbuffers = "glDeleteRenderbuffers": fn(c_int, *const c_uint);
        bind_renderbuffer = "glBindRenderbuffer": fn(Enum, c_uint);
        renderbuffer_storage = "glRenderbufferStorage": fn(Enum, Enum, c_int, c_int);
        framebuffer_renderbuffer = "glFramebufferRenderbuffer": fn(Enum, Enum, Enum, c_uint);
        check_framebuffer_status = "glCheckFramebufferStatus": fn(Enum) -> Enum;
    }
}

functions! {
    /// OpenGL 3.0 and `GL_ARB_vertex_array_object`.
    VertexArrays {
        gen_vertex_arrays = "glGenVertexArrays": fn(c_int, *mut c_uint);
        bind_vertex_array = "glBindVertexArray": fn(c_uint);
    }
}

/// What the driver of the current context says of itself; `None` without the functions to ask.
pub(crate) fn info(loader: Loader<'_>) -> Option<Info> {
    let queries = Queries::load(loader, "")?;
    // SAFETY: the context is current; the driver gives null or a text that ends with 0 and stays.
    let text = |pointer: *const u8| (!pointer.is_null()).then(|| unsafe { CStr::from_ptr(pointer.cast()) }.to_string_lossy().into_owned());
    // SAFETY: the context is current.
    let string = |name| text(unsafe { (queries.get_string)(name) });
    let version = string(VERSION);
    let number = version.as_deref().map_or((0, 0), number);
    let mut extensions = std::collections::BTreeSet::new();
    let indexed = if number.0 >= 3 { loader("glGetStringi") } else { std::ptr::null() };
    if indexed.is_null() {
        extensions.extend(string(VENDOR_EXTENSIONS).unwrap_or_default().split_whitespace().map(str::to_owned));
    } else {
        let mut count = 0;
        // SAFETY: OpenGL 3.0 declares glGetStringi so; the context is current, and `count` outlives the call.
        unsafe {
            let get_stringi = std::mem::transmute::<*const c_void, unsafe extern "system" fn(Enum, c_uint) -> *const u8>(indexed);
            (queries.get_integerv)(NUM_EXTENSIONS, &mut count);
            extensions.extend((0..count.max(0) as c_uint).filter_map(|i| text(get_stringi(VENDOR_EXTENSIONS, i))));
        }
    }
    Some(Info { renderer: string(RENDERER), version, number, extensions })
}

/// `"4.1 Metal - 88"` is 4.1.
fn number(version: &str) -> (u32, u32) {
    let mut parts = version.split(|c: char| !c.is_ascii_digit()).filter(|part| !part.is_empty()).map(|part| part.parse().unwrap_or(0));
    (parts.next().unwrap_or(0), parts.next().unwrap_or(0))
}

/// What [`Gl::enable`] and [`Gl::disable`] switch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Capability {
    CullFace = 0x0B44,
    DepthTest = 0x0B71,
    Blend = 0x0BE2,
}

/// The names the framebuffer functions go by.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FramebufferNames {
    /// OpenGL 3.0 and `GL_ARB_framebuffer_object`: no suffix.
    Arb,
    /// `GL_EXT_framebuffer_object`.
    Ext,
}

/// The depth buffer of a [`Target`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DepthBuffer {
    /// `GL_DEPTH_COMPONENT`, the size the driver likes.
    Component,
    /// `GL_DEPTH24_STENCIL8`, attached as both; in one call where the version is 3.0 or more.
    Depth24Stencil8 { in_one_call: bool },
}

/// A framebuffer with an RGBA8 texture and a depth buffer.
#[derive(Debug)]
pub struct Target {
    names: FramebufferNames,
    framebuffer: c_uint,
    texture: c_uint,
    depth: c_uint,
    width: u32,
    height: u32,
    complete: bool,
}

impl Target {
    pub fn size(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    /// Whether the driver can draw into it.
    pub fn is_complete(&self) -> bool {
        self.complete
    }
}

/// A linked shader program.
#[derive(Debug)]
pub struct Program(c_uint);

/// A vertex array object.
#[derive(Debug)]
pub struct VertexArray(c_uint);

/// The indices of a mesh's triangles, in the size they are handed over in.
#[derive(Debug, Clone, Copy)]
pub enum Indices<'a> {
    U8(&'a [u8]),
    U16(&'a [u16]),
    U32(&'a [u32]),
}

/// A mesh in the driver's memory: six floats a vertex, a position and a normal.
#[derive(Debug)]
pub struct Mesh {
    vertices: c_uint,
    indices: c_uint,
    index_type: Enum,
    count: c_int,
    /// Where the position and the normal begin, in floats.
    position: usize,
    normal: usize,
}

/// The functions of a context, to be called while it is current ([`crate::Context::enter`]).
pub struct Gl {
    f: Functions,
    arb: Option<Framebuffers>,
    ext: Option<Framebuffers>,
    arrays: Option<VertexArrays>,
}

const FLOATS: usize = 6;

// SAFETY (all of the blocks below): a `Gl` is reached only through `crate::Current`, so its context is current on this thread;
// every pointer given is to memory that outlives the call and has the size OpenGL reads or writes, as said where it matters.
impl Gl {
    pub(crate) fn load(loader: Loader<'_>) -> Option<Self> {
        Some(Self {
            f: Functions::load(loader, "")?,
            arb: Framebuffers::load(loader, ""),
            ext: Framebuffers::load(loader, "EXT"),
            arrays: VertexArrays::load(loader, ""),
        })
    }

    fn framebuffers(&self, names: FramebufferNames) -> Option<&Framebuffers> {
        match names {
            FramebufferNames::Arb => self.arb.as_ref(),
            FramebufferNames::Ext => self.ext.as_ref(),
        }
    }

    pub fn viewport(&self, x: i32, y: i32, width: i32, height: i32) {
        unsafe { (self.f.viewport)(x, y, width, height) }
    }

    /// `glClearColor` and `glClear` of the colour and the depth.
    pub fn clear(&self, color: [f32; 4]) {
        let [r, g, b, a] = color;
        unsafe {
            (self.f.clear_color)(r, g, b, a);
            (self.f.clear)(COLOR_BUFFER_BIT | DEPTH_BUFFER_BIT);
        }
    }

    pub fn enable(&self, what: Capability) {
        unsafe { (self.f.enable)(what as Enum) }
    }

    pub fn disable(&self, what: Capability) {
        unsafe { (self.f.disable)(what as Enum) }
    }

    /// `glFrontFace`: whether the front of a triangle is the side its corners go round clockwise.
    pub fn front_face_clockwise(&self, clockwise: bool) {
        unsafe { (self.f.front_face)(if clockwise { CW } else { CCW }) }
    }

    /// `glCullFace(GL_BACK)`
    pub fn cull_back_faces(&self) {
        unsafe { (self.f.cull_face)(BACK) }
    }

    /// A program of a vertex and a fragment shader, with the places of the attributes named; `None` when one does not compile or
    /// they do not link.
    pub fn new_program(&self, vertex: &[u8], fragment: &[u8], attributes: &[(u32, &CStr)]) -> Option<Program> {
        let compile = |kind: Enum, source: &[u8]| -> Option<c_uint> {
            // A text up to its first 0, as glShaderSource reads one without a length.
            let source = CString::new(source.split(|&byte| byte == 0).next().unwrap_or_default()).ok()?;
            let mut good = 0;
            unsafe {
                let id = (self.f.create_shader)(kind);
                if id == 0 {
                    return None;
                }
                (self.f.shader_source)(id, 1, &source.as_ptr(), std::ptr::null());
                (self.f.compile_shader)(id);
                (self.f.get_shaderiv)(id, COMPILE_STATUS, &mut good);
                if good == 0 {
                    (self.f.delete_shader)(id);
                    return None;
                }
                Some(id)
            }
        };
        let vertex = compile(VERTEX_SHADER, vertex)?;
        let fragment = compile(FRAGMENT_SHADER, fragment);
        let mut good = 0;
        unsafe {
            let id = if fragment.is_some() { (self.f.create_program)() } else { 0 };
            if let (Some(fragment), true) = (fragment, id != 0) {
                (self.f.attach_shader)(id, vertex);
                (self.f.attach_shader)(id, fragment);
                for (location, name) in attributes {
                    (self.f.bind_attrib_location)(id, *location, name.as_ptr());
                }
                (self.f.link_program)(id);
                (self.f.get_programiv)(id, LINK_STATUS, &mut good);
            }
            (self.f.delete_shader)(vertex);
            if let Some(fragment) = fragment {
                (self.f.delete_shader)(fragment);
            }
            if good == 0 {
                if id != 0 {
                    (self.f.delete_program)(id);
                }
                return None;
            }
            Some(Program(id))
        }
    }

    pub fn use_program(&self, program: Option<&Program>) {
        unsafe { (self.f.use_program)(program.map_or(0, |program| program.0)) }
    }

    /// The place of a uniform; `None` where the program has none of that name, and setting it does nothing.
    fn uniform(&self, program: &Program, name: &CStr) -> Option<c_int> {
        let id = unsafe { (self.f.get_uniform_location)(program.0, name.as_ptr()) };
        (id >= 0).then_some(id)
    }

    /// The uniforms are those of the program in use ([`Gl::use_program`]).
    pub fn set_uniform_i32(&self, program: &Program, name: &CStr, value: i32) {
        if let Some(id) = self.uniform(program, name) {
            unsafe { (self.f.uniform_1i)(id, value) }
        }
    }

    pub fn set_uniform_f32(&self, program: &Program, name: &CStr, value: f32) {
        if let Some(id) = self.uniform(program, name) {
            unsafe { (self.f.uniform_1f)(id, value) }
        }
    }

    pub fn set_uniform_vec4(&self, program: &Program, name: &CStr, value: &[f32; 4]) {
        if let Some(id) = self.uniform(program, name) {
            unsafe { (self.f.uniform_4fv)(id, 1, value.as_ptr()) }
        }
    }

    /// The matrix by columns.
    pub fn set_uniform_mat3(&self, program: &Program, name: &CStr, value: &[f32; 9]) {
        if let Some(id) = self.uniform(program, name) {
            unsafe { (self.f.uniform_matrix_3fv)(id, 1, 0, value.as_ptr()) }
        }
    }

    /// The matrix by columns.
    pub fn set_uniform_mat4(&self, program: &Program, name: &CStr, value: &[f32; 16]) {
        if let Some(id) = self.uniform(program, name) {
            unsafe { (self.f.uniform_matrix_4fv)(id, 1, 0, value.as_ptr()) }
        }
    }

    /// `None` where the context has no vertex array objects.
    pub fn new_vertex_array(&self) -> Option<VertexArray> {
        let arrays = self.arrays.as_ref()?;
        let mut id = 0;
        unsafe { (arrays.gen_vertex_arrays)(1, &mut id) };
        (id != 0).then_some(VertexArray(id))
    }

    pub fn bind_vertex_array(&self, array: Option<&VertexArray>) {
        if let Some(arrays) = &self.arrays {
            unsafe { (arrays.bind_vertex_array)(array.map_or(0, |array| array.0)) }
        }
    }

    /// Hands a mesh over. `position` and `normal` say at which of a vertex's six floats each begins. `None` when an index points
    /// past the vertices, or there is nothing to draw.
    pub fn new_mesh(&self, vertices: &[f32], position: usize, normal: usize, indices: Indices<'_>) -> Option<Mesh> {
        let vertex_count = vertices.len() / FLOATS;
        let (largest, count, index_type, bytes, data): (usize, usize, Enum, usize, *const c_void) = match indices {
            Indices::U8(list) => {
                (list.iter().copied().max()?.into(), list.len(), UNSIGNED_BYTE, std::mem::size_of_val(list), list.as_ptr().cast())
            }
            Indices::U16(list) => {
                (list.iter().copied().max()?.into(), list.len(), UNSIGNED_SHORT, std::mem::size_of_val(list), list.as_ptr().cast())
            }
            Indices::U32(list) => {
                (list.iter().copied().max()? as usize, list.len(), UNSIGNED_INT, std::mem::size_of_val(list), list.as_ptr().cast())
            }
        };
        if largest >= vertex_count || position > FLOATS - 3 || normal > FLOATS - 3 {
            return None;
        }
        let count = c_int::try_from(count).ok()?;
        let mut ids = [0; 2];
        // A slice is never larger than isize::MAX bytes.
        unsafe {
            (self.f.gen_buffers)(2, ids.as_mut_ptr());
            (self.f.bind_buffer)(ARRAY_BUFFER, ids[0]);
            (self.f.buffer_data)(ARRAY_BUFFER, std::mem::size_of_val(vertices) as isize, vertices.as_ptr().cast(), STATIC_DRAW);
            (self.f.bind_buffer)(ARRAY_BUFFER, 0);
            (self.f.bind_buffer)(ELEMENT_ARRAY_BUFFER, ids[1]);
            (self.f.buffer_data)(ELEMENT_ARRAY_BUFFER, bytes as isize, data, STATIC_DRAW);
            (self.f.bind_buffer)(ELEMENT_ARRAY_BUFFER, 0);
        }
        Some(Mesh { vertices: ids[0], indices: ids[1], index_type, count, position, normal })
    }

    pub fn delete_mesh(&self, mesh: Mesh) {
        unsafe { (self.f.delete_buffers)(2, [mesh.vertices, mesh.indices].as_ptr()) }
    }

    /// Draws a mesh with the program in use; `position` and `normal` are the names of the program's attributes.
    pub fn draw_mesh(&self, program: &Program, position: &CStr, normal: &CStr, mesh: &Mesh) {
        let stride = (FLOATS * std::mem::size_of::<f32>()) as c_int;
        let attribute = |name: &CStr, offset: usize| {
            let id = c_uint::try_from(unsafe { (self.f.get_attrib_location)(program.0, name.as_ptr()) }).ok()?;
            // With a buffer bound the pointer is a distance into it.
            unsafe {
                (self.f.vertex_attrib_pointer)(id, 3, FLOAT, 0, stride, (offset * std::mem::size_of::<f32>()) as *const c_void);
                (self.f.enable_vertex_attrib_array)(id);
            }
            Some(id)
        };
        unsafe {
            (self.f.bind_buffer)(ARRAY_BUFFER, mesh.vertices);
            let position = attribute(position, mesh.position);
            let normal = attribute(normal, mesh.normal);
            (self.f.bind_buffer)(ELEMENT_ARRAY_BUFFER, mesh.indices);
            (self.f.draw_elements)(TRIANGLES, mesh.count, mesh.index_type, std::ptr::null());
            (self.f.bind_buffer)(ELEMENT_ARRAY_BUFFER, 0);
            for id in [normal, position].into_iter().flatten() {
                (self.f.disable_vertex_attrib_array)(id);
            }
            (self.f.bind_buffer)(ARRAY_BUFFER, 0);
        }
    }

    /// Makes a framebuffer and leaves it bound. `None` where the context has no framebuffers by these names.
    pub fn new_target(&self, names: FramebufferNames, width: u32, height: u32, depth: DepthBuffer) -> Option<Target> {
        let f = self.framebuffers(names)?;
        let (w, h) = (c_int::try_from(width).ok()?, c_int::try_from(height).ok()?);
        let mut target = Target { names, framebuffer: 0, texture: 0, depth: 0, width, height, complete: false };
        unsafe {
            (f.gen_framebuffers)(1, &mut target.framebuffer);
            (f.bind_framebuffer)(FRAMEBUFFER, target.framebuffer);

            (self.f.gen_textures)(1, &mut target.texture);
            (self.f.bind_texture)(TEXTURE_2D, target.texture);
            (self.f.tex_image_2d)(TEXTURE_2D, 0, RGBA8, w, h, 0, RGBA, UNSIGNED_BYTE, std::ptr::null());
            (self.f.tex_parameteri)(TEXTURE_2D, TEXTURE_MIN_FILTER, LINEAR);
            (self.f.tex_parameteri)(TEXTURE_2D, TEXTURE_MAG_FILTER, LINEAR);
            (f.framebuffer_texture_2d)(FRAMEBUFFER, COLOR_ATTACHMENT0, TEXTURE_2D, target.texture, 0);

            (f.gen_renderbuffers)(1, &mut target.depth);
            (f.bind_renderbuffer)(RENDERBUFFER, target.depth);
            let (format, attachments): (Enum, &[Enum]) = match depth {
                DepthBuffer::Component => (DEPTH_COMPONENT, &[DEPTH_ATTACHMENT]),
                DepthBuffer::Depth24Stencil8 { in_one_call: true } => (DEPTH24_STENCIL8, &[DEPTH_STENCIL_ATTACHMENT]),
                DepthBuffer::Depth24Stencil8 { in_one_call: false } => (DEPTH24_STENCIL8, &[DEPTH_ATTACHMENT, STENCIL_ATTACHMENT]),
            };
            (f.renderbuffer_storage)(RENDERBUFFER, format, w, h);
            for attachment in attachments {
                (f.framebuffer_renderbuffer)(FRAMEBUFFER, *attachment, RENDERBUFFER, target.depth);
            }
            (self.f.draw_buffers)(1, &COLOR_ATTACHMENT0);
            target.complete = (f.check_framebuffer_status)(FRAMEBUFFER) == FRAMEBUFFER_COMPLETE;
        }
        Some(target)
    }

    pub fn bind_target(&self, target: &Target) {
        if let Some(f) = self.framebuffers(target.names) {
            unsafe { (f.bind_framebuffer)(FRAMEBUFFER, target.framebuffer) }
        }
    }

    /// Binds the context's own framebuffer again.
    pub fn unbind_target(&self, names: FramebufferNames) {
        if let Some(f) = self.framebuffers(names) {
            unsafe { (f.bind_framebuffer)(FRAMEBUFFER, 0) }
        }
    }

    pub fn delete_target(&self, target: Target) {
        if let Some(f) = self.framebuffers(target.names) {
            unsafe {
                (f.delete_renderbuffers)(1, &target.depth);
                (self.f.delete_textures)(1, &target.texture);
                (f.delete_framebuffers)(1, &target.framebuffer);
            }
        }
    }

    /// The pixels of the bound target, from the bottom row up: `width * height` times red, green, blue and alpha.
    pub fn read_rgba(&self, target: &Target) -> Vec<u8> {
        let mut pixels = vec![0; target.width as usize * target.height as usize * 4];
        // Rows of four bytes a pixel have no padding under any pack alignment up to 4, the default.
        unsafe {
            (self.f.read_pixels)(0, 0, target.width as c_int, target.height as c_int, RGBA, UNSIGNED_BYTE, pixels.as_mut_ptr().cast());
        }
        pixels
    }
}
