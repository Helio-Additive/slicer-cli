//! slic3r/GUI/GLShader.cpp and GLShadersManager.cpp of each engine, for the one program the pictures are drawn with. The
//! other programs the managers load are the desktop's.

use std::ffi::CStr;
use std::path::Path;

use eigen_min::scalar::{M3, M4};
use gl_offscreen::{Current, Info, Mesh, Program};

/// `GLAttributeLocation::POSITION` and `NORMAL` of Snapmaker Orca, bound before the link.
const ATTRIBUTES: [(u32, &CStr); 2] = [(0, c"v_position"), (1, c"v_normal")];

/// `GLShaderProgram`
pub(super) struct GLShaderProgram(Program);

impl GLShaderProgram {
    /// `append_shader("thumbnail", ...)` of `GLShadersManager::init`, and `GLShaderProgram::init_from_files`: the shaders of
    /// the driver's version. `None` when a file is missing or the driver takes them not.
    pub(super) fn thumbnail(gl: &Current<'_>, info: &Info, shaders: &Path, binds_attributes: bool) -> Option<Self> {
        let folder = shaders.join(if info.number >= (3, 1) { "140" } else { "110" });
        let source = |name: &str| std::fs::read(folder.join(name)).ok().filter(|text| !text.is_empty());
        let attributes = if binds_attributes { &ATTRIBUTES[..] } else { &[] };
        gl.new_program(&source("thumbnail.vs")?, &source("thumbnail.fs")?, attributes).map(Self)
    }

    pub(super) fn start_using(&self, gl: &Current<'_>) {
        gl.use_program(Some(&self.0));
    }

    pub(super) fn set_bool(&self, gl: &Current<'_>, name: &CStr, value: bool) {
        gl.set_uniform_i32(&self.0, name, i32::from(value));
    }

    pub(super) fn set_float(&self, gl: &Current<'_>, name: &CStr, value: f32) {
        gl.set_uniform_f32(&self.0, name, value);
    }

    pub(super) fn set_color(&self, gl: &Current<'_>, name: &CStr, value: &[f32; 4]) {
        gl.set_uniform_vec4(&self.0, name, value);
    }

    /// `set_uniform(name, Matrix3d)`: as floats, by columns.
    pub(super) fn set_matrix3(&self, gl: &Current<'_>, name: &CStr, value: &M3) {
        gl.set_uniform_mat3(&self.0, name, &std::array::from_fn(|i| value[i % 3][i / 3] as f32));
    }

    /// `set_uniform(name, Transform3d)`: as floats, by columns.
    pub(super) fn set_matrix4(&self, gl: &Current<'_>, name: &CStr, value: &M4) {
        gl.set_uniform_mat4(&self.0, name, &std::array::from_fn(|i| value[i % 4][i / 4] as f32));
    }

    pub(super) fn draw(&self, gl: &Current<'_>, mesh: &Mesh) {
        gl.draw_mesh(&self.0, c"v_position", c"v_normal", mesh);
    }
}
