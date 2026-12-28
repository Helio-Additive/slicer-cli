//! src/plate_pictures: the pictures of a plate, drawn as each engine's command line draws them.
//!
//! The C++ holds a copy of each engine's renderer. The three are one program with small differences, so there is one here, and
//! [`Renderer`] says where they part. The shaders are the engine's own files.

mod camera;
mod gl_shader;
mod gl_volume;
mod thumbnail_render;

use std::path::Path;

use gl_offscreen::{Context, Current, FramebufferNames, Target, VertexArray};
use libslic3r::bounding_box::BoundingBoxf3;
use libslic3r::config::{ConfigBase, ConfigOptionPoints, ConfigOptionResolver, ConfigOptionStrings};
use libslic3r::gcode::thumbnail_data::{ThumbnailData, ThumbnailsList, Vec2ds};
use libslic3r::geometry::Vec3d;
use libslic3r::model::Model;
use libslic3r::print_config::config_def::DynamicPrintConfig;

use camera::ViewAngleType;
use gl_shader::GLShaderProgram;
use gl_volume::GLVolume;
use thumbnail_render::Picture;

/// `BuildVolume::SceneEpsilon`
const SCENE_EPSILON: f64 = 1e-4;

/// Red, green, blue and opacity.
type Color = [f32; 4];

/// Whose renderer draws.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Renderer {
    BambuStudio,
    OrcaSlicer,
    SnapmakerOrca,
}

impl Renderer {
    /// The one of the engine this run slices with.
    pub(crate) fn current() -> Self {
        let engine = crate::engine_choice::current();
        if engine.is_bambu() {
            Self::BambuStudio
        } else if engine.is_snapmaker() {
            Self::SnapmakerOrca
        } else {
            Self::OrcaSlicer
        }
    }

    /// `engine_draws_gcode_thumbnails`: only Bambu Studio's command line writes them (BambuStudio.cpp 7709-7745).
    pub(crate) fn draws_gcode_thumbnails(self) -> bool {
        self == Self::BambuStudio
    }
}

/// `PlatePictures`: the pictures of one plate. An empty one is not drawn.
#[derive(Debug, Default)]
pub(crate) struct PlatePictures {
    pub(crate) main: ThumbnailData,
    pub(crate) no_light: ThumbnailData,
    pub(crate) top: ThumbnailData,
    pub(crate) pick: ThumbnailData,
}

/// `PlateRequest`: which of a plate's pictures to draw.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct PlateRequest {
    pub(crate) plate_index: usize,
    pub(crate) main: bool,
    pub(crate) no_light: bool,
    /// `top_N.png` and `pick_N.png`, drawn together.
    pub(crate) top_pick: bool,
}

/// `Drawer`: the volumes of a model in the driver's memory, and what it draws them with. What it made in the context stays to
/// the end of the program, as the C++ leaves it.
pub(crate) struct Drawer {
    renderer: Renderer,
    context: &'static Context,
    shader: GLShaderProgram,
    vertex_array: Option<VertexArray>,
    /// `s_framebuffers_type`; `None` is `Unknown`.
    framebuffers: Option<FramebufferNames>,
    /// `thumbnail_fb` of Bambu Studio's `OpenGLManager`.
    kept_target: Option<Target>,
    volumes: Vec<GLVolume>,
    colors_out: Vec<Color>,
    plate_build_volumes: Vec<BoundingBoxf3>,
}

/// `BitmapCache::parse_color4` (slic3r/GUI/BitmapCache.cpp 569-583) as a colour to draw with; what is not a colour is black, but
/// for the parts read before the first wrong digit.
fn parse_color4(color: &str) -> Color {
    let mut rgba = [0u8, 0, 0, 255];
    let text = color.as_bytes();
    if matches!(text.len(), 7 | 9) && text[0] == b'#' {
        for (out, pair) in rgba.iter_mut().zip(text[1..].chunks_exact(2)) {
            let digit = |c: u8| char::from(c).to_digit(16);
            let (Some(high), Some(low)) = (digit(pair[0]), digit(pair[1])) else { break };
            *out = (high * 16 + low) as u8;
        }
    }
    rgba.map(|part| f32::from(part) / 255.0)
}

/// The colour of the filament of this index: the first one's for an index past the end, green without any.
fn filament_color(colors: Option<&[String]>, index: i32) -> Color {
    let of = |colors: &[String]| usize::try_from(index).ok().and_then(|index| colors.get(index)).or_else(|| colors.first()).map(|color| parse_color4(color));
    colors.map_or_else(|| parse_color4("#00FF00FF"), |colors| of(colors).unwrap_or_else(|| parse_color4("")))
}

/// `PartPlate::get_build_volume(false)` of a plate at `origin`.
fn plate_build_volume(renderer: Renderer, origin: (f64, f64), config: &DynamicPrintConfig) -> BoundingBoxf3 {
    let eps = SCENE_EPSILON;
    let area = config.option("printable_area").and_then(|option| option.as_any().downcast_ref::<ConfigOptionPoints>());
    let points: &[_] = area.map_or(&[], |area| &area.values);
    let height = config.option("printable_height").and_then(|option| option.get_float().ok()).unwrap_or(0.0);
    if renderer == Renderer::BambuStudio {
        // The width and the depth of the printable area, then its low corner.
        let (mut raw0, mut size) = ((0.0, 0.0), (0.0, 0.0));
        if let (Some(first), true) = (points.first(), points.len() >= 3) {
            let (mut lo, mut hi) = ((first.x, first.y), (first.x, first.y));
            for p in points {
                lo = (lo.0.min(p.x), lo.1.min(p.y));
                hi = (hi.0.max(p.x), hi.1.max(p.y));
            }
            raw0 = lo;
            size = (hi.0 - lo.0, hi.1 - lo.1);
        }
        let up = Vec3d::new(origin.0 + size.0 + eps + raw0.0, origin.1 + size.1 + eps + raw0.1, 0.0 + height + eps);
        let low = Vec3d::new(origin.0 - eps + raw0.0, origin.1 - eps + raw0.1, 0.0 - eps);
        return BoundingBoxf3::new_from_points(low, up);
    }
    // The box of the printable area moved to the plate's origin.
    let mut around = BoundingBoxf3::new();
    for p in points {
        around.merge_point(Vec3d::new(p.x + origin.0, p.y + origin.1, 0.0));
    }
    let up = Vec3d::new(around.max.x + eps, around.max.y + eps, around.max.z + (0.0 + height + eps));
    let low = Vec3d::new(around.min.x + -eps, around.min.y + -eps, around.min.z + (0.0 - eps));
    BoundingBoxf3::new_from_points(low, up)
}

impl Drawer {
    /// `Drawer::init`: the program, and one volume for each part and instance of `model` in the colour of its filament. The
    /// error is the reason.
    pub(crate) fn init(context: &'static Context, renderer: Renderer, model: &Model, config: &DynamicPrintConfig, plate_origins: &[(f64, f64)], shaders: &Path) -> Result<Self, String> {
        let gl = context.enter().ok_or("the OpenGL manager could not start (OpenGLManager::init_gl)")?;
        let info = context.info();
        let has = |name: &str| info.extensions.contains(name);
        let core30 = info.number >= (3, 0);
        // OpenGLManager::init_gl. Snapmaker Orca asks for the extension whatever the version is.
        let framebuffers = if (core30 && renderer != Renderer::SnapmakerOrca) || has("GL_ARB_framebuffer_object") {
            Some(FramebufferNames::Arb)
        } else {
            has("GL_EXT_framebuffer_object").then_some(FramebufferNames::Ext)
        };
        // Bambu Studio and Snapmaker Orca draw with a vertex array object from OpenGL 3.0 on; OrcaSlicer in a core profile,
        // which it takes a context for that has no GL_ARB_compatibility.
        let with_arrays = if renderer == Renderer::OrcaSlicer { !has("GL_ARB_compatibility") } else { core30 };
        let vertex_array = with_arrays.then(|| gl.new_vertex_array()).flatten();

        let binds_attributes = renderer == Renderer::SnapmakerOrca;
        let shader = GLShaderProgram::thumbnail(&gl, info, shaders, binds_attributes)
            .ok_or_else(|| format!("the \"thumbnail\" shader could not be loaded from {}", shaders.display()))?;

        let filament_colors = config.option("filament_colour").and_then(|option| option.as_any().downcast_ref::<ConfigOptionStrings>()).map(|list| &list.values[..]);
        let white = ["#FFFFFFFF".to_owned()];
        let mut drawer = Self {
            renderer,
            context,
            vertex_array,
            framebuffers,
            kept_target: None,
            volumes: gl_volume::load_volumes(&gl, renderer, model, filament_colors),
            colors_out: filament_colors.unwrap_or(&white).iter().map(|color| parse_color4(color)).collect(),
            plate_build_volumes: Vec::new(),
            shader,
        };
        drawer.set_plates(config, plate_origins);
        Ok(drawer)
    }

    /// `Drawer::set_plates`: the plates' places in the scene.
    pub(crate) fn set_plates(&mut self, config: &DynamicPrintConfig, plate_origins: &[(f64, f64)]) {
        let origins = if plate_origins.is_empty() { &[(0.0, 0.0)][..] } else { plate_origins };
        self.plate_build_volumes = origins.iter().map(|&origin| plate_build_volume(self.renderer, origin, config)).collect();
    }

    /// `Drawer::draw_plate`: 512 x 512 each, in the views of the engine's command line (BambuStudio.cpp 8312-8482, OrcaSlicer.cpp
    /// 7708-7889, Snapmaker_Orca.cpp 5612-5778).
    pub(crate) fn draw_plate(&mut self, request: &PlateRequest) -> PlatePictures {
        let mut out = PlatePictures::default();
        let context = self.context;
        let Some(gl) = context.enter() else { return out };
        gl.bind_vertex_array(self.vertex_array.as_ref());
        let iso = if self.renderer == Renderer::BambuStudio { ViewAngleType::Iso3 } else { ViewAngleType::Iso };
        let picture = |view, for_picking, ban_light| Picture { width: 512, height: 512, plate_index: request.plate_index, view, for_picking, ban_light };
        if request.main {
            out.main = self.render_thumbnail_framebuffer(&gl, picture(iso, false, false));
        }
        if request.no_light {
            out.no_light = self.render_thumbnail_framebuffer(&gl, picture(iso, false, true));
        }
        if request.top_pick {
            out.top = self.render_thumbnail_framebuffer(&gl, picture(ViewAngleType::TopPlate, false, false));
            // Snapmaker Orca's command line leaves the light on; its pick picture sets no uniform of it.
            let ban_light = self.renderer != Renderer::SnapmakerOrca;
            out.pick = self.render_thumbnail_framebuffer(&gl, picture(ViewAngleType::TopPlate, true, ban_light));
        }
        self.leave(&gl);
        out
    }

    /// The callback of `Drawer::gcode_thumbnails` (`cli_generate_thumbnails`, BambuStudio.cpp 7709-7726) for a plate.
    pub(crate) fn gcode_thumbnails(&mut self, sizes: &Vec2ds, plate_index: usize) -> ThumbnailsList {
        let mut thumbnails = ThumbnailsList::new();
        let context = self.context;
        let Some(gl) = context.enter() else { return thumbnails };
        gl.bind_vertex_array(self.vertex_array.as_ref());
        for size in sizes {
            // round to ints, `lrint`
            let (width, height) = (size.x.round_ties_even() as i64 as u32, size.y.round_ties_even() as i64 as u32);
            let picture = Picture { width, height, plate_index, view: ViewAngleType::Iso, for_picking: false, ban_light: false };
            let thumbnail_data = self.render_thumbnail_framebuffer(&gl, picture);
            if thumbnail_data.is_valid() {
                thumbnails.push(thumbnail_data);
            }
        }
        self.leave(&gl);
        thumbnails
    }

    fn leave(&self, gl: &Current<'_>) {
        gl.use_program(None);
        gl.bind_vertex_array(None);
    }
}
