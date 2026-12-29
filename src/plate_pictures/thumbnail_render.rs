//! slic3r/GUI/GLCanvas3D.cpp of each engine: the functions that draw a thumbnail into a framebuffer
//! (src/plate_pictures/<engine>/thumbnail_render.cpp).

use eigen_min::core::cwise_nullary_op::{unit_y, unit_z};
use eigen_min::geometry::transform::transform_mul;
use gl_offscreen::{Capability, Current, DepthBuffer, Target};
use libslic3r::bounding_box::BoundingBoxf3;
use libslic3r::gcode::thumbnail_data::ThumbnailData;

use super::camera::{Camera, ViewAngleType};
use super::gl_volume::{adjust_color_for_rendering, filament_alpha, GLVolume};
use super::{Drawer, Renderer, SCENE_EPSILON};

/// How a picture is drawn.
#[derive(Debug, Clone, Copy)]
pub(super) struct Picture {
    pub(super) width: u32,
    pub(super) height: u32,
    pub(super) plate_index: usize,
    pub(super) view: ViewAngleType,
    pub(super) for_picking: bool,
    pub(super) ban_light: bool,
}

impl Drawer {
    /// `render_thumbnail_framebuffer` (Bambu Studio's GLCanvas3D.cpp 7971-8067, OrcaSlicer's 7285-7396 and 7398-7505,
    /// Snapmaker Orca's 7757-7864 and 7866-7968) without the multisampling, which the command lines do not take. A driver
    /// whose framebuffer is not complete leaves the picture white.
    pub(super) fn render_thumbnail_framebuffer(&mut self, gl: &Current<'_>, picture: Picture) -> ThumbnailData {
        let mut thumbnail_data = ThumbnailData::new();
        let Some(names) = self.framebuffers else { return thumbnail_data };
        thumbnail_data.set(picture.width, picture.height);
        if !thumbnail_data.is_valid() {
            return thumbnail_data;
        }
        let new_target = |depth| gl.new_target(names, picture.width, picture.height, depth);
        if self.renderer == Renderer::BambuStudio {
            // OpenGLManager::_bind_frame_buffer keeps the framebuffer for the next picture of its size.
            if self.kept_target.as_ref().is_some_and(|target| target.size() != (picture.width, picture.height)) {
                if let Some(target) = self.kept_target.take() {
                    gl.delete_target(target);
                }
            }
            if self.kept_target.is_none() {
                self.kept_target = new_target(DepthBuffer::Depth24Stencil8 { in_one_call: self.context.info().number >= (3, 0) });
            }
            if let Some(target) = self.kept_target.as_ref().filter(|target| target.is_complete()) {
                gl.bind_target(target);
                self.render_thumbnail_internal(gl, picture, target, &mut thumbnail_data);
            }
            gl.unbind_target(names);
            return thumbnail_data;
        }
        if let Some(target) = new_target(DepthBuffer::Component) {
            if target.is_complete() {
                self.render_thumbnail_internal(gl, picture, &target, &mut thumbnail_data);
            }
            gl.unbind_target(names);
            gl.delete_target(target);
        }
        thumbnail_data
    }

    /// `_render_thumbnail_internal` (Bambu Studio's GLCanvas3D.cpp 12706-12929, OrcaSlicer's 7042-7283, Snapmaker Orca's
    /// 7512-7755), and the pixels read back.
    fn render_thumbnail_internal(&self, gl: &Current<'_>, picture: Picture, target: &Target, thumbnail_data: &mut ThumbnailData) {
        let (renderer, shader) = (self.renderer, &self.shader);
        let mut plate_build_volume = self.plate_build_volumes[picture.plate_index].clone();
        if renderer != Renderer::BambuStudio {
            for (lo, hi) in [
                (&mut plate_build_volume.min.x, &mut plate_build_volume.max.x),
                (&mut plate_build_volume.min.y, &mut plate_build_volume.max.y),
                (&mut plate_build_volume.min.z, &mut plate_build_volume.max.z),
            ] {
                *lo -= SCENE_EPSILON;
                *hi += SCENE_EPSILON;
            }
        }
        let visible_volumes: Vec<&GLVolume> = self.volumes.iter().filter(|volume| volume.is_visible(&plate_build_volume)).collect();

        let camera = look_at_plate(renderer, picture, &plate_build_volume, &visible_volumes, gl);

        gl.clear([0.0; 4]);
        gl.enable(Capability::DepthTest);
        if picture.ban_light {
            gl.disable(Capability::Blend);
        }
        let (view_matrix, projection_matrix) = (camera.view_matrix(), camera.projection_matrix());

        shader.start_using(gl);
        if renderer == Renderer::BambuStudio {
            shader.set_bool(gl, c"ban_light", picture.ban_light);
        }
        if picture.for_picking {
            gl.disable(Capability::Blend);
            // do not cull backfaces to show broken geometry, if any
            gl.disable(Capability::CullFace);
        } else {
            shader.set_float(gl, c"emission_factor", 0.1);
            if renderer != Renderer::BambuStudio {
                shader.set_bool(gl, c"ban_light", picture.ban_light);
            }
        }
        for volume in visible_volumes {
            let world_matrix = volume.world_matrix();
            let color = if picture.for_picking {
                // Object picking mode. Render the object with a color encoding the object index.
                let id = volume.model_object_id as u32;
                let part = |shift: u32| ((id >> shift) & 0xFF) as f32 * (1.0f32 / 255.0f32);
                [part(0), part(8), part(16), 255.0 * (1.0f32 / 255.0f32)]
            } else {
                let mut new_color = adjust_color_for_rendering(renderer, &volume.color);
                if picture.ban_light {
                    new_color[3] = filament_alpha(volume.extruder_id - 1);
                }
                new_color
            };
            shader.set_matrix4(gl, c"view_model_matrix", &transform_mul(view_matrix, &world_matrix));
            shader.set_matrix4(gl, c"projection_matrix", projection_matrix);
            // OrcaSlicer and Snapmaker Orca leave these two to the picture before where they draw the pick picture.
            if renderer == Renderer::BambuStudio || !picture.for_picking {
                let name = if renderer == Renderer::BambuStudio { c"normal_matrix" } else { c"view_normal_matrix" };
                shader.set_matrix3(gl, name, &volume.normal_matrix(renderer, view_matrix));
                shader.set_matrix4(gl, c"volume_world_matrix", &world_matrix);
            }
            // Bambu Studio's pick picture hands no ban_light on (12853); its painted volumes are not drawn by their paint there.
            let ban_light = picture.ban_light && !picture.for_picking;
            volume.simple_render(gl, shader, renderer, &self.colors_out, &color, picture.for_picking, ban_light);
        }
        if picture.for_picking {
            gl.enable(Capability::CullFace);
        }
        gl.disable(Capability::DepthTest);

        thumbnail_data.pixels = gl.read_rgba(target);
    }
}

/// The camera of `_render_thumbnail_internal`: from above on the plate as a whole, or at an angle on what stands on it.
fn look_at_plate(renderer: Renderer, picture: Picture, plate: &BoundingBoxf3, visible: &[&GLVolume], gl: &Current<'_>) -> Camera {
    let mut volumes_box = BoundingBoxf3::new();
    for volume in visible {
        volumes_box.merge_bb(&volume.transformed_bounding_box());
    }
    volumes_box.min.z = -SCENE_EPSILON;
    let (sides, height) = match renderer {
        Renderer::BambuStudio => (0.1f32, 0.2f32),
        Renderer::OrcaSlicer => (0.01, 0.02),
        Renderer::SnapmakerOrca => (0.01, 0.01),
    };
    let grow = |lo: &mut f64, hi: &mut f64, by: f32| {
        let (size, by) = (*hi - *lo, f64::from(by));
        *hi = size.mul_add(by, *hi);
        *lo = (-size).mul_add(by, *lo);
    };
    grow(&mut volumes_box.min.x, &mut volumes_box.max.x, sides);
    grow(&mut volumes_box.min.y, &mut volumes_box.max.y, sides);
    grow(&mut volumes_box.min.z, &mut volumes_box.max.z, height);

    let mut camera = Camera::new(renderer, plate.clone(), picture.width, picture.height);
    gl.viewport(0, 0, picture.width as i32, picture.height as i32);
    if picture.view == ViewAngleType::TopPlate {
        let center_x = ((plate.max.x + plate.min.x) / 2.0) as f32;
        let center_y = ((plate.max.y + plate.min.y) / 2.0) as f32;
        let distance_z = f64::from((plate.max.z - plate.min.z) as f32);
        let center = [f64::from(center_x), f64::from(center_y), 0.0];
        let scale_x = f64::from(picture.width) / (plate.max.x - plate.min.x);
        let scale_y = f64::from(picture.height) / (plate.max.y - plate.min.y);
        let above = std::array::from_fn(|i| center[i] + distance_z * unit_z()[i]);
        camera.look_at(above, center, unit_y());
        camera.set_zoom(if scale_x <= scale_y { scale_x } else { scale_y });
    } else {
        camera.select_view(picture.view);
        camera.zoom_to_box(&volumes_box);
    }
    camera.apply_projection(plate);
    camera
}
