//! slic3r/GUI/3DScene.cpp of each engine, as far as the plate pictures go (src/plate_pictures/<engine>/3DScene_volumes.cpp):
//! the parts of the model as the driver draws them, one `GLVolume` for each instance of each part.

use std::cell::OnceCell;
use std::collections::HashMap;
use std::rc::Rc;
use std::sync::Arc;

use eigen_min::core::product_evaluators::mat3_mul;
use eigen_min::geometry::transform::{linear, transform_mul};
use eigen_min::lu::determinant::determinant3;
use eigen_min::lu::partial_piv_lu::PartialPivLu;
use eigen_min::scalar::{M3, M4};
use gl_offscreen::{Current, Indices, Mesh};
use libslic3r::bounding_box::BoundingBoxf3;
use libslic3r::geometry::geometry::Transform3d;
use libslic3r::geometry::Vec3d;
use libslic3r::model::{Model, ModelMesh, ModelObject, ModelVolume};
use libslic3r::triangle_mesh::{face_normal_normalized, indexed_triangle_set};

use super::gl_shader::GLShaderProgram;
use super::{filament_color, Color, Renderer};

/// `FullyTransparentMaterialThreshold`, `FullTransparentModdifiedToFixAlpha` and `FULL_BLACK_THRESHOLD`.
const FULLY_TRANSPARENT_MATERIAL_THRESHOLD: f32 = 0.1;
const FULL_TRANSPARENT_MODIFIED_TO_FIX_ALPHA: f32 = 0.3;
const FULL_BLACK_THRESHOLD: f32 = 0.2;

/// `adjust_color_for_rendering`
pub(super) fn adjust_color_for_rendering(renderer: Renderer, color: &Color) -> Color {
    let [r, g, b, a] = *color;
    let black = r < FULL_BLACK_THRESHOLD && g < FULL_BLACK_THRESHOLD && b < FULL_BLACK_THRESHOLD;
    if renderer == Renderer::OrcaSlicer {
        // a clear color keeps its hue, at the least opacity that still shows it
        let alpha = a.max(FULLY_TRANSPARENT_MATERIAL_THRESHOLD);
        if black {
            let grey = 0.3f32.mul_add(1.0 - alpha, FULL_BLACK_THRESHOLD);
            return [grey, grey, grey, alpha];
        }
        return [r, g, b, alpha];
    }
    if a < FULLY_TRANSPARENT_MATERIAL_THRESHOLD {
        // completely transparent
        [1.0, 1.0, 1.0, FULL_TRANSPARENT_MODIFIED_TO_FIX_ALPHA]
    } else if black {
        [FULL_BLACK_THRESHOLD, FULL_BLACK_THRESHOLD, FULL_BLACK_THRESHOLD, a]
    } else {
        *color
    }
}

/// The opacity of the picture without light: the filament, counted down from 255.
pub(super) fn filament_alpha(index: i32) -> f32 {
    (255 - index) as f32 / 255.0
}

/// A mesh as it is handed to the driver: `GLIndexedVertexArray` of Bambu Studio, `GLModel` of the other two. Every corner of a
/// face is a vertex of its own with the normal of the face; an empty mesh has no `mesh`.
pub(super) struct GLModel {
    mesh: Option<Mesh>,
    bounding_box: BoundingBoxf3,
}

impl GLModel {
    /// `GLIndexedVertexArray::load_its_flat_shading` with `finalize_geometry`; `GLModel::init_from` with `send_to_gpu`.
    fn new(gl: &Current<'_>, renderer: Renderer, its: &indexed_triangle_set) -> Self {
        let mut vertices: Vec<f32> = Vec::with_capacity(3 * 6 * its.indices.len());
        let mut bounding_box = BoundingBoxf3::new();
        // Bambu Studio puts the normal before the position.
        let (position, normal) = if renderer == Renderer::BambuStudio { (3, 0) } else { (0, 3) };
        for face in &its.indices {
            let vertex = [its.vertices[face[0] as usize], its.vertices[face[1] as usize], its.vertices[face[2] as usize]];
            let n = face_normal_normalized(&vertex);
            for v in vertex {
                let (v, n) = ([v.x, v.y, v.z], [n.x, n.y, n.z]);
                let (first, second) = if position == 0 { (v, n) } else { (n, v) };
                vertices.extend(first);
                vertices.extend(second);
                bounding_box.merge_point(Vec3d::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2])));
            }
        }
        let count = vertices.len() / 6;
        // The other two store the indices as small as they fit.
        let mesh = if renderer != Renderer::BambuStudio && count <= 256 {
            let indices: Vec<u8> = (0..count).map(|i| i as u8).collect();
            gl.new_mesh(&vertices, position, normal, Indices::U8(&indices))
        } else if renderer != Renderer::BambuStudio && count <= 65536 {
            let indices: Vec<u16> = (0..count).map(|i| i as u16).collect();
            gl.new_mesh(&vertices, position, normal, Indices::U16(&indices))
        } else {
            let indices: Vec<u32> = (0..count as u32).collect();
            gl.new_mesh(&vertices, position, normal, Indices::U32(&indices))
        };
        Self { mesh, bounding_box }
    }
}

/// The painted colours of a part, which the pictures show in its place: its faces by the filament they are painted with, those
/// without one first.
struct Painted {
    facets: Vec<indexed_triangle_set>,
    /// Handed over when first drawn, as `simple_render` does (`mmuseg_ivas`, `mmuseg_models`).
    models: OnceCell<Vec<GLModel>>,
    /// `model_volume->extruder_id()`
    extruder_id: i32,
}

/// `GLVolume`
pub(super) struct GLVolume {
    model: Rc<GLModel>,
    painted: Option<Rc<Painted>>,
    convex_hull: Option<Arc<ModelMesh>>,
    world: Transform3d,
    left_handed: bool,
    /// The filament of a model part, 0 of another.
    pub(super) extruder_id: i32,
    /// `model_object_ID`, which the pick picture is painted with.
    pub(super) model_object_id: usize,
    pub(super) color: Color,
    is_modifier: bool,
    printable: bool,
}

fn matrix4(t: &Transform3d) -> M4 {
    std::array::from_fn(|r| std::array::from_fn(|c| t[(r, c)]))
}

/// `matrix.block(0, 0, 3, 3).inverse().transpose()`: the size of the block is known only at run time, which takes the inverse
/// by LU factors.
fn inverse_transpose(m: &M3) -> M3 {
    let columns: [f64; 9] = std::array::from_fn(|i| m[i % 3][i / 3]);
    let inverse = PartialPivLu::new(3, &columns).inverse();
    std::array::from_fn(|r| std::array::from_fn(|c| inverse[c + 3 * r]))
}

impl GLVolume {
    /// `GLVolume::world_matrix`; nothing is exploded into its parts, and there is no assembly view.
    pub(super) fn world_matrix(&self) -> M4 {
        matrix4(&self.world)
    }

    pub(super) fn transformed_bounding_box(&self) -> BoundingBoxf3 {
        self.model.bounding_box.transformed(&self.world_matrix())
    }

    fn transformed_convex_hull_bounding_box(&self) -> BoundingBoxf3 {
        match self.convex_hull.as_ref().filter(|hull| !hull.its.indices.is_empty() && !hull.its.vertices.is_empty()) {
            Some(hull) => hull.transformed_bounding_box(&self.world),
            None => self.transformed_bounding_box(),
        }
    }

    /// `is_volume_in_plate_boundingbox` and the test around it: a printable model part that stands on the plate as a whole.
    pub(super) fn is_visible(&self, plate: &BoundingBoxf3) -> bool {
        if self.is_modifier || !self.printable {
            return false;
        }
        let mut plate_bbox = plate.clone();
        plate_bbox.min.z = -1e10;
        let volume_bbox = self.transformed_convex_hull_bounding_box();
        plate_bbox.contains_bb(&volume_bbox) && volume_bbox.max.z > 0.0
    }

    /// The matrix the shader turns the normals with: Bambu Studio's of the view and the world in one, the others' of both by
    /// themselves.
    pub(super) fn normal_matrix(&self, renderer: Renderer, view: &M4) -> M3 {
        if renderer == Renderer::BambuStudio {
            return inverse_transpose(&linear(&transform_mul(view, &self.world_matrix())));
        }
        mat3_mul(&linear(view), &inverse_transpose(&linear(&self.world_matrix())))
    }

    /// `GLVolume::simple_render`. `color` is what the volume is drawn with; a painted one takes the colours of the filaments,
    /// but not in the pick picture (Snapmaker Orca never says that a picture is one).
    pub(super) fn simple_render(&self, gl: &Current<'_>, shader: &GLShaderProgram, renderer: Renderer, extruder_colors: &[Color], color: &Color, picking: bool, ban_light: bool) {
        if self.left_handed {
            gl.front_face_clockwise(true);
        }
        gl.cull_back_faces();

        let shows_paint = !picking || renderer == Renderer::SnapmakerOrca;
        match self.painted.as_ref().filter(|_| shows_paint) {
            Some(painted) => {
                let models = painted.models.get_or_init(|| painted.facets.iter().map(|its| GLModel::new(gl, renderer, its)).collect());
                for (idx, model) in models.iter().enumerate() {
                    let Some(mesh) = &model.mesh else { continue };
                    let count = extruder_colors.len() as i32;
                    let color_idx = match idx as i32 {
                        0 => match (renderer, painted.extruder_id) {
                            (Renderer::OrcaSlicer, id) => (id - 1).min(count - 1).max(0),
                            (_, id) if id <= 0 || id > count => 0,
                            (_, id) => id - 1,
                        },
                        idx if idx <= count => idx - 1,
                        _ => 0,
                    };
                    let mut new_color = adjust_color_for_rendering(renderer, &extruder_colors.get(color_idx as usize).copied().unwrap_or_default());
                    if ban_light {
                        new_color[3] = filament_alpha(color_idx);
                    }
                    shader.set_color(gl, c"uniform_color", &new_color);
                    shader.draw(gl, mesh);
                }
            }
            None => {
                shader.set_color(gl, c"uniform_color", color);
                if let Some(mesh) = &self.model.mesh {
                    shader.draw(gl, mesh);
                }
            }
        }

        if self.left_handed {
            gl.front_face_clockwise(false);
        }
    }
}

/// The `extruder` of a part's or an object's own settings.
fn extruder_of(option: Option<&dyn libslic3r::config::ConfigOption>) -> Option<i32> {
    option.map(|option| option.get_int().unwrap_or(0))
}

/// The volumes of a model, as `init_opengl_and_colors` (BambuStudio.cpp 6702-6755) loads and colours them, with
/// `GLVolumeCollection::load_object_volume`. `filament_colors` is the setting `filament_colour`, where there is one.
pub(super) fn load_volumes(gl: &Current<'_>, renderer: Renderer, model: &Model, filament_colors: Option<&[String]>) -> Vec<GLVolume> {
    let mut volumes = Vec::new();
    // The volumes of one mesh share what the driver holds of it.
    let mut meshes: HashMap<*const ModelMesh, Rc<GLModel>> = HashMap::new();
    for object in &model.objects {
        let object_extruder = extruder_of(object.config.option("extruder")).unwrap_or(1);
        for volume in &object.volumes {
            if object.instances.is_empty() {
                continue;
            }
            let color = filament_color(filament_colors, extruder_of(volume.config.option("extruder")).unwrap_or(object_extruder) - 1);
            let mesh = volume.mesh();
            let shared = meshes.entry(std::ptr::from_ref(mesh)).or_insert_with(|| Rc::new(GLModel::new(gl, renderer, &mesh.its)));
            let painted = painted_facets(object, volume).map(Rc::new);
            for instance in &object.instances {
                let world = libslic3r::geometry::geometry::eigen::transform_mul(&instance.matrix(), &volume.matrix());
                volumes.push(GLVolume {
                    model: Rc::clone(shared),
                    painted: painted.clone(),
                    convex_hull: volume.get_convex_hull_shared_ptr().filter(|_| volume.is_model_part()).cloned(),
                    left_handed: match renderer {
                        Renderer::BambuStudio => determinant3(&linear(&matrix4(&world))) < f64::from(1e-6f32),
                        _ => {
                            let (m1, m2) = (instance.get_mirror(), volume.get_mirror());
                            m1.x * m1.y * m1.z * m2.x * m2.y * m2.z < 0.0
                        }
                    },
                    world,
                    extruder_id: Some(volume.extruder_id(object)).filter(|&id| volume.is_model_part() && id != -1).unwrap_or(0),
                    model_object_id: if instance.loaded_id > 0 { instance.loaded_id } else { instance.id().id },
                    color,
                    is_modifier: !volume.is_model_part(),
                    printable: instance.printable,
                });
            }
        }
    }
    volumes
}

fn painted_facets(object: &ModelObject, volume: &ModelVolume) -> Option<Painted> {
    if volume.mmu_segmentation_facets.is_empty() {
        return None;
    }
    let mut facets = Vec::new();
    volume.mmu_segmentation_facets.get_facets_per_type(volume.mesh(), &mut facets);
    Some(Painted { facets, models: OnceCell::new(), extruder_id: volume.extruder_id(object) })
}
