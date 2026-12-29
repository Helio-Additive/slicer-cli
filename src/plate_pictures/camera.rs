//! slic3r/GUI/Camera.cpp of each engine, as far as the plate pictures go (src/plate_pictures/<engine>/Camera.cpp): an
//! orthographic camera that looks at a plate from above or at an angle.

use eigen_min::core::cwise_nullary_op::{unit_x, unit_y, unit_z};
use eigen_min::core::dot::{dot3, norm3, normalized3};
use eigen_min::geometry::ortho_methods::cross3;
use eigen_min::geometry::quaternion::Quaterniond;
use eigen_min::geometry::transform::{identity4, translate};
use eigen_min::lu::inverse_size4::compute_inverse_size4;
use eigen_min::scalar::{M4, V3};
use libslic3r::bounding_box::BoundingBoxf3;
use libslic3r::geometry::geometry::deg2rad;

use super::Renderer;

const DEFAULT_DISTANCE: f64 = 1000.0;
const DEFAULT_ZOOM_TO_BOX_MARGIN_FACTOR: f64 = 1.025;
const FRUSTRUM_MIN_Z_RANGE: f64 = 50.0;
const FRUSTRUM_MIN_NEAR_Z: f64 = 100.0;
const FRUSTRUM_Z_MARGIN: f64 = 10.0;
const MAX_ZOOM: f64 = 250.0;
const EPSILON: f64 = 1e-4;

/// The views of `Camera::ViewAngleType` the command lines take.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum ViewAngleType {
    Iso,
    /// Of Bambu Studio only.
    Iso3,
    TopPlate,
}

pub(super) struct Camera {
    renderer: Renderer,
    target: V3,
    zoom: f64,
    /// Distance between camera position and camera target measured along the camera Z axis
    distance: f64,
    viewport: [u32; 2],
    view_matrix: M4,
    /// The rotation part of the view matrix.
    view_rotation: Quaterniond,
    projection_matrix: M4,
    scene_box: BoundingBoxf3,
}

fn each(f: impl Fn(usize) -> f64) -> V3 {
    [f(0), f(1), f(2)]
}

fn neg(v: &V3) -> V3 {
    each(|i| -v[i])
}

/// `v.isApprox(Vec3d::Zero())`: only zero is.
fn is_zero(v: &V3) -> bool {
    v.iter().all(|c| *c == 0.0)
}

impl Camera {
    /// `Camera()`, with the scene and the size of the picture (`set_scene_box`, `apply_viewport`).
    pub(super) fn new(renderer: Renderer, scene_box: BoundingBoxf3, width: u32, height: u32) -> Self {
        let mut camera = Self {
            renderer,
            target: [0.0; 3],
            zoom: 1.0,
            distance: DEFAULT_DISTANCE,
            viewport: [width, height],
            view_matrix: identity4(),
            view_rotation: Quaterniond::identity(),
            projection_matrix: identity4(),
            scene_box,
        };
        camera.set_default_orientation();
        camera
    }

    pub(super) fn view_matrix(&self) -> &M4 {
        &self.view_matrix
    }

    pub(super) fn projection_matrix(&self) -> &M4 {
        &self.projection_matrix
    }

    fn get_dir_right(&self) -> V3 {
        each(|c| self.view_matrix[0][c])
    }

    fn get_dir_up(&self) -> V3 {
        each(|c| self.view_matrix[1][c])
    }

    fn get_dir_forward(&self) -> V3 {
        each(|c| -self.view_matrix[2][c])
    }

    fn get_position(&self) -> V3 {
        let inverse = compute_inverse_size4(&self.view_matrix);
        each(|r| inverse[r][3])
    }

    fn set_target(&mut self, target: V3) {
        self.update_target();
        let displacement = each(|i| target[i] - self.target[i]);
        if !is_zero(&displacement) {
            self.target = target;
            translate(&mut self.view_matrix, &neg(&displacement));
        }
    }

    pub(super) fn set_zoom(&mut self, zoom: f64) {
        // Don't allow to zoom too far outside the scene.
        let zoom_min = 0.2 * self.calc_zoom_to_bounding_box_factor(&self.scene_box);
        let zoom = if zoom_min > 0.0 { zoom.max(zoom_min) } else { zoom };
        // Don't allow to zoom too close to the scene.
        self.zoom = zoom.min(MAX_ZOOM);
    }

    pub(super) fn select_view(&mut self, view: ViewAngleType) {
        match (view, self.renderer) {
            (ViewAngleType::Iso | ViewAngleType::Iso3, Renderer::BambuStudio) => self.set_iso_orientation(view),
            (ViewAngleType::Iso | ViewAngleType::Iso3, _) => self.set_default_orientation(),
            (ViewAngleType::TopPlate, _) => {
                let above = each(|i| self.target[i] + self.distance * unit_z()[i]);
                self.look_at(above, self.target, unit_y());
            }
        }
    }

    pub(super) fn apply_projection(&mut self, scene: &BoundingBoxf3) {
        let (near, far) = self.calc_tight_frustrum_zs_around(scene);
        let inv_zoom = 1.0 / self.zoom;
        let w = 0.5 * f64::from(self.viewport[0]) * inv_zoom;
        let h = 0.5 * f64::from(self.viewport[1]) * inv_zoom;
        self.projection_matrix = match self.renderer {
            Renderer::BambuStudio => [
                [2.0 / (w - (-w)), 0.0, 0.0, -(w + (-w)) / (w - (-w))],
                [0.0, 2.0 / (h - (-h)), 0.0, -(h + (-h)) / (h - (-h))],
                [0.0, 0.0, -2.0 / (far - near), -(far + near) / (far - near)],
                [0.0, 0.0, 0.0, 1.0],
            ],
            Renderer::OrcaSlicer | Renderer::SnapmakerOrca => {
                let (left, right, bottom, top) = (-w, w, -h, h);
                let (inv_dx, inv_dy, inv_dz) = (1.0 / (right - left), 1.0 / (top - bottom), 1.0 / (far - near));
                [
                    [2.0 * inv_dx, 0.0, 0.0, -(left + right) * inv_dx],
                    [0.0, 2.0 * inv_dy, 0.0, -(bottom + top) * inv_dy],
                    [0.0, 0.0, -2.0 * inv_dz, -(near + far) * inv_dz],
                    [0.0, 0.0, 0.0, 1.0],
                ]
            }
        };
    }

    pub(super) fn zoom_to_box(&mut self, around: &BoundingBoxf3) {
        // Calculate the zoom factor needed to adjust the view around the given box.
        let zoom = self.calc_zoom_to_bounding_box_factor(around);
        if zoom > 0.0 {
            self.zoom = zoom;
            // center view around box center
            let center = around.center();
            self.set_target([center.x, center.y, center.z]);
        }
    }

    fn calc_tight_frustrum_zs_around(&mut self, around: &BoundingBoxf3) -> (f64, f64) {
        // box in eye space
        let eye_box = around.transformed(&self.view_matrix);
        // apply margin
        let mut near_z = -eye_box.max.z - FRUSTRUM_Z_MARGIN;
        let mut far_z = -eye_box.min.z + FRUSTRUM_Z_MARGIN;
        // ensure min size
        if far_z - near_z < FRUSTRUM_MIN_Z_RANGE {
            let mid_z = 0.5 * (near_z + far_z);
            let half_size = 0.5 * FRUSTRUM_MIN_Z_RANGE;
            near_z = mid_z - half_size;
            far_z = mid_z + half_size;
        }
        if near_z < FRUSTRUM_MIN_NEAR_Z {
            let delta = FRUSTRUM_MIN_NEAR_Z - near_z;
            self.set_distance(self.distance + delta);
            near_z += delta;
            far_z += delta;
        }
        (near_z, far_z)
    }

    fn calc_zoom_to_bounding_box_factor(&self, around: &BoundingBoxf3) -> f64 {
        if around.max_size() == 0.0 {
            return -1.0;
        }
        // project the box vertices on a plane perpendicular to the camera forward axis
        // then calculates the vertices coordinate on this plane along the camera xy axes
        let (right, up, forward) = (self.get_dir_right(), self.get_dir_up(), self.get_dir_forward());
        let center = around.center();
        let (lo, hi) = (around.min, around.max);
        let vertices = [
            [lo.x, lo.y, lo.z],
            [hi.x, lo.y, lo.z],
            [hi.x, hi.y, lo.z],
            [lo.x, hi.y, lo.z],
            [lo.x, lo.y, hi.z],
            [hi.x, lo.y, hi.z],
            [hi.x, hi.y, hi.z],
            [lo.x, hi.y, hi.z],
        ];
        let (mut min_x, mut min_y, mut max_x, mut max_y) = (f64::MAX, f64::MAX, -f64::MAX, -f64::MAX);
        for v in vertices {
            // project vertex on the plane perpendicular to camera forward axis
            let pos = [v[0] - center.x, v[1] - center.y, v[2] - center.z];
            let along = dot3(&pos, &forward);
            let proj_on_plane = each(|i| pos[i] - along * forward[i]);
            // calculates vertex coordinate along camera xy axes
            let (x_on_plane, y_on_plane) = (dot3(&proj_on_plane, &right), dot3(&proj_on_plane, &up));
            min_x = min_x.min(x_on_plane);
            min_y = min_y.min(y_on_plane);
            max_x = max_x.max(x_on_plane);
            max_y = max_y.max(y_on_plane);
        }
        let (dx, dy) = (max_x - min_x, max_y - min_y);
        if dx <= 0.0 || dy <= 0.0 {
            return -1.0;
        }
        let (dx, dy) = (dx * DEFAULT_ZOOM_TO_BOX_MARGIN_FACTOR, dy * DEFAULT_ZOOM_TO_BOX_MARGIN_FACTOR);
        (f64::from(self.viewport[0]) / dx).min(f64::from(self.viewport[1]) / dy)
    }

    fn set_distance(&mut self, distance: f64) {
        if self.renderer != Renderer::BambuStudio && !(EPSILON..=1.0e6).contains(&distance) {
            return;
        }
        if self.distance != distance {
            let (by, forward) = (distance - self.distance, self.get_dir_forward());
            translate(&mut self.view_matrix, &each(|i| by * forward[i]));
            self.distance = distance;
            self.update_target();
        }
    }

    /// `update_zenit`, here and below, is left out: no picture reads the angle.
    pub(super) fn look_at(&mut self, position: V3, target: V3, up: V3) {
        let away = each(|i| position[i] - target[i]);
        let unit_z = normalized3(&away);
        let unit_x = normalized3(&cross3(&up, &unit_z));
        let unit_y = normalized3(&cross3(&unit_z, &unit_x));

        self.target = target;
        self.distance = norm3(&away);
        let new_position = each(|i| self.target[i] + self.distance * unit_z[i]);

        let row = |unit: &V3| [unit[0], unit[1], unit[2], -dot3(unit, &new_position)];
        self.view_matrix = [row(&unit_x), row(&unit_y), row(&unit_z), [0.0, 0.0, 0.0, 1.0]];

        // Initialize the rotation quaternion from the rotation submatrix of of m_view_matrix.
        self.view_rotation = Quaterniond::from_rotation_matrix(&[unit_x, unit_y, unit_z]);
        self.view_rotation.normalize();
    }

    fn set_default_orientation(&mut self) {
        if self.renderer == Renderer::BambuStudio {
            // select_view("topfront")
            let back = 0.707 * self.distance;
            let position = each(|i| self.target[i] - back * unit_y()[i] + back * unit_z()[i]);
            self.look_at(position, self.target, each(|i| unit_y()[i] + unit_z()[i]));
            return;
        }
        let (theta_rad, phi_rad) = (deg2rad(-45.0), deg2rad(45.0));
        let sin_theta = theta_rad.sin();
        let dir = [sin_theta * phi_rad.sin(), sin_theta * phi_rad.cos(), theta_rad.cos()];
        self.look_along(dir, theta_rad, phi_rad);
    }

    /// Of Bambu Studio.
    fn set_iso_orientation(&mut self, view: ViewAngleType) {
        let z = std::f64::consts::SQRT_2 / 2.0;
        let (dir, turned) = match view {
            ViewAngleType::Iso3 => ([0.5, -0.5, z], 315.0),
            _ => ([-0.5, -0.5, z], 45.0),
        };
        self.look_along(dir, deg2rad(-45.0), deg2rad(turned));
    }

    /// The end of both: the camera stands from its target towards `dir`.
    fn look_along(&mut self, dir: V3, about_x: f64, about_z: f64) {
        self.view_rotation = Quaterniond::from_angle_axis(about_x, &unit_x()).mul(&Quaterniond::from_angle_axis(about_z, &unit_z()));
        self.view_rotation.normalize();
        let camera_pos = each(|i| self.target[i] + self.distance * dir[i]);
        // m_view_matrix.fromPositionOrientationScale(m_view_rotation * (-camera_pos), m_view_rotation, Vec3d::Ones())
        let position = self.view_rotation.mul_vec(&neg(&camera_pos));
        let rotation = self.view_rotation.to_rotation_matrix();
        let row = |r: usize| [rotation[r][0], rotation[r][1], rotation[r][2], position[r]];
        self.view_matrix = [row(0), row(1), row(2), [0.0, 0.0, 0.0, 1.0]];
    }

    fn update_target(&mut self) {
        let (position, forward) = (self.get_position(), self.get_dir_forward());
        // Where it is the target already, nothing changes.
        self.target = each(|i| position[i] + self.distance * forward[i]);
    }
}
