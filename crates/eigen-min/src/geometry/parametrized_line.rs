//! Eigen/src/Geometry/ParametrizedLine.h: `ParametrizedLine<double, 3>` as Measure.cpp uses it: `Through(p0, p1)`
//! (`(p1 - p0).normalized()`), `projection`, `squaredDistance` / `distance`, `pointAt`, `intersectionParameter` and
//! `intersectionPoint` with a Hyperplane<double, 3>.
use crate::core::dot::{dot3, normalized3, squared_norm3};
use crate::geometry::hyperplane::Hyperplane3d;
use crate::scalar::V3;

/// `ParametrizedLine<double, 3>`: origin and (unit) direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParametrizedLine3d {
    /// `origin()`
    pub origin: V3,
    /// `direction()`
    pub direction: V3,
}

impl ParametrizedLine3d {
    /// `ParametrizedLine(origin, direction)`
    pub fn new(origin: &V3, direction: &V3) -> Self {
        Self { origin: *origin, direction: *direction }
    }

    /// `Through(p0, p1)`: `ParametrizedLine(p0, (p1 - p0).normalized())`.
    pub fn through(p0: &V3, p1: &V3) -> Self {
        let d = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        Self { origin: *p0, direction: normalized3(&d) }
    }

    /// `squaredDistance(p)`: `(diff - direction().dot(diff) * direction()).squaredNorm()` with `diff = p - origin()`.
    pub fn squared_distance(&self, p: &V3) -> f64 {
        let diff = [p[0] - self.origin[0], p[1] - self.origin[1], p[2] - self.origin[2]];
        let t = dot3(&self.direction, &diff);
        let v: V3 = std::array::from_fn(|k| diff[k] - t * self.direction[k]);
        squared_norm3(&v)
    }

    /// `distance(p)`: `sqrt(squaredDistance(p))`.
    pub fn distance(&self, p: &V3) -> f64 {
        self.squared_distance(p).sqrt()
    }

    /// `projection(p)`: `origin() + direction().dot(p - origin()) * direction()` (a product then a sum per coefficient:
    /// Eigen's expression templates are not fused).
    pub fn projection(&self, p: &V3) -> V3 {
        let diff = [p[0] - self.origin[0], p[1] - self.origin[1], p[2] - self.origin[2]];
        let t = dot3(&self.direction, &diff);
        std::array::from_fn(|k| self.origin[k] + t * self.direction[k])
    }

    /// `pointAt(t)`: `origin() + (direction() * t)`.
    pub fn point_at(&self, t: f64) -> V3 {
        std::array::from_fn(|k| self.origin[k] + self.direction[k] * t)
    }

    /// `intersectionParameter(hyperplane)`: `-(offset() + normal().dot(origin())) / normal().dot(direction())`.
    pub fn intersection_parameter(&self, plane: &Hyperplane3d) -> f64 {
        -(plane.offset + dot3(&plane.normal, &self.origin)) / dot3(&plane.normal, &self.direction)
    }

    /// `intersectionPoint(hyperplane)`: `pointAt(intersectionParameter(hyperplane))`.
    pub fn intersection_point(&self, plane: &Hyperplane3d) -> V3 {
        self.point_at(self.intersection_parameter(plane))
    }
}

/// `ParametrizedLine<float, 3>` (R1051; SLA/Hollowing.cpp 175 / 191 / 242): origin and direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParametrizedLine3f {
    /// `origin()`
    pub origin: [f32; 3],
    /// `direction()`
    pub direction: [f32; 3],
}

impl ParametrizedLine3f {
    /// `ParametrizedLine(origin, direction)`
    pub fn new(origin: &[f32; 3], direction: &[f32; 3]) -> Self {
        Self { origin: *origin, direction: *direction }
    }

    /// `squaredDistance(p)`: `(diff - direction().dot(diff) * direction()).squaredNorm()` with `diff = p - origin()`.
    pub fn squared_distance(&self, p: &[f32; 3]) -> f32 {
        use crate::core::dot::{dot3f, squared_norm3f};
        let diff = [p[0] - self.origin[0], p[1] - self.origin[1], p[2] - self.origin[2]];
        let t = dot3f(&self.direction, &diff);
        let v: [f32; 3] = std::array::from_fn(|k| diff[k] - t * self.direction[k]);
        squared_norm3f(&v)
    }

    /// `projection(p)`: `origin() + direction().dot(p - origin()) * direction()`.
    pub fn projection(&self, p: &[f32; 3]) -> [f32; 3] {
        let diff = [p[0] - self.origin[0], p[1] - self.origin[1], p[2] - self.origin[2]];
        let t = crate::core::dot::dot3f(&self.direction, &diff);
        std::array::from_fn(|k| self.origin[k] + t * self.direction[k])
    }

    /// `pointAt(t)`: `origin() + (direction() * t)`.
    pub fn point_at(&self, t: f32) -> [f32; 3] {
        std::array::from_fn(|k| self.origin[k] + self.direction[k] * t)
    }

    /// `intersectionParameter(hyperplane)`: `-(offset() + normal().dot(origin())) / normal().dot(direction())`.
    pub fn intersection_parameter(&self, plane: &crate::geometry::hyperplane::Hyperplane3f) -> f32 {
        use crate::core::dot::dot3f;
        -(plane.offset + dot3f(&plane.normal, &self.origin)) / dot3f(&plane.normal, &self.direction)
    }

    /// `intersectionPoint(hyperplane)`: `pointAt(intersectionParameter(hyperplane))`.
    pub fn intersection_point(&self, plane: &crate::geometry::hyperplane::Hyperplane3f) -> [f32; 3] {
        self.point_at(self.intersection_parameter(plane))
    }
}
