//! CGAL/point_generators_3.h (CGAL 5.4): `Random_points_on_sphere_3`, the random ray directions of
//! `Point_inside_vertical_ray_cast` (Side_of_triangle_mesh).
//!
//! FIDELITY-NOTE: clang folds the `std::cos(alpha)` and `std::sin(alpha)` of `generate_point` into
//! one `__sincos_stret` call on macOS arm64, whose results can differ by an ulp from separate
//! `cos` / `sin` calls. cgal-min has no unsafe code: the generator takes the sine-cosine function
//! ([`Random_points_on_sphere_3::new_with_sin_cos`]; libslic3r's `clipper::sin_cos` calls
//! `__sincos_stret`), and [`Random_points_on_sphere_3::new`] uses `f64::sin` / `f64::cos` (the test
//! counts the points where that differs).

use crate::random::Random;

/// `CGAL::Origin` and the `Point_3` the generator makes: three doubles
pub type Point_3 = [f64; 3];

/// point_generators_3.h:73-107 `class Random_points_on_sphere_3<P, Creator>`
pub struct Random_points_on_sphere_3<'a> {
    d_range: f64,
    rnd: &'a mut Random,
    d_item: Point_3,
    /// `(sin(a), cos(a))`
    sin_cos: fn(f64) -> (f64, f64),
}

fn separate_sin_cos(a: f64) -> (f64, f64) {
    (a.sin(), a.cos())
}

impl<'a> Random_points_on_sphere_3<'a> {
    /// point_generators_3.h:78-82 the constructor: the first point is made at once
    pub fn new(r: f64, rnd: &'a mut Random) -> Self {
        Self::new_with_sin_cos(r, rnd, separate_sin_cos)
    }

    /// the constructor with the sine-cosine function the pin's build calls (`__sincos_stret` on
    /// macOS arm64)
    pub fn new_with_sin_cos(r: f64, rnd: &'a mut Random, sin_cos: fn(f64) -> (f64, f64)) -> Self {
        let mut g = Random_points_on_sphere_3 { d_range: r, rnd, d_item: [0.0; 3], sin_cos };
        g.generate_point();
        g
    }

    /// point_generators_3.h:94-107 `generate_point()`
    fn generate_point(&mut self) {
        let alpha = self.rnd.get_double(0.0, 1.0) * 2.0 * std::f64::consts::PI;
        let z = 2.0f64.mul_add(self.rnd.get_double(0.0, 1.0), -1.0);
        let r = (-z).mul_add(z, 1.0).sqrt();
        let (sin_alpha, cos_alpha) = (self.sin_cos)(alpha);
        self.d_item = [self.d_range * r * cos_alpha, self.d_range * r * sin_alpha, self.d_range * z];
    }

    /// `*random_point++`: the current point, then the next one made
    pub fn next_point(&mut self) -> Point_3 {
        let p = self.d_item;
        self.generate_point();
        p
    }

    /// `operator*()`
    pub fn current(&self) -> Point_3 {
        self.d_item
    }
}
