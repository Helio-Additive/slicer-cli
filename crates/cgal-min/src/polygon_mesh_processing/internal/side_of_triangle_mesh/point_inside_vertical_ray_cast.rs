//! CGAL/Polygon_mesh_processing/internal/Side_of_triangle_mesh/Point_inside_vertical_ray_cast.h
//! (CGAL 5.4): the side of a closed triangle mesh a point lies on, by a vertical ray (then random
//! rays from `CGAL::Random(1340818006)` while the ray is degenerate).
//!
//! FIDELITY-NOTE: C++ walks an `AABB_tree` (`tree.traversal(ray, traits)`); here the triangles of
//! the range are walked in order, each through the same `intersection` of the traversal traits.
//! The tree only skips triangles whose box the ray misses, whose `intersection` changes nothing
//! (the vertical arm tests the triangle's box itself; a general ray cannot meet a triangle outside
//! its box), and a box test is monotone in the box, so the same triangles change the status. The
//! order can only decide which triangle stops the walk: a degenerate crossing (then more rays are
//! shot) or the point on a triangle (ON_BOUNDARY); a point on the surface is found on the boundary
//! by every non-degenerate ray, and the parity of a full walk does not depend on its order, so the
//! answer is the same.

use super::ray_3_triangle_3_traversal_traits::{Bbox_3, Exact_triangle, Ray_3_Triangle_3_traversal_traits, Tribool};
use crate::gmpq::Gmpq;
use crate::exact_predicates_inexact_constructions_kernel::Point_3;
use crate::point_generators_3::Random_points_on_sphere_3;
use crate::r#enum::Bounded_side;
use crate::random::Random;

/// Point_inside_vertical_ray_cast.h:65 `seed`
pub const SEED: u32 = 1340818006;

/// Point_inside_vertical_ray_cast.h:59-124 `class Point_inside_vertical_ray_cast<Kernel,
/// AABBTree>` over a triangle list with its box (`tree.bbox()`); `sin_cos` is the sine-cosine of
/// the random directions (point_generators_3's FIDELITY-NOTE)
pub struct Point_inside_vertical_ray_cast {
    pub sin_cos: fn(f64) -> (f64, f64),
}

impl Default for Point_inside_vertical_ray_cast {
    fn default() -> Self {
        Point_inside_vertical_ray_cast { sin_cos: |a| (a.sin(), a.cos()) }
    }
}

impl Point_inside_vertical_ray_cast {
    /// Point_inside_vertical_ray_cast.h:74-96 `operator()(point, tree, ray_functor, vector_functor)`
    pub fn call(&self, point: &Point_3, triangles: &[[Point_3; 3]], bbox: &Bbox_3) -> Bounded_side {
        // Ray(point, Vector(0, 0, +-1)): the second point is point + v
        let dz = if 2.0 * point[2] < bbox[5] + bbox[2] { -1.0 } else { 1.0 };
        let mut query = [*point, [point[0] + 0.0, point[1] + 0.0, point[2] + dz]];
        let mut res = Self::is_inside_ray_tree_traversal(&query, triangles, true);
        if res.is_none() {
            let mut rg = Random::new(SEED); // seed some value for make it easy to debug
            let mut random_point = Random_points_on_sphere_3::new_with_sin_cos(1.0, &mut rg, self.sin_cos);
            loop {
                //retry with a random ray
                let d = random_point.next_point(); // Vector(ORIGIN, *random_point++)
                query = [*point, [point[0] + d[0], point[1] + d[1], point[2] + d[2]]];
                res = Self::is_inside_ray_tree_traversal(&query, triangles, false);
                if res.is_some() {
                    break;
                }
            }
        }
        res.expect("an answer")
    }

    /// Point_inside_vertical_ray_cast.h:99-120 `is_inside_ray_tree_traversal<ray_is_vertical>(ray,
    /// tree)`
    fn is_inside_ray_tree_traversal(ray: &[Point_3; 2], triangles: &[[Point_3; 3]], ray_is_vertical: bool) -> Option<Bounded_side> {
        let mut status: (Tribool, usize) = (Tribool::Indeterminate, 0);
        {
            let mut traversal_traits = Ray_3_Triangle_3_traversal_traits::new(&mut status, ray_is_vertical);
            for t in triangles {
                if !traversal_traits.go_further() {
                    break;
                }
                traversal_traits.intersection(ray, t);
            }
        }
        match status.0 {
            Tribool::Indeterminate => None, // indeterminate
            Tribool::True => Some(if (status.1 & 1) == 1 { Bounded_side::ON_BOUNDED_SIDE } else { Bounded_side::ON_UNBOUNDED_SIDE }),
            Tribool::False => Some(Bounded_side::ON_BOUNDARY),
        }
    }
}

impl Point_inside_vertical_ray_cast {
    /// Point_inside_vertical_ray_cast.h:74-96 `operator()(point, tree, ray_functor, vector_functor)`
    /// over the exact kernel (Face_graph_output_builder's `Side_of_triangle_mesh<TriangleMesh,
    /// Exact_kernel, ..>`): the ray `Ray_3(point, vector)` has `point + vector` as its second
    /// point, exactly; the tree's box is that of the triangles' approximations
    pub fn call_exact(&self, point: &[Gmpq; 3], triangles: &[Exact_triangle], bbox: &Bbox_3) -> Bounded_side {
        // 2*point.z() < bbox.zmax()+bbox.zmin()
        let two_z = Gmpq::from_i32(2).mul(&point[2]);
        let dz = if Gmpq::compare(&two_z, &Gmpq::from_f64(bbox[5] + bbox[2])) == crate::r#enum::SMALLER { -1 } else { 1 };
        let mut query = [point.clone(), [point[0].clone(), point[1].clone(), point[2].add(&Gmpq::from_i32(dz))]];
        let mut res = Self::is_inside_ray_tree_traversal_exact(&query, triangles, true);
        if res.is_none() {
            let mut rg = Random::new(SEED); // seed some value for make it easy to debug
            let mut random_point = Random_points_on_sphere_3::new_with_sin_cos(1.0, &mut rg, self.sin_cos);
            loop {
                //retry with a random ray
                let d = random_point.next_point(); // Vector(ORIGIN, *random_point++)
                query = [point.clone(), [point[0].add(&Gmpq::from_f64(d[0])), point[1].add(&Gmpq::from_f64(d[1])), point[2].add(&Gmpq::from_f64(d[2]))]];
                res = Self::is_inside_ray_tree_traversal_exact(&query, triangles, false);
                if res.is_some() {
                    break;
                }
            }
        }
        res.expect("an answer")
    }

    /// Point_inside_vertical_ray_cast.h:99-120 `is_inside_ray_tree_traversal<ray_is_vertical>(ray,
    /// tree)` over the exact kernel
    fn is_inside_ray_tree_traversal_exact(ray: &[[Gmpq; 3]; 2], triangles: &[Exact_triangle], ray_is_vertical: bool) -> Option<Bounded_side> {
        let mut status: (Tribool, usize) = (Tribool::Indeterminate, 0);
        {
            let mut traversal_traits = Ray_3_Triangle_3_traversal_traits::new(&mut status, ray_is_vertical);
            for t in triangles {
                if !traversal_traits.go_further() {
                    break;
                }
                traversal_traits.intersection_exact(ray, t);
            }
        }
        match status.0 {
            Tribool::Indeterminate => None,
            Tribool::True => Some(if (status.1 & 1) == 1 { Bounded_side::ON_BOUNDED_SIDE } else { Bounded_side::ON_UNBOUNDED_SIDE }),
            Tribool::False => Some(Bounded_side::ON_BOUNDARY),
        }
    }
}
