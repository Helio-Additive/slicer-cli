//! Eigen/src/Geometry/Homogeneous.h: `transform * points.colwise().homogeneous()` for an Affine `Transform` and a
//! 3 x n matrix of points, as libslic3r writes it (Point.cpp 22 / 41, Polygon.cpp 402, BoundingBox.cpp 279,
//! Line.cpp 18). Transform.h's `transform_right_product_impl` for an Affine transform and a right side of HDim rows
//! assigns `T.affine() * other` to the top 3 x n block of the result, and Homogeneous.h's
//! `homogeneous_left_product_impl::evalTo` makes that the linear 3x3 block times the points (rows 0 and 1 of each
//! column one packet, `fma(m2, z, fma(m1, y, m0 * x))`; row 2 read alone, `m0 * x + (m1 * y + m2 * z)`), then adds the
//! translation column.
use crate::core::product_evaluators::{coeff_dot3, packet_dot3};
use crate::scalar::Scalar;

/// `t * points.colwise().homogeneous()`: `t` the 3x4 affine part (`t[row][column]`), each point a column.
pub fn transform_mul_colwise_homogeneous<S: Scalar>(t: &[[S; 4]; 3], points: &[[S; 3]]) -> Vec<[S; 3]> {
    points
        .iter()
        .map(|p| {
            [
                packet_dot3(t[0][0], t[0][1], t[0][2], p[0], p[1], p[2]) + t[0][3],
                packet_dot3(t[1][0], t[1][1], t[1][2], p[0], p[1], p[2]) + t[1][3],
                coeff_dot3(t[2][0], t[2][1], t[2][2], p[0], p[1], p[2]) + t[2][3],
            ]
        })
        .collect()
}
