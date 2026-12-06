//! CGAL/Origin.h (CGAL 5.4): `class Origin {}` and `const Origin ORIGIN` (Origin.h:25-33), with the
//! two operations libslic3r applies to it (TextureToColor/ColorUtils.cpp 320-331): `p - ORIGIN`
//! (Kernel/global_functions_3.h:1041-1046, `construct_vector_3(ORIGIN, p)`: Cartesian/
//! function_objects.h:3678-3682, the point's coordinates) and `ORIGIN + v`
//! (Kernel/global_functions_3.h:1007-1012, `construct_translated_point_3(ORIGIN, v)`: the vector's
//! coordinates).

use crate::exact_predicates_inexact_constructions_kernel::Point_3;

/// Origin.h:25-27, `class Origin {}`
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Origin;

/// Origin.h:33, `const Origin ORIGIN`
pub const ORIGIN: Origin = Origin;

/// `Epick::Vector_3`: three doubles.
pub type Vector_3 = [f64; 3];

impl Origin {
    /// `p - ORIGIN` (Kernel/global_functions_3.h:1041-1046)
    pub fn vector_to(&self, p: &Point_3) -> Vector_3 {
        [p[0], p[1], p[2]]
    }

    /// `ORIGIN + v` (Kernel/global_functions_3.h:1007-1012)
    pub fn translated(&self, v: &Vector_3) -> Point_3 {
        [v[0], v[1], v[2]]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn origin_operations_copy_the_coordinates() {
        let p = [1.5, -2.25, 3.0];
        assert_eq!(ORIGIN.vector_to(&p), p);
        assert_eq!(ORIGIN.translated(&p), p);
    }
}
