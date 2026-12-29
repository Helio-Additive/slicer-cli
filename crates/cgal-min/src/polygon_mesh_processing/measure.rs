//! CGAL/Polygon_mesh_processing/measure.h (CGAL 5.4): `PMP::face_area` (measure.h:462-496), which
//! TextureToColor/ColorUtils.cpp:1470 calls, with the kernel's `Compute_squared_area_3`. Moved here
//! in R1037 from libslic3r's `texture_to_color/color_utils.rs`, which re-exports it.

use crate::surface_mesh::{Point_3, SM_Face_index, Surface_mesh};

/// `Compute_squared_area_3` of the kernel: `squared_areaC3` of
/// CGAL/constructions/kernel_ftC3.h:388-408 (the pin's object code contracts each cross-product
/// coordinate into one fused multiply-add)
pub fn squared_area(p: &Point_3, q: &Point_3, r: &Point_3) -> f64 {
    // Compute vectors pq and pr, then the cross product,
    // then 1/4 of its squared length.
    let dqx = q[0] - p[0];
    let dqy = q[1] - p[1];
    let dqz = q[2] - p[2];
    let drx = r[0] - p[0];
    let dry = r[1] - p[1];
    let drz = r[2] - p[2];

    let vx = dqy.mul_add(drz, -(dqz * dry));
    let vy = dqz.mul_add(drx, -(dqx * drz));
    let vz = dqx.mul_add(dry, -(dqy * drx));

    let sx = vx * vx;
    let sy = vy * vy;
    let sz = vz * vz;
    (sx + sy + sz) / 4.0
}

/// `PMP::face_area(f, tmesh)` (CGAL/Polygon_mesh_processing/measure.h): the square root of the
/// squared area of `source(hd)`, `target(hd)`, `target(next(hd))`, `hd` the halfedge of the face
pub fn face_area(f: SM_Face_index, tmesh: &Surface_mesh) -> f64 {
    let hd = tmesh.halfedge_f(f);
    let nhd = tmesh.next(hd);
    squared_area(&tmesh.point(tmesh.source(hd)), &tmesh.point(tmesh.target(hd)), &tmesh.point(tmesh.target(nhd))).sqrt()
}
