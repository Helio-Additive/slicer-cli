//! CGAL/Intersections_3/internal/Bbox_3_Segment_3_do_intersect.h: `do_intersect_bbox_segment_aux`
//! in doubles without the static filters, the test `AABB_traits_SDF::Do_intersect` runs for a
//! segment or a ray and a node's box (Surface_mesh_segmentation/internal/AABB_traits.h 46-80).
//! It is not exact: the products of the comparisons are rounded.

use crate::surface_mesh::Point_3;

/// The box of the kernel: xmin, ymin, zmin, xmax, ymax, zmax
type Bbox_3 = [f64; 6];

/// Bbox_3_Segment_3_do_intersect.h 162-218 (x), 235-288 (y), 306-359 (z): one coordinate's part
/// of the parameter interval, `t1 = tmin / dmin` and `t2 = tmax / dmax`; `None` where the pin
/// returns false. Returns (dmin, tmin, tmax, dmax).
#[inline]
fn treat_coord(p: f64, q: f64, bmin: f64, bmax: f64, bounded_0: bool, bounded_1: bool) -> Option<(f64, f64, f64, f64)> {
    let (dmin, mut tmin, tmax, dmax);
    if q >= p {
        if bounded_0 && p > bmax {
            return None; // segment on the right of bbox
        }
        if bounded_1 && q < bmin {
            return None; // segment on the left of bbox
        }

        if bounded_1 && bmax > q {
            tmax = 1.0;
            dmax = 1.0;
        } else {
            tmax = bmax - p;
            dmax = q - p;
        }

        tmin = bmin - p;
        dmin = q - p;
    } else {
        if bounded_1 && q > bmax {
            return None; // segment on the right of bbox
        }
        if bounded_0 && p < bmin {
            return None; // segment on the left of bbox
        }

        if bounded_1 && bmin < q {
            tmax = 1.0;
            dmax = 1.0;
        } else {
            tmax = p - bmin;
            dmax = p - q;
        }

        tmin = p - bmax;
        dmin = p - q;
    }

    if bounded_0 {
        // (CGAL::max)(CFT(0), tmin): (0 < tmin) ? tmin : 0
        tmin = if 0.0 < tmin { tmin } else { 0.0 };
    }

    // If the query is vertical for this coordinate, then check its coordinate is in the slab.
    if p == q && !(bounded_0 && bounded_1) {
        // do not check for a segment
        if p > bmax || p < bmin {
            return None;
        }
    }
    Some((dmin, tmin, tmax, dmax))
}

/// Bbox_3_Segment_3_do_intersect.h 130-448, `do_intersect_bbox_segment_aux<double, double,
/// bounded_0, bounded_1, false>(px, py, pz, qx, qy, qz, bxmin, ..., bzmax)`: whether the line
/// through `p` and `q`, bounded at `p` with `bounded_0` and at `q` with `bounded_1`, meets the
/// box. Without the static filters `is_greater(a, b)` is `a > b` and is never uncertain.
pub fn do_intersect_bbox_segment_aux(p: &Point_3, q: &Point_3, bbox: &Bbox_3, bounded_0: bool, bounded_1: bool) -> bool {
    let (px, py, pz) = (p[0], p[1], p[2]);
    let (qx, qy, qz) = (q[0], q[1], q[2]);
    let (bxmin, bymin, bzmin, bxmax, bymax, bzmax) = (bbox[0], bbox[1], bbox[2], bbox[3], bbox[4], bbox[5]);
    if ((px >= bxmin) && (px <= bxmax) && (py >= bymin) && (py <= bymax) && (pz >= bzmin) && (pz <= bzmax))
        || ((qx >= bxmin) && (qx <= bxmax) && (qy >= bymin) && (qy <= bymax) && (qz >= bzmin) && (qz <= bzmax))
    {
        return true;
    }

    // treat x coord
    let Some((mut dmin, mut tmin, mut tmax, mut dmax)) = treat_coord(px, qx, bxmin, bxmax, bounded_0, bounded_1) else {
        return false;
    };
    // treat y coord
    let Some((dymin, tymin, tymax, dymax)) = treat_coord(py, qy, bymin, bymax, bounded_0, bounded_1) else {
        return false;
    };
    // treat z coord
    let Some((dzmin, tzmin, tzmax, dzmax)) = treat_coord(pz, qz, bzmin, bzmax, bounded_0, bounded_1) else {
        return false;
    };

    // If t1 > tymax/dymax || tymin/dymin > t2, return false.
    if py != qy && px != qx {
        // dmin > 0, dymax > 0, dmax > 0, dymin > 0
        let b1 = dymax * tmin > dmin * tymax;
        if b1 {
            return !b1;
        }

        let b2 = dmax * tymin > dymin * tmax;
        if b2 {
            return !b2;
        }
    }

    // If tymin/dymin > t1, set t1 = tymin/dymin.
    if (px == qx) || ((py != qy) && (dmin * tymin > dymin * tmin)) {
        tmin = tymin;
        dmin = dymin;
    }

    // If tymax/dymax < t2, set t2 = tymax/dymax.
    if (px == qx) || ((py != qy) && (dymax * tmax > dmax * tymax)) {
        tmax = tymax;
        dmax = dymax;
    }

    // If t1 > tzmax || tzmin > t2, return false.
    if (px != qx || py != qy) && (pz != qz) {
        // dmin > 0, dmax > 0, dzmax > 0, dzmin > 0
        let b1 = dzmax * tmin > dmin * tzmax;
        if b1 {
            return !b1;
        }

        let b2 = dmax * tzmin > dzmin * tmax;
        if b2 {
            return !b2;
        }
    }

    true
}
