//! CGAL/Distance_2/Point_2_Line_2.h (CGAL 5.4) for Epick, with the line of two points
//! (constructions/kernel_ftC2.h `line_from_pointsC2`, reached through Cartesian/function_objects.h
//! `Construct_line_2`, 2733-2741). Double arithmetic; clang contracts a product into the add or
//! subtract of the same expression (`-px*a - py*b` is `fma(-px, a, -(py*b))`), never across the
//! calls of `CGAL_NTS square`.

use crate::exact_predicates_inexact_constructions_kernel::Point_2;

/// `Epick::Line_2`: `a*x + b*y + c = 0`
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Line_2 {
    pub a: f64,
    pub b: f64,
    pub c: f64,
}

/// constructions/kernel_ftC2.h, `line_from_pointsC2(px, py, qx, qy, a, b, c)`: the horizontal and
/// vertical lines get a special treatment.
pub fn line_from_points_c2(p: &Point_2, q: &Point_2) -> Line_2 {
    let (px, py, qx, qy) = (p.x, p.y, q.x, q.y);
    let (a, b, c);
    if py == qy {
        a = 0.0;
        if qx > px {
            b = 1.0;
            c = -py;
        } else if qx == px {
            b = 0.0;
            c = 0.0;
        } else {
            b = -1.0;
            c = py;
        }
    } else if qx == px {
        b = 0.0;
        if qy > py {
            a = -1.0;
            c = px;
        } else if qy == py {
            a = 0.0;
            c = 0.0;
        } else {
            a = 1.0;
            c = -px;
        }
    } else {
        a = py - qy;
        b = qx - px;
        c = (-px).mul_add(a, -(py * b));
    }
    Line_2 { a, b, c }
}

/// Distance_2/Point_2_Line_2.h, `squared_distance(pt, line, k, Cartesian_tag)`:
/// `n = a*x + b*y + c` (the first product fused), `d = square(a) + square(b)`, `square(n)/d`.
pub fn squared_distance(pt: &Point_2, line: &Line_2) -> f64 {
    let a = line.a;
    let b = line.b;
    let n = a.mul_add(pt.x, b * pt.y) + line.c;
    let d = a * a + b * b;
    (n * n) / d
}
