//! Surface_sweep_2_algorithms.h (CGAL 5.4): `compute_intersection_points` over
//! `Arr_segment_traits_2<Epeck>` (the default traits of `Arr_segment_2<Kernel>`, 51-55), as
//! VoronoiUtilsCgal.cpp 175 calls it.

use crate::arr_segment_traits_2::{Arr_segment_traits_2, Curve_2, X_monotone_curve_2};
use crate::exact_predicates_exact_constructions_kernel::Point_2;
use crate::surface_sweep_2::do_interior_intersect_visitor::Do_interior_intersect_visitor;
use crate::surface_sweep_2::intersection_points_visitor::Intersection_points_visitor;
use crate::surface_sweep_2::Surface_sweep_2;

/// Surface_sweep_2_algorithms.h 110-126 / 130-139, `compute_intersection_points(begin, end, points,
/// report_endpoints, tr)`: every intersection point of the curves, in xy-lexicographic order;
/// with `report_endpoints` also the curves' endpoints.
pub fn compute_intersection_points(curves: &[Curve_2], report_endpoints: bool, points: &mut Vec<Point_2>) {
    let tr = Arr_segment_traits_2;
    // Perform the sweep and obtain the intersection points.
    let visitor = Intersection_points_visitor::new(report_endpoints);
    let mut surface_sweep = Surface_sweep_2::new(&tr, visitor);

    // Intersection_points_visitor.h 80-94, `sweep(begin, end)`, with Surface_sweep_2_utils.h 47-72
    // `make_x_monotone`: the x-monotone curves and the isolated points (none for segments).
    let mut curves_vec: Vec<X_monotone_curve_2> = Vec::with_capacity(curves.len());
    let points_vec: Vec<Point_2> = Vec::new();
    for cv in curves {
        tr.make_x_monotone_2(cv, &mut curves_vec);
    }
    surface_sweep.sweep(&curves_vec, &points_vec);

    points.append(&mut surface_sweep.visitor.out);
}

/// Surface_sweep_2_algorithms.h 190-214, `do_curves_intersect(begin, end, tr)`: whether two of the
/// curves meet in their interiors (`Do_interior_intersect_visitor`)
pub fn do_curves_intersect(curves: &[Curve_2]) -> bool {
    let tr = Arr_segment_traits_2;
    // Perform the sweep and obtain the subcurves.
    let visitor = Do_interior_intersect_visitor::new();
    let mut surface_sweep = Surface_sweep_2::new(&tr, visitor);

    // Do_interior_intersect_visitor.h 68-81, `sweep(begin, end)`: make_x_monotone, then the sweep.
    let mut curves_vec: Vec<X_monotone_curve_2> = Vec::with_capacity(curves.len());
    let points_vec: Vec<Point_2> = Vec::new();
    for cv in curves {
        tr.make_x_monotone_2(cv, &mut curves_vec);
    }
    surface_sweep.sweep(&curves_vec, &points_vec);
    surface_sweep.visitor.found_intersection()
}
