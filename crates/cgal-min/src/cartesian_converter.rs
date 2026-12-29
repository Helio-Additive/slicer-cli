//! CGAL/Cartesian_converter.h (CGAL 5.4): `Cartesian_converter<K1, K2>`, the conversion of a kernel
//! object to another kernel coordinate by coordinate, as libslic3r instantiates it:
//! `Cartesian_converter<Epeck, Epick>` of a `Point_3` (MeshBoolean.cpp 188, `to_vec3f`; also the
//! corefinement's `Exact_to_double`, intersection_nodes.h 160), and VoronoiUtilsCgal.cpp 35-36's
//! `C2E` / `C2F` from `Simple_cartesian<double>` to the exact and interval kernels, which hold a
//! double exactly (the interval `[d, d]`, the exact `d`).

use crate::exact_predicates_exact_constructions_kernel::lazy_3::Point_3 as Epeck_point_3;
use crate::interval_nt::Interval_nt;
use crate::mpzf::Mpzf;

/// Cartesian_converter.h:85-410 `class Cartesian_converter<K1, K2>`
#[derive(Debug, Clone, Copy, Default)]
pub struct Cartesian_converter;

impl Cartesian_converter {
    /// Cartesian_converter.h:281-287 `operator()(const K1::Point_3& a)` with `K1 = Epeck`, `K2 =
    /// Epick`: `Point_3(c(a.x()), c(a.y()), c(a.z()))`, `c` = `NT_converter<Lazy_exact_nt<Gmpq>,
    /// double>` = `to_double` (Lazy_exact_nt.h 1081-1103), the arguments evaluated left to right
    /// (an `exact()` that converting x triggers refines the approximation y and z are read from)
    pub fn epeck_to_epick_point_3(&self, a: &Epeck_point_3) -> [f64; 3] {
        let x = a.to_double(0);
        let y = a.to_double(1);
        let z = a.to_double(2);
        [x, y, z]
    }

    /// `NT_converter<double, Interval_nt<false>>` of VoronoiUtilsCgal.cpp 36's `C2F`: the point
    /// interval
    pub fn double_to_interval(&self, d: f64) -> Interval_nt {
        Interval_nt::new(d)
    }

    /// `NT_converter<double, MP_Float>` of VoronoiUtilsCgal.cpp 35's `C2E`: the double exactly (the
    /// crate's exact number for that stage is [`Mpzf`])
    pub fn double_to_mp_float(&self, d: f64) -> Mpzf {
        Mpzf::from_f64(d)
    }
}
