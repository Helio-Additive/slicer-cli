//! FillAdaptive's `build_octree` and the adaptive cubic `Filler::_fill_surface_single` (Fill/FillAdaptive.cpp at the
//! pin) against tests/data/fill_adaptive/vectors.txt, written by tests/data/fill_adaptive/gen.cpp: a mesh of two
//! stacked boxes in the octree's frame, the octree of an adaptive cubic (all triangles) and of a support cubic
//! (overhangs only) infill, and the polylines `Fill::fill_surface` (FillBase.cpp 99-113) returns for a square with a
//! hole at several heights. Every polyline must be equal, in order.

use libslic3r::fill::fill_adaptive::{build_octree, Filler};
use libslic3r::fill::FillParams;
use libslic3r::geometry::aabb_tree::{IndexedTriangleSet, Vec3};
use libslic3r::geometry::{ExPolygon, Point, Polygon, Polyline};

fn box_mesh(v: &mut Vec<Vec3>, t: &mut Vec<[usize; 3]>, lo: [f32; 3], hi: [f32; 3]) {
    let base = v.len();
    let (x0, y0, z0, x1, y1, z1) = (lo[0] as f64, lo[1] as f64, lo[2] as f64, hi[0] as f64, hi[1] as f64, hi[2] as f64);
    for p in [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]] {
        v.push(Vec3::new(p[0], p[1], p[2]));
    }
    for f in [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]] {
        t.push([base + f[0], base + f[1], base + f[2]]);
    }
}

fn hex(s: &str) -> f64 {
    hexf_parse(s)
}

// A `%a` double.
fn hexf_parse(s: &str) -> f64 {
    let (neg, s) = if let Some(r) = s.strip_prefix('-') { (true, r) } else { (false, s) };
    let s = s.strip_prefix("0x").expect("hex float");
    let (mant, exp) = s.split_once('p').expect("exponent");
    let exp: i32 = exp.parse().unwrap();
    let (int_part, frac_part) = mant.split_once('.').unwrap_or((mant, ""));
    let mut m: u64 = u64::from_str_radix(int_part, 16).unwrap();
    for c in frac_part.chars() {
        m = (m << 4) | c.to_digit(16).unwrap() as u64;
    }
    let v = (m as f64) * 2f64.powi(exp - 4 * frac_part.len() as i32);
    if neg {
        -v
    } else {
        v
    }
}

fn scaled(v: f64) -> i64 {
    (v / 0.00001) as i64
}

#[test]
fn fill_adaptive_matches_the_pin() {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/fill_adaptive/vectors.txt")).unwrap();
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    box_mesh(&mut vertices, &mut triangles, [0., 0., 0.], [20., 20., 10.]);
    box_mesh(&mut vertices, &mut triangles, [-5., -5., 10.], [25., 25., 20.]);
    let mesh = IndexedTriangleSet::new(vertices, triangles);
    let square = ExPolygon {
        contour: Polygon::from_points(vec![
            Point::new(scaled(-4.), scaled(-4.)),
            Point::new(scaled(24.), scaled(-4.)),
            Point::new(scaled(24.), scaled(24.)),
            Point::new(scaled(-4.), scaled(24.)),
        ]),
        holes: vec![Polygon::from_points(vec![
            Point::new(scaled(8.), scaled(8.)),
            Point::new(scaled(8.), scaled(12.)),
            Point::new(scaled(12.), scaled(12.)),
            Point::new(scaled(12.), scaled(8.)),
        ])],
    };
    let mut lines = text.lines().peekable();
    let (mut cases, mut equal) = (0usize, 0usize);
    let mut first_bad: Option<String> = None;
    while let Some(line) = lines.next() {
        let w: Vec<&str> = line.split_whitespace().collect();
        assert_eq!(w[0], "case");
        let name = w[1];
        let support = w[2] == "1";
        let line_spacing = hex(w[3]);
        let z = hex(w[4]);
        let spacing = hex(w[5]);
        let anchor = hex(w[6]);
        let anchor_max = hex(w[7]);
        let n: usize = w[8].parse().unwrap();
        let mut expected: Vec<Vec<(i64, i64)>> = Vec::new();
        for _ in 0..n {
            let p: Vec<i64> = lines.next().unwrap().split_whitespace().skip(2).map(|t| t.parse().unwrap()).collect();
            expected.push(p.chunks(2).map(|c| (c[0], c[1])).collect());
        }
        let octree = build_octree(&mesh, &[], line_spacing, support);
        let f = Filler { z, spacing, adapt_fill_octree: Some(&octree) };
        let mut params = FillParams::new();
        params.density = 0.15f32 as _;
        params.anchor_length = anchor as _;
        params.anchor_length_max = anchor_max as _;
        // FillBase.cpp 102: offset_ex(surface->expolygon, float(scale_(this->overlap - 0.5 * this->spacing)))
        let delta = ((-0.5f64).mul_add(spacing, 0.0) / 0.00001) as f32;
        let islands = libslic3r::clipper_utils::offset_ex_expolygon_clib(&square, delta as f64, libslic3r::clipper_utils::OffsetJoinType::Miter, 3.0);
        let mut out: Vec<Polyline> = Vec::new();
        for island in islands {
            f._fill_surface_single(&params, 1, &(0.0f32, Point::new(0, 0)), island, &mut out);
        }
        let actual: Vec<Vec<(i64, i64)>> = out.iter().map(|pl| pl.points.iter().map(|p| (p.x, p.y)).collect()).collect();
        cases += 1;
        if actual == expected {
            equal += 1;
        } else if first_bad.is_none() {
            first_bad = Some(format!("{name} z={z}: {} polylines vs {}; first {:?} vs {:?}", actual.len(), expected.len(), actual.first(), expected.first()));
        }
    }
    println!("fill_adaptive: {equal} of {cases} cases equal");
    assert_eq!(equal, cases, "{}", first_bad.unwrap_or_default());
}
