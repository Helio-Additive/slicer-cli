//! Native parity of GCode/ConflictChecker (R1046): the pin's RasterizationImpl::line_rasterization /
//! point_map_grid_index / nearly_equal (ConflictChecker.cpp 13-88), ConflictChecker::line_intersect (289-316),
//! ConflictChecker::find_inter_of_lines (203-221) and LinesBucket / LinesBucketQueue (ConflictChecker.hpp 55-121,
//! ConflictChecker.cpp 93-142) against tests/data/conflict_checker/vectors.txt.gz, written by gen.cpp in that directory
//! (the pin's own functions; see its header for the build). Every result must be equal.

use libslic3r::extrusion_entity::{ExtrusionPath, ExtrusionRole};
use libslic3r::gcode::conflict_checker::rasterization_impl::{
    line_rasterization, nearly_equal, point_map_grid_index, raste_x_distance, raste_y_distance,
};
use libslic3r::gcode::conflict_checker::{
    ConflictChecker, ExtrusionLayer, ExtrusionLayers, ExtrusionLayersType, LineWithID, LineWithIDs, LinesBucketQueue,
};
use libslic3r::geometry::{Line, Point};
use std::io::Read;

const ROLES: [ExtrusionRole; 5] = [
    ExtrusionRole::Perimeter,
    ExtrusionRole::ExternalPerimeter,
    ExtrusionRole::SupportMaterial,
    ExtrusionRole::SupportMaterialInterface,
    ExtrusionRole::SupportTransition,
];

struct Tokens<'a> {
    it: std::str::SplitWhitespace<'a>,
}

impl<'a> Tokens<'a> {
    fn s(&mut self) -> &'a str {
        self.it.next().expect("token")
    }
    fn i(&mut self) -> i64 {
        self.s().parse().expect("integer")
    }
    fn f(&mut self) -> f32 {
        let t = self.s();
        hexf(t)
    }
    fn line(&mut self) -> Line {
        let (ax, ay, bx, by) = (self.i(), self.i(), self.i(), self.i());
        Line::new(Point::new(ax, ay), Point::new(bx, by))
    }
}

/// `%a` of a float printed through printf (a double): `0x1.99999ap-4`, `0x0p+0`, with a sign.
fn hexf(t: &str) -> f32 {
    let (neg, t) = match t.strip_prefix('-') {
        Some(r) => (true, r),
        None => (false, t),
    };
    let t = t.strip_prefix("0x").expect("hex float");
    let (mant, exp) = t.split_once('p').expect("exponent");
    let exp: i32 = exp.parse().expect("exponent");
    let (int_part, frac) = mant.split_once('.').unwrap_or((mant, ""));
    let mut v = u64::from_str_radix(int_part, 16).expect("mantissa") as f64;
    let mut scale = 1.0 / 16.0;
    for c in frac.chars() {
        v += c.to_digit(16).expect("digit") as f64 * scale;
        scale /= 16.0;
    }
    let v = v * 2f64.powi(exp);
    (if neg { -v } else { v }) as f32
}

fn id(n: i64) -> *const () {
    n as usize as *const ()
}

fn ids(res: Option<libslic3r::gcode::conflict_checker::ConflictComputeResult>) -> (i64, i64) {
    match res {
        Some(r) => (r.obj1 as usize as i64, r.obj2 as usize as i64),
        None => (-1, -1),
    }
}

#[test]
fn conflict_checker_matches_the_pin() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/conflict_checker/vectors.txt.gz");
    let file = std::fs::File::open(path).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    // ConflictChecker.cpp 16-17 `inline constexpr int64_t RasteXDistance = scale_(1);`: 1 / 0.00001 is
    // 99999.99999999999, truncated (the rasterizations below are the pin's on that grid).
    assert_eq!(raste_x_distance(), 99_999);
    assert_eq!(raste_y_distance(), 99_999);
    let (mut n_r, mut n_i, mut n_f, mut n_q, mut hits) = (0, 0, 0, 0, 0);
    for row in text.lines() {
        let mut t = Tokens { it: row.split_whitespace() };
        match t.s() {
            "R" => {
                let l = t.line();
                let n = t.i() as usize;
                let want: Vec<(i64, i64)> = (0..n).map(|_| (t.i(), t.i())).collect();
                let got = line_rasterization(&l, raste_x_distance(), raste_y_distance());
                assert_eq!(got, want, "line_rasterization {row}");
                let q = (t.i(), t.i());
                assert_eq!(point_map_grid_index(&l.a, 700000, 1300000), q, "point_map_grid_index {row}");
                assert_eq!(nearly_equal(&l.a, &l.b) as i64, t.i(), "nearly_equal {row}");
                n_r += 1;
            }
            "I" => {
                let l1 = t.line();
                let (id1, r1) = (t.i(), t.i() as usize);
                let l2 = t.line();
                let (id2, r2) = (t.i(), t.i() as usize);
                let want = (t.i(), t.i());
                let a = LineWithID::new(l1, id(id1), ROLES[r1]);
                let b = LineWithID::new(l2, id(id2), ROLES[r2]);
                let got = ids(ConflictChecker::line_intersect(&a, &b));
                assert_eq!(got, want, "line_intersect {row}");
                hits += (want.0 >= 0) as usize;
                n_i += 1;
            }
            "F" => {
                let n = t.i() as usize;
                let lines: LineWithIDs = (0..n)
                    .map(|_| {
                        let l = t.line();
                        let (i, r) = (t.i(), t.i() as usize);
                        LineWithID::new(l, id(i), ROLES[r])
                    })
                    .collect();
                let want = (t.i(), t.i());
                assert_eq!(ids(ConflictChecker::find_inter_of_lines(&lines)), want, "find_inter_of_lines {row}");
                n_f += 1;
            }
            "Q" => {
                let nb = t.i();
                let mut q = LinesBucketQueue::new();
                for _ in 0..nb {
                    assert_eq!(t.s(), "B");
                    let bid = t.i();
                    let nl = t.i();
                    let off = Point::new(t.i(), t.i());
                    let mut els = ExtrusionLayers { layers: Vec::new(), type_: ExtrusionLayersType::Perimeters };
                    for _ in 0..nl {
                        assert_eq!(t.s(), "L");
                        let mut el = ExtrusionLayer::default();
                        el.bottom_z = t.f();
                        let np = t.i();
                        for _ in 0..np {
                            assert_eq!(t.s(), "P");
                            let r = t.i() as usize;
                            let npts = t.i();
                            let mut path = ExtrusionPath::new(ROLES[r]);
                            path.mm3_per_mm = 0.1;
                            path.width = 0.4;
                            for _ in 0..npts {
                                path.polyline.points.push(Point::new(t.i(), t.i()));
                            }
                            el.paths.push(path);
                        }
                        els.layers.push(el);
                    }
                    q.emplace_back_bucket(els, id(bid), off);
                }
                assert_eq!(t.s(), "S");
                let mut steps = 0;
                while q.valid() {
                    let lines = q.get_cur_lines();
                    let z = q.get_curr_bottom_z();
                    assert_eq!(lines.len() as i64, t.i(), "getCurLines size {row}");
                    assert_eq!(z.to_bits(), t.f().to_bits(), "getCurrBottomZ {row}");
                    if !lines.is_empty() {
                        let (front, back) = (t.line(), t.line());
                        assert!(lines[0].line.a == front.a && lines[0].line.b == front.b, "front line {row}");
                        let last = lines.last().unwrap();
                        assert!(last.line.a == back.a && last.line.b == back.b, "back line {row}");
                        assert_eq!(last.id as usize as i64, t.i(), "back id {row}");
                    }
                    steps += 1;
                    if steps > 100 {
                        break;
                    }
                }
                assert_eq!(t.s(), "E", "queue length {row}");
                n_q += 1;
            }
            other => panic!("unknown row {other}"),
        }
    }
    assert_eq!((n_r, n_i, n_f, n_q), (1500, 4000, 600, 300));
    assert!(hits > 300, "too few intersections in the vectors: {hits}");
}
