//! Emboss.cpp's helpers of its anonymous namespaces against the pin (vectors from
//! `tests/data/emboss_helpers/gen.cpp`, which compiles the pin's Emboss.cpp into itself):
//! `remove_bad` (Polygons and ExPolygons), `collect_duplicit_indices`, `get_points`,
//! `get_holes_with_points`, `fill_trouble_holes`, `add_quad`, `polygons2model_unique`,
//! `polygons2model_duplicit` (with `ProjectZ`), and `point_in_distance` /
//! `point_in_reverse_distance` (which run the six-argument `point_in_distance`). Each line of the
//! vectors is rebuilt from its inputs and the Rust results and compared whole.

use std::fmt::Write as _;
use std::io::Read;

use libslic3r::emboss::{
    add_quad, by_distance, collect_duplicit_indices, fill_trouble_holes, for_expolygons, get_holes_with_points, get_points, point_in_reverse_distance, polygons2model_duplicit,
    polygons2model_unique, remove_bad, PolygonPoint, ProjectZ,
};
use libslic3r::geometry::{ExPolygon, ExPolygons, Point, Polygon, Polygons};
use libslic3r::triangle_mesh::indexed_triangle_set;

struct Tok<'a>(std::str::SplitWhitespace<'a>);
impl<'a> Tok<'a> {
    fn s(&mut self) -> &'a str {
        self.0.next().expect("token")
    }
    fn i(&mut self) -> i64 {
        self.s().parse().expect("integer")
    }
    fn u(&mut self) -> usize {
        self.s().parse().expect("unsigned")
    }
    fn point(&mut self) -> Point {
        Point::new(self.i(), self.i())
    }
    fn points(&mut self) -> Vec<Point> {
        let n = self.u();
        (0..n).map(|_| self.point()).collect()
    }
    fn polygon(&mut self) -> Polygon {
        Polygon::from_points(self.points())
    }
    fn polygons(&mut self) -> Polygons {
        let n = self.u();
        (0..n).map(|_| self.polygon()).collect()
    }
    fn expolygons(&mut self) -> ExPolygons {
        let n = self.u();
        (0..n)
            .map(|_| {
                let mut e = ExPolygon::new(self.polygon());
                e.holes = self.polygons();
                e
            })
            .collect()
    }
    fn skip_points(&mut self) {
        self.points();
    }
    fn skip_polygons(&mut self) {
        self.polygons();
    }
    fn skip_expolygons(&mut self) {
        self.expolygons();
    }
    fn skip_its(&mut self) {
        let nv = self.u();
        for _ in 0..3 * nv {
            self.s();
        }
        let ni = self.u();
        for _ in 0..3 * ni {
            self.s();
        }
    }
}

#[derive(Default)]
struct Out(String);
impl Out {
    fn t(&mut self, s: &str) {
        self.0.push_str(s);
    }
    fn i(&mut self, v: i64) {
        write!(self.0, " {}", v).unwrap();
    }
    fn point(&mut self, p: &Point) {
        self.i(p.x);
        self.i(p.y);
    }
    fn points(&mut self, ps: &[Point]) {
        self.i(ps.len() as i64);
        for p in ps {
            self.point(p);
        }
    }
    fn polygon(&mut self, p: &Polygon) {
        self.points(p.points());
    }
    fn polygons(&mut self, ps: &[Polygon]) {
        self.i(ps.len() as i64);
        for p in ps {
            self.polygon(p);
        }
    }
    fn expolygons(&mut self, es: &[ExPolygon]) {
        self.i(es.len() as i64);
        for e in es {
            self.polygon(&e.contour);
            self.polygons(&e.holes);
        }
    }
    fn its(&mut self, its: &indexed_triangle_set) {
        self.i(its.vertices.len() as i64);
        for v in &its.vertices {
            write!(self.0, " {:08x} {:08x} {:08x}", v.x.to_bits(), v.y.to_bits(), v.z.to_bits()).unwrap();
        }
        self.i(its.indices.len() as i64);
        for t in &its.indices {
            self.i(t.x as i64);
            self.i(t.y as i64);
            self.i(t.z as i64);
        }
    }
}

/// `to_points(const ExPolygons&)` (ExPolygon.hpp 201-210): per expolygon its contour's points, then
/// its holes' points
fn to_points(shape: &[ExPolygon]) -> Vec<Point> {
    let mut pts = Vec::new();
    for e in shape {
        pts.extend_from_slice(e.contour.points());
        for h in &e.holes {
            pts.extend_from_slice(h.points());
        }
    }
    pts
}

#[test]
fn emboss_helpers_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/emboss_helpers/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut counts = [0usize; 5];
    let (mut fills, mut uniques, mut duplicits_cases, mut moved) = (0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = Tok(line.split_whitespace());
        let tag = t.s();
        let mut o = Out::default();
        o.t(tag);
        match tag {
            "BAD" => {
                let bad = t.polygons();
                o.polygons(&bad);
                assert_eq!(t.s(), "->");
                o.t(" ->");
                let mut b = bad.clone();
                remove_bad(&mut b);
                o.polygons(&b);
                t.skip_polygons();
                let ebad = t.expolygons();
                o.expolygons(&ebad);
                let mut eb = ebad.clone();
                for_expolygons::remove_bad(&mut eb);
                o.expolygons(&eb);
                counts[0] += 1;
            }
            "DUP" => {
                let raw = t.expolygons();
                o.expolygons(&raw);
                assert_eq!(t.s(), "->");
                let d = collect_duplicit_indices(&raw);
                o.t(" ->");
                o.i(d.len() as i64);
                for x in &d {
                    o.point(&x.point);
                    o.i(x.indices.len() as i64);
                    for &i in &x.indices {
                        o.i(i as i64);
                    }
                }
                let dp = get_points(&d);
                o.points(&dp);
                // skip the C++ outputs to reach the next inputs
                let nd = t.u();
                for _ in 0..nd {
                    t.point();
                    let k = t.u();
                    for _ in 0..k {
                        t.s();
                    }
                }
                t.skip_points();
                let holes = t.polygons();
                let pts = t.points();
                o.polygons(&holes);
                o.points(&pts);
                o.polygons(&get_holes_with_points(&holes, &pts));
                t.skip_polygons();
                let dups = t.points();
                let inter = t.points();
                let mut shape = raw.clone();
                let r = fill_trouble_holes(&holes, &dups, &inter, &mut shape);
                o.points(&dups);
                o.points(&inter);
                o.i(r as i64);
                o.expolygons(&shape);
                if r {
                    fills += 1;
                }
                counts[1] += 1;
            }
            "QUAD" => {
                let nq = t.i();
                o.i(nq);
                let mut its = indexed_triangle_set::default();
                for _ in 0..nq {
                    let (i1, i2, cp) = (t.i() as u32, t.i() as u32, t.i() as u32);
                    o.i(i1 as i64);
                    o.i(i2 as i64);
                    o.i(cp as i64);
                    add_quad(i1, i2, &mut its, cp);
                }
                o.t(" ->");
                o.its(&its);
                counts[2] += 1;
            }
            "MODEL" => {
                let depth_s = t.s();
                let depth = parse_hexfloat(depth_s);
                o.t(" ");
                o.t(depth_s);
                let shape = t.expolygons();
                o.expolygons(&shape);
                assert_eq!(t.s(), "->");
                o.t(" ->");
                let duplicits = t.points();
                o.points(&duplicits);
                let project = ProjectZ::new(depth);
                let points = to_points(&shape);
                if duplicits.is_empty() {
                    o.t(" U");
                    o.its(&polygons2model_unique(&shape, &project, &points));
                    uniques += 1;
                } else if duplicits.len() < points.len() / 2 {
                    o.t(" D");
                    o.its(&polygons2model_duplicit(&shape, &project, &points, &duplicits));
                    duplicits_cases += 1;
                }
                counts[3] += 1;
            }
            "DIST" => {
                let poly = t.polygon();
                o.polygon(&poly);
                let ntries = t.i();
                o.i(ntries);
                for _ in 0..ntries {
                    let index = t.u();
                    let start = t.point();
                    let dist = t.i() as i32;
                    o.i(index as i64);
                    o.point(&start);
                    o.i(dist as i64);
                    o.t(" ->");
                    assert_eq!(t.s(), "->");
                    for _ in 0..6 {
                        t.s();
                    }
                    let mut pp = PolygonPoint { index, point: start };
                    by_distance::point_in_distance(dist, &mut pp, &poly);
                    o.i(pp.index as i64);
                    o.point(&pp.point);
                    let mut pr = PolygonPoint { index, point: start };
                    point_in_reverse_distance(dist, &mut pr, &poly);
                    o.i(pr.index as i64);
                    o.point(&pr.point);
                    if pp.point != start || pr.point != start {
                        moved += 1;
                    }
                }
                counts[4] += 1;
            }
            _ => panic!("unknown tag {tag}"),
        }
        if o.0 != line {
            let a: Vec<&str> = o.0.split(' ').collect();
            let b: Vec<&str> = line.split(' ').collect();
            let k = (0..a.len().min(b.len())).find(|&k| a[k] != b[k]).unwrap_or(a.len().min(b.len()));
            panic!("line differs at token {k}: rust {:?} pin {:?}", &a[k.saturating_sub(3)..(k + 8).min(a.len())], &b[k.saturating_sub(3)..(k + 8).min(b.len())]);
        }
    }
    eprintln!("emboss helpers: BAD {} DUP {} ({} fills) QUAD {} MODEL {} ({} unique, {} with duplicates) DIST {} ({} moved)", counts[0], counts[1], fills, counts[2], counts[3], uniques, duplicits_cases, counts[4], moved);
    assert_eq!(counts, [400; 5]);
}

/// The `%a` text of a double back to the double
fn parse_hexfloat(s: &str) -> f64 {
    let (neg, s) = if let Some(r) = s.strip_prefix('-') { (true, r) } else { (false, s) };
    let s = s.strip_prefix("0x").expect("0x");
    let (mant, exp) = s.split_once('p').expect("p");
    let (int_part, frac_part) = mant.split_once('.').unwrap_or((mant, ""));
    let mut m: u64 = u64::from_str_radix(int_part, 16).unwrap();
    for c in frac_part.chars() {
        m = (m << 4) | c.to_digit(16).unwrap() as u64;
    }
    let e: i32 = exp.parse::<i32>().unwrap() - 4 * frac_part.len() as i32;
    let v = (m as f64) * 2f64.powi(e);
    if neg {
        -v
    } else {
        v
    }
}
