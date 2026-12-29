//! Every open-path operation of ClipperUtils (ClipperUtils.cpp 909-938 `diff_pl` / `intersection_pl` in all
//! their overloads, ClipperUtils.hpp 496-546 `diff_ln` / `intersection_ln`) against vectors of the pin
//! (tests/data/clipper_utils_open_paths/gen.cpp): polylines against axis-aligned rectangles, star polygons,
//! expolygons with holes, polylines along and through the clip's edges and vertices, and degenerate polylines.
//!
//! Each overload is called through `clipper_utils::cpp` (the C++ names), and the free functions the live path
//! calls (`clipper_utils::diff_pl`, `intersection_pl`, `intersection_pl_clib`, `diff_pl_clib`,
//! `intersect_polylines_with_expolygons`) are called against the overload of the pin they stand for. Every
//! call has to return the same polylines in the same order, each with the same points.

use std::io::Read;

use libslic3r::clipper_utils::cpp::{diff_ln, DiffPl, IntersectionLn, IntersectionPl};
use libslic3r::geometry::{ExPolygon, Line, Point, Polygon, Polyline};

struct Tok<'a> {
    it: std::str::Split<'a, char>,
    line_no: usize,
}

impl<'a> Tok<'a> {
    fn s(&mut self) -> &'a str {
        let line_no = self.line_no;
        self.it.next().unwrap_or_else(|| panic!("line {line_no}: a token is missing"))
    }
    fn i(&mut self) -> i64 {
        self.s().parse().expect("integer")
    }
    fn u(&mut self) -> usize {
        self.s().parse().expect("unsigned")
    }
    fn pt(&mut self) -> Point {
        let x = self.i();
        let y = self.i();
        Point { x, y }
    }
    fn pts(&mut self) -> Vec<Point> {
        let m = self.u();
        (0..m).map(|_| self.pt()).collect()
    }
    fn pgs(&mut self) -> Vec<Polygon> {
        let n = self.u();
        (0..n).map(|_| Polygon { points: self.pts() }).collect()
    }
    fn pls(&mut self) -> Vec<Polyline> {
        let n = self.u();
        (0..n)
            .map(|_| {
                let mut pl = Polyline::new();
                pl.points = self.pts();
                pl
            })
            .collect()
    }
    fn exs(&mut self) -> Vec<ExPolygon> {
        let n = self.u();
        (0..n)
            .map(|_| {
                let contour = Polygon { points: self.pts() };
                let holes = self.pgs();
                ExPolygon { contour, holes }
            })
            .collect()
    }
    fn lns(&mut self) -> Vec<Line> {
        let n = self.u();
        (0..n)
            .map(|_| {
                let a = self.pt();
                let b = self.pt();
                Line { a, b }
            })
            .collect()
    }
}

struct Case {
    pls: Vec<Polyline>,
    pgs_a: Vec<Polygon>,
    pgs_b: Vec<Polygon>,
    exs_b: Vec<ExPolygon>,
    lns: Vec<Line>,
}

fn s_pls(v: &[Polyline]) -> Vec<i64> {
    let mut out = vec![v.len() as i64];
    for p in v {
        out.push(p.points.len() as i64);
        for q in &p.points {
            out.push(q.x);
            out.push(q.y);
        }
    }
    out
}
fn s_lns(v: &[Line]) -> Vec<i64> {
    let mut out = vec![v.len() as i64];
    for l in v {
        out.extend([l.a.x, l.a.y, l.b.x, l.b.y]);
    }
    out
}

/// The calls of one line of the vectors: the overload under its C++ name, then the free functions of
/// `clipper_utils` that stand for the same overload.
fn calls(id: &str, c: &Case) -> Vec<(&'static str, Vec<i64>)> {
    let pl = &c.pls[0];
    let pg = &c.pgs_b[0];
    let ex = &c.exs_b[0];
    let ln = &c.lns[0];
    let pls = c.pls.as_slice();
    let pgs_b = c.pgs_b.as_slice();
    let exs_b = c.exs_b.as_slice();
    match id {
        "diff_pl:Pl:Pgs" => vec![("cpp", s_pls(&DiffPl::diff_pl(pl, pgs_b)))],
        "diff_pl:Pls:Pgs" => vec![
            ("cpp", s_pls(&DiffPl::diff_pl(pls, pgs_b))),
            ("diff_pl_clib", s_pls(&libslic3r::clipper_utils::diff_pl_clib(pls, pgs_b))),
        ],
        "diff_pl:Pl:Ex" => vec![("cpp", s_pls(&DiffPl::diff_pl(pl, ex)))],
        "diff_pl:Pl:Exs" => vec![
            ("cpp", s_pls(&DiffPl::diff_pl(pl, exs_b))),
            ("diff_pl", s_pls(&libslic3r::clipper_utils::diff_pl(std::slice::from_ref(pl), exs_b))),
        ],
        "diff_pl:Pls:Ex" => vec![
            ("cpp", s_pls(&DiffPl::diff_pl(pls, ex))),
            ("diff_pl", s_pls(&libslic3r::clipper_utils::diff_pl(pls, std::slice::from_ref(ex)))),
        ],
        "diff_pl:Pls:Exs" => vec![
            ("cpp", s_pls(&DiffPl::diff_pl(pls, exs_b))),
            ("diff_pl", s_pls(&libslic3r::clipper_utils::diff_pl(pls, exs_b))),
        ],
        "diff_pl:Pgs:Pgs" => vec![("cpp", s_pls(&DiffPl::diff_pl(c.pgs_a.as_slice(), pgs_b)))],
        "intersection_pl:Pls:Pg" => vec![("cpp", s_pls(&IntersectionPl::intersection_pl(pls, pg)))],
        "intersection_pl:Pl:Ex" => vec![("cpp", s_pls(&IntersectionPl::intersection_pl(pl, ex)))],
        "intersection_pl:Pls:Ex" => vec![
            ("cpp", s_pls(&IntersectionPl::intersection_pl(pls, ex))),
            ("intersection_pl", s_pls(&libslic3r::clipper_utils::intersection_pl(pls, std::slice::from_ref(ex)))),
        ],
        "intersection_pl:Pl:Pgs" => vec![("cpp", s_pls(&IntersectionPl::intersection_pl(pl, pgs_b)))],
        "intersection_pl:Pl:Exs" => vec![
            ("cpp", s_pls(&IntersectionPl::intersection_pl(pl, exs_b))),
            ("intersection_pl", s_pls(&libslic3r::clipper_utils::intersection_pl(std::slice::from_ref(pl), exs_b))),
        ],
        "intersection_pl:Pls:Pgs" => vec![("cpp", s_pls(&IntersectionPl::intersection_pl(pls, pgs_b)))],
        "intersection_pl:Pls:Exs" => vec![
            ("cpp", s_pls(&IntersectionPl::intersection_pl(pls, exs_b))),
            ("intersection_pl", s_pls(&libslic3r::clipper_utils::intersection_pl(pls, exs_b))),
            ("intersection_pl_clib", s_pls(&libslic3r::clipper_utils::intersection_pl_clib(pls, exs_b))),
            (
                "intersect_polylines_with_expolygons",
                s_pls(&libslic3r::clipper_utils::intersect_polylines_with_expolygons(pls, exs_b)),
            ),
        ],
        "intersection_pl:Pgs:Pgs" => vec![("cpp", s_pls(&IntersectionPl::intersection_pl(c.pgs_a.as_slice(), pgs_b)))],
        "diff_ln:Lns:Pgs" => vec![("cpp", s_lns(&diff_ln(&c.lns, pgs_b)))],
        "intersection_ln:Lns:Pgs" => vec![("cpp", s_lns(&IntersectionLn::intersection_ln(c.lns.as_slice(), pgs_b)))],
        "intersection_ln:Ln:Pgs" => vec![("cpp", s_lns(&IntersectionLn::intersection_ln(ln, pgs_b)))],
        _ => panic!("unknown call {id}"),
    }
}

#[test]
fn clipper_utils_open_paths_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/clipper_utils_open_paths/vectors.txt.gz");
    let mut text = String::new();
    let file = std::fs::File::open(path).expect("vectors.txt.gz");
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut case: Option<Case> = None;
    let mut by_fn: std::collections::BTreeMap<String, (usize, usize)> = std::collections::BTreeMap::new();
    let (mut cases, mut bad, mut shown) = (0usize, 0usize, 0usize);
    for (line_idx, line) in text.lines().enumerate() {
        let line_no = line_idx + 1;
        let mut t = Tok { it: line.split(' '), line_no };
        let id = t.s();
        if id == "in" {
            let _kind = t.i();
            let pls = t.pls();
            let pgs_a = t.pgs();
            let pgs_b = t.pgs();
            let exs_b = t.exs();
            let lns = t.lns();
            case = Some(Case { pls, pgs_a, pgs_b, exs_b, lns });
            cases += 1;
            continue;
        }
        let c = case.as_ref().expect("a case before its calls");
        let expected: Vec<i64> = t.it.map(|v| v.parse().expect("integer")).collect();
        for (who, got) in calls(id, c) {
            let key = if who == "cpp" { format!("cpp::{id}") } else { format!("{who} ({id})") };
            let e = by_fn.entry(key).or_default();
            e.0 += 1;
            if got != expected {
                e.1 += 1;
                bad += 1;
                if shown < 8 {
                    shown += 1;
                    eprintln!("MISMATCH line {line_no} (case {cases}) {who} {id}\n  rust {got:?}\n  pin  {expected:?}");
                }
            }
        }
    }
    for (name, (n, b)) in &by_fn {
        eprintln!("{name}: {} of {n} equal", n - b);
    }
    assert!(cases > 0, "no cases");
    assert_eq!(bad, 0, "{bad} calls differ from the pin over {cases} cases");
}
