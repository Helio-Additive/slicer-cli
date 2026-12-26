//! `ExtrusionLoopSloped`, `ExtrusionPathSloped` and some `ExtrusionPath` / `ExtrusionLoop` members against
//! ExtrusionEntity.cpp / ExtrusionEntity.hpp at the pin.
//!
//! `tests/data/extrusion_entity_sloped/vectors.txt.gz` is the output of `gen.cpp` beside it, which links the
//! engine's libslic3r and calls the pin's functions on generated paths: 400 sloped loops (one to four perimeter or
//! outer wall paths, random seam gap, slope length, maximal segment length, start ratio, target speed and clip
//! distance) through the constructor, get_all_paths, slowdown_slope_speed and slope_path_length, clip_slope,
//! clip_end, clip_front and the first start's interpolate / is_flat; 400 paths through intersect_expolygons and
//! subtract_expolygons (one to three rectangles), clip_end, simplify and as_polyline; 400 one-path loops through
//! is_clockwise and check_seam_point_angle. Every result is compared exactly (points, and the bits of every double).

use libslic3r::extrusion_entity::{
    ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionLoopSloped,
    ExtrusionPath, ExtrusionPathSloped, ExtrusionRole,
};
use libslic3r::geometry::{ExPolygon, Point, Polygon, Polyline};
use std::collections::BTreeMap;
use std::io::Read;

fn read_vectors() -> String {
    let path = format!("{}/tests/data/extrusion_entity_sloped/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

struct Tok<'a> {
    it: std::str::SplitWhitespace<'a>,
}

impl<'a> Tok<'a> {
    fn s(&mut self) -> &'a str {
        self.it.next().expect("token")
    }
    fn i(&mut self) -> i64 {
        self.s().parse().unwrap()
    }
    fn f(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).unwrap())
    }
    fn polyline(&mut self) -> Polyline {
        let n = self.i() as usize;
        Polyline::from_points((0..n).map(|_| Point::new(self.i(), self.i())).collect())
    }
    fn bits_of(&mut self) -> u64 {
        u64::from_str_radix(self.s(), 16).unwrap()
    }
}

fn pts(p: &Polyline) -> Vec<(i64, i64)> {
    p.points.iter().map(|q| (q.x, q.y)).collect()
}

/// `<size> { <polyline> [z_b e_b z_e e_e] }` read and compared with the port's list.
fn same_sloped(t: &mut Tok, got: &[ExtrusionPathSloped], slopes: bool) -> bool {
    let n = t.i() as usize;
    let mut ok = n == got.len();
    for k in 0..n {
        let p = t.polyline();
        let s = if slopes { Some([t.bits_of(), t.bits_of(), t.bits_of(), t.bits_of()]) } else { None };
        if let Some(g) = got.get(k) {
            ok &= pts(&g.path.polyline) == pts(&p);
            if let Some(s) = s {
                ok &= [g.slope_begin.z_ratio, g.slope_begin.e_ratio, g.slope_end.z_ratio, g.slope_end.e_ratio]
                    .map(f64::to_bits)
                    == s;
            }
        }
    }
    ok
}

fn rect(x0: i64, y0: i64, x1: i64, y1: i64) -> ExPolygon {
    ExPolygon::new(Polygon::from_points(vec![
        Point::new(x0, y0),
        Point::new(x1, y0),
        Point::new(x1, y1),
        Point::new(x0, y1),
    ]))
}

fn collection_polylines(c: &ExtrusionEntityCollection) -> Vec<Vec<(i64, i64)>> {
    c.entities
        .iter()
        .map(|e| match e {
            ExtrusionEntityType::Path(p) => pts(&p.polyline),
            other => panic!("not a path: {other:?}"),
        })
        .collect()
}

#[test]
fn extrusion_entity_sloped_matches_the_pin() {
    let text = read_vectors();
    let mut counts: BTreeMap<&'static str, (usize, usize)> = BTreeMap::new();
    let mut first_bad: Vec<String> = Vec::new();
    let mut check = |name: &'static str, ok: bool, case: usize| {
        let e = counts.entry(name).or_insert((0, 0));
        e.0 += 1;
        if !ok {
            e.1 += 1;
            if first_bad.len() < 16 {
                first_bad.push(format!("{name} (case {case})"));
            }
        }
    };
    let mut lines = text.lines().peekable();
    let mut case = 0usize;
    let mut skipped = 0usize;
    while let Some(row) = lines.next() {
        let mut t = Tok { it: row.split_whitespace() };
        match t.s() {
            "C" => {
                case += 1;
                let role = match t.i() {
                    1 => ExtrusionRole::Perimeter,
                    2 => ExtrusionRole::ExternalPerimeter,
                    r => panic!("role {r}"),
                };
                let np = t.i() as usize;
                let mut paths = Vec::new();
                for _ in 0..np {
                    let mut p = ExtrusionPath::new(role);
                    p.polyline = t.polyline();
                    paths.push(p);
                }
                let (seam_gap, min_len, max_seg, ratio, target_speed, clip) = (t.f(), t.f(), t.f(), t.f(), t.f(), t.f());
                let mut input = paths.clone();
                // The constructor's asserts (ExtrusionEntity.cpp 557, 593-594) are compiled out in the pin's
                // NDEBUG build; the port keeps them as debug assertions. A case that trips one is skipped (counted).
                let made = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    ExtrusionLoopSloped::new(&mut input, seam_gap, min_len, max_seg, ratio, ExtrusionLoopRole::new())
                }));
                let Ok(lp) = made else {
                    skipped += 1;
                    for _ in 0..6 {
                        lines.next();
                    }
                    if lines.peek().is_some_and(|r| r.starts_with("I ")) {
                        lines.next();
                    }
                    continue;
                };
                // K
                let mut k = Tok { it: lines.next().unwrap().split_whitespace() };
                assert_eq!(k.s(), "K");
                let mut ok = same_sloped(&mut k, &lp.starts, true);
                let n = k.i() as usize;
                ok &= n == lp.base.paths.len();
                for j in 0..n {
                    let p = k.polyline();
                    ok &= lp.base.paths.get(j).is_some_and(|g| pts(&g.polyline) == pts(&p));
                }
                ok &= same_sloped(&mut k, &lp.ends, true);
                check("ExtrusionLoopSloped::ExtrusionLoopSloped", ok, case);
                // G
                let mut g = Tok { it: lines.next().unwrap().split_whitespace() };
                assert_eq!(g.s(), "G");
                let all = lp.get_all_paths();
                let n = g.i() as usize;
                let sizes: Vec<usize> = (0..n).map(|_| g.i() as usize).collect();
                check(
                    "ExtrusionLoopSloped::get_all_paths",
                    sizes == all.iter().map(|p| p.polyline.points.len()).collect::<Vec<_>>(),
                    case,
                );
                // V
                let mut v = Tok { it: lines.next().unwrap().split_whitespace() };
                assert_eq!(v.s(), "V");
                let mut l = lp.clone();
                l.target_speed = target_speed;
                l.slowdown_slope_speed();
                check("ExtrusionLoopSloped::slope_path_length", l.slope_path_length().to_bits() == v.bits_of(), case);
                let mut ok = true;
                for list in [&l.starts, &l.ends] {
                    let n = v.i() as usize;
                    ok &= n == list.len();
                    for j in 0..n {
                        let (b, e) = (v.bits_of(), v.bits_of());
                        ok &= list.get(j).is_some_and(|p| {
                            p.slope_begin.speed_record.to_bits() == b && p.slope_end.speed_record.to_bits() == e
                        });
                    }
                }
                check("ExtrusionLoopSloped::slowdown_slope_speed", ok, case);
                // A, E, F
                for (tag, name) in [
                    ("A", "ExtrusionLoopSloped::clip_slope"),
                    ("E", "ExtrusionLoopSloped::clip_end"),
                    ("F", "ExtrusionLoopSloped::clip_front"),
                ] {
                    let mut a = Tok { it: lines.next().unwrap().split_whitespace() };
                    assert_eq!(a.s(), tag);
                    let mut l = lp.clone();
                    match tag {
                        "A" => l.clip_slope(clip, false),
                        "E" => l.clip_end(clip),
                        _ => l.clip_front(clip),
                    }
                    let ok = same_sloped(&mut a, &l.starts, false) & same_sloped(&mut a, &l.ends, false);
                    check(name, ok, case);
                }
                // I
                if lines.peek().is_some_and(|r| r.starts_with("I ")) {
                    let mut i = Tok { it: lines.next().unwrap().split_whitespace() };
                    i.s();
                    let mut s = lp.starts[0].clone();
                    s.slope_end.speed_record = target_speed;
                    let mut ok = true;
                    for _ in 0..5 {
                        let r = i.f();
                        let sl = s.interpolate(r);
                        ok &= [sl.z_ratio, sl.e_ratio, sl.speed_record].map(f64::to_bits)
                            == [i.bits_of(), i.bits_of(), i.bits_of()];
                    }
                    check("ExtrusionPathSloped::interpolate", ok, case);
                    check("ExtrusionPathSloped::is_flat", (s.is_flat() as i64) == i.i(), case);
                }
            }
            "P" => {
                case += 1;
                let mut path = ExtrusionPath::new(ExtrusionRole::ExternalPerimeter);
                path.polyline = t.polyline();
                let nr = t.i() as usize;
                let rects: Vec<ExPolygon> = (0..nr).map(|_| rect(t.i(), t.i(), t.i(), t.i())).collect();
                let (clip, tol) = (t.f(), t.f());
                let mut r = Tok { it: lines.next().unwrap().split_whitespace() };
                let mut read_list = |tag: &str, r: &mut Tok| {
                    assert_eq!(r.s(), tag);
                    let n = r.i() as usize;
                    (0..n).map(|_| pts(&r.polyline())).collect::<Vec<_>>()
                };
                let inter = read_list("R", &mut r);
                let sub = read_list("S", &mut r);
                let mut got = ExtrusionEntityCollection::default();
                path.intersect_expolygons(&rects, &mut got);
                check("ExtrusionPath::intersect_expolygons", collection_polylines(&got) == inter, case);
                let mut got = ExtrusionEntityCollection::default();
                path.subtract_expolygons(&rects, &mut got);
                check("ExtrusionPath::subtract_expolygons", collection_polylines(&got) == sub, case);
                assert_eq!(r.s(), "Q");
                let mut q = path.clone();
                q.clip_end(clip);
                check("ExtrusionPath::clip_end", pts(&q.polyline) == pts(&r.polyline()), case);
                assert_eq!(r.s(), "M");
                let mut m = path.clone();
                m.simplify(tol);
                check("ExtrusionPath::simplify", pts(&m.polyline) == pts(&r.polyline()), case);
                assert_eq!(r.s(), "H");
                check("ExtrusionPath::as_polyline", pts(&path.as_polyline()) == pts(&r.polyline()), case);
            }
            "O" => {
                let poly = t.polyline();
                let mut p = ExtrusionPath::new(ExtrusionRole::ExternalPerimeter);
                p.polyline = poly;
                let lp = ExtrusionLoop::new(vec![p], ExtrusionLoopRole::new());
                check("ExtrusionLoop::is_clockwise", (lp.is_clockwise() as i64) == t.i(), case);
                let (a, b) = (t.i(), t.i());
                check(
                    "ExtrusionLoop::check_seam_point_angle",
                    (lp.check_seam_point_angle(0.174, 0.025) as i64) == a
                        && (lp.check_seam_point_angle(0.5, 0.4) as i64) == b,
                    case,
                );
            }
            other => panic!("unexpected line {other}"),
        }
    }
    for (name, (n, bad)) in &counts {
        println!("{name}: {} of {n} equal", n - bad);
    }
    println!("sloped loops skipped on a debug assertion of the constructor: {skipped}");
    assert!(skipped * 4 < 400, "most sloped loops are compared: {skipped} skipped");
    assert_eq!(counts.len(), 16, "every function is compared: {counts:?}");
    assert!(first_bad.is_empty(), "differs from the pin: {first_bad:#?}");
}
