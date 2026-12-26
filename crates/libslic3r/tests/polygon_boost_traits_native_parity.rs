//! The boost::polygon traits of Polygon / Polygons (geometry/polygon.rs, Polygon.hpp 310-391) and of ExPolygon /
//! ExPolygons (ex_polygon.rs, ExPolygon.hpp 498-590) against the pin (tests/data/polygon_boost_traits/gen.cpp):
//! 2,000 cases of polygons of 0 to 6 points, sets of 0 to 3, ExPolygons with 0 to 2 holes.
use libslic3r::ex_polygon::{PolygonSetTraitsExPolygons, PolygonTraitsExPolygon, PolygonWithHolesTraitsExPolygon};
use libslic3r::geometry::{ExPolygon, Point, Polygon, PolygonMutableTraitsPolygon, PolygonSetMutableTraitsPolygons, PolygonSetTraitsPolygons, PolygonTraitsPolygon};
use std::io::Read;

fn pp(out: &mut String, ps: &[Point]) {
    out.push_str(&format!(" {}", ps.len()));
    for p in ps {
        out.push_str(&format!(" {} {}", p.x, p.y));
    }
}

#[test]
fn polygon_boost_traits_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/polygon_boost_traits/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let mut at = 0usize;
        let mut poly = |at: &mut usize| -> Polygon {
            let n = t[*at] as usize;
            let p = Polygon::from_points((0..n).map(|k| Point::new(t[*at + 1 + 2 * k], t[*at + 2 + 2 * k])).collect());
            *at += 1 + 2 * n;
            p
        };
        let a = poly(&mut at);
        let n = t[at] as usize;
        at += 1;
        let as_: Vec<Polygon> = (0..n).map(|_| poly(&mut at)).collect();
        let contour = poly(&mut at);
        let nh = t[at] as usize;
        at += 1;
        let holes: Vec<Polygon> = (0..nh).map(|_| poly(&mut at)).collect();
        let e = ExPolygon { contour, holes };
        let nes = t[at] as usize;
        let es: Vec<ExPolygon> = vec![e.clone(); nes];
        // the rest of the generator's stream (rpoly() for dst, the size of dsts) is in the expected row only through
        // its results: read dst back from the expected output
        let mut got = String::new();
        let it: Vec<Point> = PolygonTraitsPolygon::begin_points(&a).take(PolygonTraitsPolygon::begin_points(&a).len() - PolygonTraitsPolygon::end_points(&a).len()).copied().collect();
        pp(&mut got, &it);
        got.push_str(&format!(" {} {}", PolygonTraitsPolygon::size(&a), PolygonTraitsPolygon::winding(&a) as i32));
        got.push_str(&format!(
            " {} {} {}",
            PolygonSetTraitsPolygons::begin(&as_).len() - PolygonSetTraitsPolygons::end(&as_).len(),
            PolygonSetTraitsPolygons::clean(&as_) as i32,
            PolygonSetTraitsPolygons::sorted(&as_) as i32
        ));
        // set_points: the destination's starting points come from the generator's stream; when the source is empty the
        // pin leaves them, so take them from the expected row there
        let r: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let prefix = got.split_ascii_whitespace().count();
        let src: Vec<Point> = if as_.is_empty() { a.points.clone() } else { as_[0].points.clone() };
        let mut dst = Polygon::new();
        if src.is_empty() {
            let m: usize = r[prefix].parse().unwrap();
            dst = Polygon::from_points((0..m).map(|k| Point::new(r[prefix + 1 + 2 * k].parse().unwrap(), r[prefix + 2 + 2 * k].parse().unwrap())).collect());
        } else {
            PolygonMutableTraitsPolygon::set_points(&mut dst, src.iter());
        }
        pp(&mut got, &dst.points);
        let rev: Vec<Polygon> = as_.iter().rev().cloned().collect();
        let mut dsts: Vec<Polygon> = vec![Polygon::new(); 2];
        PolygonSetMutableTraitsPolygons::set(&mut dsts, rev.iter());
        got.push_str(&format!(" {}", dsts.len()));
        for p in &dsts {
            pp(&mut got, &p.points);
        }
        let eit: Vec<Point> = PolygonTraitsExPolygon::begin_points(&e).take(PolygonTraitsExPolygon::begin_points(&e).len() - PolygonTraitsExPolygon::end_points(&e).len()).copied().collect();
        pp(&mut got, &eit);
        got.push_str(&format!(" {} {}", PolygonTraitsExPolygon::size(&e), PolygonTraitsExPolygon::winding(&e) as i32));
        got.push_str(&format!(
            " {} {}",
            PolygonWithHolesTraitsExPolygon::begin_holes(&e).len() - PolygonWithHolesTraitsExPolygon::end_holes(&e).len(),
            PolygonWithHolesTraitsExPolygon::size_holes(&e)
        ));
        got.push_str(&format!(
            " {} {} {}",
            PolygonSetTraitsExPolygons::begin(&es).len() - PolygonSetTraitsExPolygons::end(&es).len(),
            PolygonSetTraitsExPolygons::clean(&es) as i32,
            PolygonSetTraitsExPolygons::sorted(&es) as i32
        ));
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {cases}:\n want {}\n got  {}", rhs.trim(), got.trim()));
            }
        }
    }
    eprintln!("boost::polygon traits: {cases} cases, {bad} differing");
    assert_eq!(cases, 2000);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
