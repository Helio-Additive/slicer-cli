//! arrange.rs `nfpplacer::boost_within_throws` and `nfpplacer::shape_within` against libnest2d's
//! `sl::isInside(shape, bin)` for two ExPolygons in the pin (boost::geometry::within over counter-clockwise open
//! int32_t polygons; tests/data/boost_within_polygon/gen.cpp): 4,000 convex hulls against chamfered and L-shaped
//! beds, inside, across and outside, with the cases where boost throws from the cast of an intersection point
//! back to int32_t.
use libslic3r::arrange::nfpplacer::{boost_within_throws, shape_within};
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use std::io::Read;

fn read_ex(t: &[i64], at: &mut usize) -> ExPolygon {
    let mut ring = |at: &mut usize| -> Polygon {
        let n = t[*at] as usize;
        let p = Polygon::from_points((0..n).map(|k| Point::new(t[*at + 1 + 2 * k], t[*at + 2 + 2 * k])).collect());
        *at += 1 + 2 * n;
        p
    };
    let contour = ring(at);
    let nh = t[*at] as usize;
    *at += 1;
    let holes = (0..nh).map(|_| ring(at)).collect();
    ExPolygon { contour, holes }
}

#[test]
fn boost_within_polygon_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/boost_within_polygon/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut throws, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let mut at = 0usize;
        let hull = read_ex(&t, &mut at);
        let bed = read_ex(&t, &mut at);
        let got = if boost_within_throws(&hull, &bed) {
            "T"
        } else if shape_within(&hull, &bed) {
            "1"
        } else {
            "0"
        };
        throws += (rhs.trim() == "T") as usize;
        if got != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("case {cases}: want {} got {got}: {}", rhs.trim(), &lhs[..lhs.len().min(300)]));
            }
        }
    }
    eprintln!("boost within(polygon, polygon): {cases} cases ({throws} throw), {bad} differing");
    assert_eq!(cases, 4000);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
