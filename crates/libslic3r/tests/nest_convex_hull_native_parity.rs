//! Native parity of libnest2d's shapelike::convexHull of a set of shapes (geometry_traits.hpp:1036-1124;
//! arrange::nfpplacer::convex_hull_shapes / convex_hull_path) against vectors the pin wrote
//! (tests/data/nest_convex_hull/gen.cpp): the hull's points in order.
use libslic3r::arrange::nfpplacer::convex_hull_shapes;
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use std::io::Read;

#[test]
fn nest_convex_hull_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/nest_convex_hull/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let k = t[0] as usize;
        let mut at = 1usize;
        let mut shapes = Vec::new();
        for _ in 0..k {
            let n = t[at] as usize;
            let pts: Vec<Point> = (0..n).map(|j| Point::new(t[at + 1 + 2 * j], t[at + 2 + 2 * j])).collect();
            at += 1 + 2 * n;
            shapes.push(ExPolygon::new(Polygon::from_points(pts)));
        }
        let hull = convex_hull_shapes(&shapes);
        let mut got = vec![hull.contour.points.len().to_string()];
        for q in &hull.contour.points {
            got.push(q.x.to_string());
            got.push(q.y.to_string());
        }
        let want: Vec<String> = rhs.split_ascii_whitespace().map(|s| s.to_string()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("{} | got {}", row.chars().take(200).collect::<String>(), got.join(" ")));
            }
        }
    }
    eprintln!("libnest2d convexHull: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 3000);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
