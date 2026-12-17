//! geometry/convex_hull.rs convex_polygons_intersect, decompose_convex_polygon_top_bottom and inside_convex_polygon
//! against Geometry/ConvexHull.cpp of the pin (tests/data/geometry_convex/gen.cpp): 3,000 pairs of convex polygons
//! (convex hulls of 3 to 14 random points, overlapping, touching or apart), the decomposition of the first and a
//! point (on a vertex or random) tested against it.
use libslic3r::geometry::{convex_polygons_intersect, decompose_convex_polygon_top_bottom, inside_convex_polygon, Point, PointF as Vec2d, Polygon};
use std::io::Read;

fn hb(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

#[test]
fn geometry_convex_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/geometry_convex/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut hits, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let ti = |k: usize| -> i64 { t[k].parse().unwrap() };
        let na = ti(0) as usize;
        let a = Polygon::from_points((0..na).map(|k| Point::new(ti(1 + 2 * k), ti(2 + 2 * k))).collect());
        let at = 1 + 2 * na;
        let nb = ti(at) as usize;
        let b = Polygon::from_points((0..nb).map(|k| Point::new(ti(at + 1 + 2 * k), ti(at + 2 + 2 * k))).collect());
        let q = Vec2d::new(hb(t[at + 1 + 2 * nb]), hb(t[at + 2 + 2 * nb]));
        let av: Vec<Vec2d> = a.points.iter().map(|p| Vec2d::new(p.x as f64, p.y as f64)).collect();
        let dec = decompose_convex_polygon_top_bottom(&av);
        let hit = convex_polygons_intersect(&a, &b);
        hits += hit as usize;
        let mut got = format!("{}", hit as i32);
        for side in [&dec.0, &dec.1] {
            got.push_str(&format!(" {}", side.len()));
            for v in side.iter() {
                got.push_str(&format!(" {:016x} {:016x}", v.x.to_bits(), v.y.to_bits()));
            }
        }
        got.push_str(&format!(" {}", inside_convex_polygon(&dec, &q) as i32));
        if got != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {cases}:\n want {}\n got  {got}", rhs.trim()));
            }
        }
    }
    eprintln!("convex polygons: {cases} cases ({hits} intersect), {bad} differing");
    assert_eq!(cases, 3000);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
