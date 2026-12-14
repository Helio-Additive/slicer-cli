//! Native parity of libnest2d's nfpConvexOnly<ExPolygon, boost::rational<LargeInt>> and buildPolygon
//! (geometry_traits_nfp.hpp:31-68, 270-385), the NFP the arrangement computes (Arrange.cpp:42-48),
//! against vectors the pin's code wrote (tests/data/nfp_convex_only/gen.cpp): the NFP contour and its
//! reference vertex equal.
use libslic3r::arrange::nfp::nfp_convex_only;
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use std::io::Read;

#[test]
fn nfp_convex_only_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/nfp_convex_only/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().map(|x| x.parse().unwrap()).collect();
        let n = t[0] as usize;
        let a: Vec<Point> = (0..n).map(|k| Point::new(t[1 + 2 * k], t[2 + 2 * k])).collect();
        let m = t[1 + 2 * n] as usize;
        let b: Vec<Point> = (0..m).map(|k| Point::new(t[2 + 2 * n + 2 * k], t[3 + 2 * n + 2 * k])).collect();
        let (nfp, top) = nfp_convex_only(&ExPolygon::new(Polygon::from_points(a)), &ExPolygon::new(Polygon::from_points(b)));
        let mut got: Vec<i64> = vec![nfp.contour.points.len() as i64];
        for q in &nfp.contour.points {
            got.extend([q.x, q.y]);
        }
        got.extend([top.x, top.y]);
        let want: Vec<i64> = rhs.split_ascii_whitespace().map(|x| x.parse().unwrap()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("{} | got {:?}", row.chars().take(160).collect::<String>(), &got[..got.len().min(12)]));
            }
        }
    }
    eprintln!("nfpConvexOnly: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 4000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
