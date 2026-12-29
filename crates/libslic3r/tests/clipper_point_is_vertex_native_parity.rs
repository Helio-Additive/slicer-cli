//! clipper.rs `point_is_vertex` (clipper.cpp 205-215 `PointIsVertex`) against the pin's src/clipper
//! (tests/data/clipper_point_is_vertex/gen.cpp): 3,000 OutPt rings of 1 to 8 points, started anywhere, for points of
//! the ring and others; and `int_point2d` (clipper.cpp 108-115) building the queried points.
use libslic3r::clipper::{int_point2d, point_is_vertex, OutPt};

#[test]
fn clipper_point_is_vertex_matches_the_pin() {
    let text = {
        use std::io::Read;
        let file = std::fs::File::open(format!("{}/tests/data/clipper_point_is_vertex/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
        let mut text = String::new();
        flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
        text
    };
    let (mut cases, mut found, mut bad) = (0usize, 0usize, 0usize);
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<i32> = lhs.split_ascii_whitespace().map(|s| s.parse().unwrap()).collect();
        let n = t[0] as usize;
        let ring: Vec<OutPt> = (0..n)
            .map(|i| OutPt { idx: i as i32, pt: int_point2d(t[1 + 2 * i], t[2 + 2 * i]), next: (i + 1) % n, prev: (i + n - 1) % n })
            .collect();
        let start = t[1 + 2 * n] as usize;
        let q = int_point2d(t[2 + 2 * n], t[3 + 2 * n]);
        let got = point_is_vertex(&q, &ring, start);
        found += got as usize;
        if got != (rhs.trim() == "1") {
            bad += 1;
        }
    }
    eprintln!("PointIsVertex: {cases} cases ({found} on a vertex), {bad} differing");
    assert_eq!((cases, bad), (3000, 0));
}
