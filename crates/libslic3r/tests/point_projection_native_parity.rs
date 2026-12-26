//! Native parity of Point::projection_onto(const Line &) (Point.cpp:157-180) and
//! Point::projection_onto(const MultiPoint &) (141-155) against vectors the pin's code wrote
//! (tests/data/point_projection/gen.cpp): every projected point equal.
use libslic3r::geometry::Point;
use std::io::Read;

#[test]
fn projection_onto_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/point_projection/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut lines, mut multi, mut line_bad, mut multi_bad) = (0usize, 0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let v: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|t| t.parse().unwrap()).collect();
        let w: Vec<i64> = rhs.split_ascii_whitespace().map(|t| t.parse().unwrap()).collect();
        let want = Point::new(w[0], w[1]);
        let p = Point::new(v[0], v[1]);
        let got = if row.starts_with("l ") {
            lines += 1;
            p.project_onto_segment(Point::new(v[2], v[3]), Point::new(v[4], v[5]))
        } else {
            multi += 1;
            let n = v[2] as usize;
            let pts: Vec<Point> = (0..n).map(|i| Point::new(v[3 + 2 * i], v[4 + 2 * i])).collect();
            p.projection_onto_multipoint(&pts)
        };
        if got != want {
            if row.starts_with("l ") {
                line_bad += 1;
            } else {
                multi_bad += 1;
            }
            if first.len() < 4 {
                first.push(format!("{row} | got {} {}", got.x, got.y));
            }
        }
    }
    eprintln!("projection_onto(Line): {lines} cases, {line_bad} mismatches; projection_onto(MultiPoint): {multi} cases, {multi_bad} mismatches");
    assert_eq!((lines, multi), (60_000, 4_000));
    assert!(first.is_empty(), "{}", first.join("\n"));
}
