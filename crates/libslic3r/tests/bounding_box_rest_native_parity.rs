//! Native parity of BoundingBoxBase / BoundingBox3Base `merge` (a point, a point set, another box) and `contains`
//! (a point, another box) under the C++ names on bounding_box.rs's BoundingBox and BoundingBox3, against vectors
//! the pin's code wrote (tests/data/bounding_box_rest/gen.cpp), from defined and undefined boxes.
use libslic3r::bounding_box::{BoundingBox, BoundingBox3};
use libslic3r::geometry::{Point, Point3};
use std::io::Read;

/// A box exactly as the pin printed it (corners and the `defined` flag; a degenerate box keeps its corners).
fn b2(t: &[i64], at: &mut usize) -> BoundingBox {
    let mut b = BoundingBox::new();
    b.min = Point::new(t[*at + 1], t[*at + 2]);
    b.max = Point::new(t[*at + 3], t[*at + 4]);
    b.defined = t[*at] != 0;
    *at += 5;
    b
}

fn b3(t: &[i64], at: &mut usize) -> BoundingBox3 {
    let mut b = BoundingBox3::default();
    b.min = Point3::new(t[*at + 1], t[*at + 2], t[*at + 3]);
    b.max = Point3::new(t[*at + 4], t[*at + 5], t[*at + 6]);
    b.defined = t[*at] != 0;
    *at += 7;
    b
}

fn s2(b: &BoundingBox) -> String {
    format!("{} {} {} {} {}", b.defined as i32, b.min.x, b.min.y, b.max.x, b.max.y)
}

fn s3(b: &BoundingBox3) -> String {
    format!("{} {} {} {} {} {} {}", b.defined as i32, b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z)
}

#[test]
fn bounding_box_merge_contains_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/bounding_box_rest/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let w: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let t: Vec<i64> = w[1..].iter().map(|s| s.parse().unwrap()).collect();
        let op = t[0];
        let mut at = 1usize;
        let got = if w[0] == "B" {
            let mut b = b2(&t, &mut at);
            match op {
                0 => {
                    b.merge(Point::new(t[at], t[at + 1]));
                    s2(&b)
                }
                1 => {
                    let n = t[at] as usize;
                    let pts: Vec<Point> = (0..n).map(|k| Point::new(t[at + 1 + 2 * k], t[at + 2 + 2 * k])).collect();
                    b.merge(&pts);
                    s2(&b)
                }
                2 => {
                    let o = b2(&t, &mut at);
                    b.merge(&o);
                    s2(&b)
                }
                3 => (b.contains(Point::new(t[at], t[at + 1])) as i32).to_string(),
                _ => {
                    let o = b2(&t, &mut at);
                    (b.contains(&o) as i32).to_string()
                }
            }
        } else {
            let mut b = b3(&t, &mut at);
            match op {
                0 => {
                    b.merge(Point3::new(t[at], t[at + 1], t[at + 2]));
                    s3(&b)
                }
                1 => {
                    let n = t[at] as usize;
                    let pts: Vec<Point3> = (0..n).map(|k| Point3::new(t[at + 1 + 3 * k], t[at + 2 + 3 * k], t[at + 3 + 3 * k])).collect();
                    b.merge(&pts);
                    s3(&b)
                }
                2 => {
                    let o = b3(&t, &mut at);
                    b.merge(&o);
                    s3(&b)
                }
                3 => (b.contains(Point3::new(t[at], t[at + 1], t[at + 2])) as i32).to_string(),
                _ => {
                    let o = b3(&t, &mut at);
                    (b.contains(&o) as i32).to_string()
                }
            }
        };
        cases += 1;
        if got != rhs.trim() {
            bad += 1;
            if first.len() < 5 {
                first.push(format!("{row} | got {got}"));
            }
        }
    }
    eprintln!("BoundingBox merge/contains: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 8000);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
