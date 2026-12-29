//! Native parity of BoundingBoxBase::construct (BoundingBox.hpp:85-102) on bounding_box.rs's
//! BoundingBox and BoundingBoxf, with IncludeBoundary false and true, from an undefined and from a
//! defined box, over empty, single-point, collinear and general point sets, against vectors the pin
//! wrote (tests/data/bounding_box_construct/gen.cpp).
use libslic3r::bounding_box::{BoundingBox, BoundingBoxf};
use libslic3r::geometry::{Point, Vec2d};
use std::io::Read;

#[test]
fn bounding_box_construct_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/bounding_box_construct/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let pre = t[0] != 0;
        let n = t[1] as usize;
        let pts: Vec<Point> = (0..n).map(|k| Point::new(t[2 + 2 * k], t[3 + 2 * k])).collect();
        // gen.cpp: `double(p.x()) * 0.37 + 0.125`, `double(p.y()) * 0.61 - 0.375`, contracted by clang.
        let fpts: Vec<Vec2d> = pts.iter().map(|p| Vec2d::new((p.x as f64).mul_add(0.37, 0.125), (p.y as f64).mul_add(0.61, -0.375))).collect();
        let (mut a, mut b, mut fa, mut fb) = (BoundingBox::new(), BoundingBox::new(), BoundingBoxf::new(), BoundingBoxf::new());
        if pre {
            a = BoundingBox::new_from_points(Point::new(-5, -6), Point::new(7, 8));
            b = a.clone();
            fa = BoundingBoxf::new_from_points(Vec2d::new(-5.5, -6.5), Vec2d::new(7.5, 8.5));
            fb = fa.clone();
        }
        BoundingBox::construct(&mut a, pts.iter().copied(), false);
        BoundingBox::construct(&mut b, pts.iter().copied(), true);
        BoundingBoxf::construct(&mut fa, fpts.iter().copied(), false);
        BoundingBoxf::construct(&mut fb, fpts.iter().copied(), true);
        let mut got = String::new();
        for bb in [&a, &b] {
            got.push_str(&format!(" {} {} {} {} {}", bb.defined as i32, bb.min.x, bb.min.y, bb.max.x, bb.max.y));
        }
        for bb in [&fa, &fb] {
            got.push_str(&format!(" {} {:016x} {:016x} {:016x} {:016x}", bb.defined as i32, bb.min.x.to_bits(), bb.min.y.to_bits(), bb.max.x.to_bits(), bb.max.y.to_bits()));
        }
        // The point-set constructor is construct<false> on an undefined box (BoundingBox.hpp:27-35).
        if !pre {
            let c = BoundingBox::new_from_points_slice(&pts);
            let cf = BoundingBoxf::new_from_points_slice(&fpts);
            if (c.defined, c.min, c.max) != (a.defined, a.min, a.max) || (cf.defined, cf.min, cf.max) != (fa.defined, fa.min, fa.max) {
                got.push_str(" ctor-differs");
            }
        }
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("case {cases}:\n want {}\n got  {}", rhs.trim(), got.trim()));
            }
        }
    }
    eprintln!("BoundingBoxBase::construct: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 3000);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
