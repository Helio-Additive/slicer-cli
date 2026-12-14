//! Native parity of BoundingBox::rotated / rotate (both overloads), scaled, reset and BoundingBoxBase::scale (on
//! bounding_box.rs's BoundingBox and BoundingBoxf) against vectors the pin wrote
//! (tests/data/bounding_box_rotate/gen.cpp).
use libslic3r::bounding_box::{BoundingBox, BoundingBoxf};
use libslic3r::geometry::{Point, Vec2d};
use std::io::Read;

fn sb(b: &BoundingBox) -> String {
    format!("{} {} {} {} {}", b.defined as i32, b.min.x, b.min.y, b.max.x, b.max.y)
}

fn hb(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

#[test]
fn bounding_box_rotate_scale_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/bounding_box_rotate/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<String, (usize, usize)>::new();
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let i = |k: usize| t[k].parse::<i64>().unwrap();
        let got = match t[0] {
            "R" => {
                let b = BoundingBox::new_from_points(Point::new(i(1), i(2)), Point::new(i(3), i(4)));
                let angle = hb(t[5]);
                let center = Point::new(i(6), i(7));
                let mut r1 = b.clone();
                r1.rotate(angle);
                let mut r2 = b.clone();
                r2.rotate((angle, center));
                format!("{} | {} | {} | {}", sb(&b.rotated(angle)), sb(&b.rotated((angle, center))), sb(&r1), sb(&r2))
            }
            "S" => {
                let b = BoundingBox::new_from_points(Point::new(i(1), i(2)), Point::new(i(3), i(4)));
                let f = hb(t[5]);
                let mut b2 = b.clone();
                b2.scale(f);
                let mut b3 = b.clone();
                b3.reset();
                format!("{} | {} | {}", sb(&b.scaled(f)), sb(&b2), sb(&b3))
            }
            "F" => {
                let mut bf = BoundingBoxf::new_from_points(Vec2d::new(hb(t[1]), hb(t[2])), Vec2d::new(hb(t[3]), hb(t[4])));
                bf.scale(hb(t[5]));
                format!("{} {:016x} {:016x} {:016x} {:016x}", bf.defined as i32, bf.min.x.to_bits(), bf.min.y.to_bits(), bf.max.x.to_bits(), bf.max.y.to_bits())
            }
            k => panic!("tag {k}"),
        };
        let e = counts.entry(t[0].to_string()).or_default();
        e.0 += 1;
        if got != rhs.trim() {
            e.1 += 1;
            if first.len() < 5 {
                first.push(format!("{row} | got {got}"));
            }
        }
    }
    eprintln!("BoundingBox rotate/scale (cases, mismatches): {counts:?}");
    assert_eq!(counts.values().map(|v| v.0).sum::<usize>(), 9000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
