//! BoundingBox members (BoundingBox.hpp / .cpp: size, radius, center, scale, translate, offset, inflated,
//! contains(Point), overlap, align_to_grid, rotated) of BOTH Rust bounding box types,
//! `libslic3r::bounding_box::BoundingBox` (the checklist's paired file) and `libslic3r::geometry::BoundingBox`,
//! against vectors the pin's code wrote (tests/data/bounding_box_members/gen.cpp). Each Rust box is
//! built from the pin's box (defined, min, max), so a difference is the member's own. The test reports
//! the mismatches per member and type and asserts the members that equal the pin (the groundwork for
//! one BoundingBox type). `bounding_box::BoundingBox` asserts `defined` in most members (BoundingBox.hpp's
//! asserts, active in a debug build), so it is compared on defined boxes only; the pin's release build
//! also computes them on undefined ones.
use libslic3r::geometry::Point;
use std::collections::BTreeMap;
use std::io::Read;

type BbA = libslic3r::bounding_box::BoundingBox;
type BbB = libslic3r::geometry::BoundingBox;

fn hexf(s: &str) -> f64 {
    let (neg, body) = match s.strip_prefix('-') {
        Some(b) => (true, b),
        None => (false, s),
    };
    let body = body.strip_prefix("0x").expect("hex float");
    let (mant, exp) = body.split_once('p').expect("exponent");
    let (int_part, frac_part) = mant.split_once('.').unwrap_or((mant, ""));
    let mut v = u64::from_str_radix(int_part, 16).unwrap() as f64;
    let mut scale = 1.0 / 16.0;
    for c in frac_part.chars() {
        v += c.to_digit(16).unwrap() as f64 * scale;
        scale /= 16.0;
    }
    let v = v * 2f64.powi(exp.parse::<i32>().unwrap());
    if neg {
        -v
    } else {
        v
    }
}

fn ka(b: &BbA) -> Vec<i64> {
    vec![b.defined as i64, b.min.x, b.min.y, b.max.x, b.max.y]
}
fn kb(b: &BbB) -> Vec<i64> {
    vec![b.is_defined() as i64, b.min.x, b.min.y, b.max.x, b.max.y]
}

#[test]
fn bounding_box_members_of_both_types_against_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/bounding_box_members/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut bad: BTreeMap<String, usize> = BTreeMap::new();
    let mut cases = 0usize;
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let mut i = 0usize;
        for _ in 0..2 {
            let n: usize = t[i].parse().unwrap();
            i += 1 + 2 * n;
        }
        let p = Point::new(t[i].parse().unwrap(), t[i + 1].parse().unwrap());
        let (factor, dx, dy, delta) = (hexf(t[i + 2]), hexf(t[i + 3]), hexf(t[i + 4]), hexf(t[i + 5]));
        let cell: i64 = t[i + 6].parse().unwrap();
        let angle = hexf(t[i + 7]);
        let parts: Vec<Vec<&str>> = rhs.split('|').map(|s| s.split_ascii_whitespace().collect()).collect();
        let ints = |k: usize| -> Vec<i64> { parts[k].iter().map(|x| x.parse().unwrap()).collect() };
        let base = ints(0);
        let (min, max) = (Point::new(base[1], base[2]), Point::new(base[3], base[4]));
        let a = BbA { min, max, defined: base[0] == 1 };
        let b = BbB::from_points_minmax(min, max);
        assert_eq!(kb(&b), base, "the geometry box is the pin's box");
        let ad = a.defined;
        let mut check = |name: &str, okay_a: bool, okay_b: bool| {
            if !okay_a {
                *bad.entry(format!("bounding_box::BoundingBox::{name}")).or_default() += 1;
            }
            if !okay_b {
                *bad.entry(format!("geometry::BoundingBox::{name}")).or_default() += 1;
            }
        };
        let size = ints(1);
        check("size", !ad || vec![a.size().x, a.size().y] == size, vec![b.size().x, b.size().y] == size);
        let radius = hexf(parts[2][0]).to_bits();
        // bounding_box::BoundingBox::radius asserts `defined` (BoundingBox.cpp's assert, active in a debug
        // build); the pin's release build computes it on an undefined box too: compared on defined boxes.
        check("radius", !ad || a.radius().to_bits() == radius, b.radius().to_bits() == radius);
        let center = ints(3);
        check("center", !ad || vec![a.center().x, a.center().y] == center, vec![b.center().x, b.center().y] == center);
        let mut sa = a;
        if ad {
            sa.scale(factor);
        }
        let mut sb = b;
        sb.scale(factor);
        check("scale", !ad || ka(&sa) == ints(4), kb(&sb) == ints(4));
        let mut ta = a;
        if ad {
            ta.translate(dx, dy);
        }
        // geometry::BoundingBox::translate takes a Point: the pin's `translate(coordf_t x, coordf_t y)`
        // moves by `PointClass v(x, y)`, Point.hpp:181 `lrint` of each (ties to even).
        let mut tb = b;
        tb.translate(Point::new(dx.round_ties_even() as i64, dy.round_ties_even() as i64));
        // translate(coordf_t, coordf_t) asserts `defined` (BoundingBox.hpp:45); geometry::BoundingBox
        // leaves an undefined box where it is, so both are compared on defined boxes.
        check("translate", !ad || ka(&ta) == ints(5), !b.is_defined() || kb(&tb) == ints(5));
        let mut oa = a;
        if ad {
            oa.offset(delta);
        }
        let mut ob = b;
        ob.offset(delta);
        check("offset", !ad || ka(&oa) == ints(6), kb(&ob) == ints(6));
        check("inflated", !ad || ka(&a.inflated(delta)) == ints(7), kb(&b.inflated(delta)) == ints(7));
        let contains = ints(8)[0] == 1;
        check("contains", !ad || a.contains_point(p) == contains, b.contains_point(&p) == contains);
        // overlap with the pin's other box: rebuild it from the input points of `other` (construct<false>)
        let n0: usize = t[0].parse().unwrap();
        let n1: usize = t[1 + 2 * n0].parse().unwrap();
        let other_pts: Vec<Point> =
            (0..n1).map(|k| Point::new(t[2 + 2 * n0 + 2 * k].parse().unwrap(), t[3 + 2 * n0 + 2 * k].parse().unwrap())).collect();
        let ob2 = BbB::from_points(&other_pts);
        let oa2 = BbA { min: ob2.min, max: ob2.max, defined: ob2.is_defined() };
        let overlap = ints(9)[0] == 1;
        check("overlap", !ad || !oa2.defined || a.overlap(&oa2) == overlap, b.overlap(&ob2) == overlap);
        let mut ga = a;
        if ad {
            ga.align_to_grid(cell);
        }
        let mut gb = b;
        gb.align_to_grid(cell);
        check("align_to_grid", !ad || ka(&ga) == ints(10), kb(&gb) == ints(10));
        check("rotated", !ad || ka(&a.rotated(angle)) == ints(11), kb(&b.rotated(angle)) == ints(11));
        cases += 1;
    }
    eprintln!("bounding box members: {cases} cases; mismatches per member and type: {bad:?}");
    assert_eq!(cases, 6000);
    // Members that differ today are listed in the report above; the rest must equal the pin.
    let known: &[&str] = &[];
    for (k, v) in &bad {
        assert!(known.contains(&k.as_str()), "{k}: {v} mismatches");
    }
}
