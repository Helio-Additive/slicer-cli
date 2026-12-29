//! Native parity of Point.cpp's get_extents overloads (252-280: Points and VecOfPoints with
//! IncludeBoundary false and true, and std::vector<Vec2d>) under the C++ name, against vectors the
//! pin's code wrote (tests/data/point_extents/gen.cpp).
use libslic3r::geometry::get_extents_points as get_extents;
use libslic3r::geometry::{BoundingBox, BoundingBoxF, Point, PointF};
use std::io::Read;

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

fn bb(b: &BoundingBox) -> Vec<i64> {
    vec![b.is_defined() as i64, b.min.x, b.min.y, b.max.x, b.max.y]
}

#[test]
fn point_get_extents_overloads_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/point_extents/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let w: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let mut i = 1usize;
        let mut read_points = |i: &mut usize| -> Vec<Point> {
            let n: usize = t[*i].parse().unwrap();
            *i += 1;
            let v = (0..n).map(|k| Point::new(t[*i + 2 * k].parse().unwrap(), t[*i + 2 * k + 1].parse().unwrap())).collect();
            *i += 2 * n;
            v
        };
        let ok = match t[0] {
            "p" => {
                let pts = read_points(&mut i);
                let want: Vec<i64> = w.iter().map(|x| x.parse().unwrap()).collect();
                let mut got = bb(&get_extents(&pts, false));
                got.extend(bb(&get_extents(&pts[..], true)));
                got == want
            }
            "v" => {
                let m: usize = t[i].parse().unwrap();
                i += 1;
                let v: Vec<Vec<Point>> = (0..m).map(|_| read_points(&mut i)).collect();
                let want: Vec<i64> = w.iter().map(|x| x.parse().unwrap()).collect();
                let mut got = bb(&get_extents(&v, false));
                got.extend(bb(&get_extents(&v[..], true)));
                got == want
            }
            _ => {
                let n: usize = t[1].parse().unwrap();
                let d: Vec<PointF> = (0..n).map(|k| PointF::new(hexf(t[2 + 2 * k]), hexf(t[3 + 2 * k]))).collect();
                let b: BoundingBoxF = get_extents(&d, false);
                let want_defined = w[0] == "1";
                let want: Vec<u64> = w[1..].iter().map(|x| hexf(x).to_bits()).collect();
                b.is_defined() == want_defined && (!want_defined || vec![b.min.x.to_bits(), b.min.y.to_bits(), b.max.x.to_bits(), b.max.y.to_bits()] == want)
            }
        };
        cases += 1;
        if !ok {
            bad += 1;
            if first.len() < 3 {
                first.push(line.chars().take(160).collect::<String>());
            }
        }
    }
    eprintln!("Point get_extents: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 6000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
