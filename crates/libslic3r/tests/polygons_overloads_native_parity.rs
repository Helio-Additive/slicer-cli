//! Native parity of the Polygons overloads of Polygon.cpp / Polygon.hpp under their C++ names
//! (get_extents 416-425, get_extents_rotated 432-441, remove_sticks 566-588, remove_collinear 652-657,
//! to_points hpp 190-197) and of polygon_is_convex(const Points &) (453-469), against vectors the pin's
//! code wrote (tests/data/polygons_overloads/gen.cpp).
use libslic3r::geometry::polygon::{get_extents, get_extents_rotated, polygon_is_convex, remove_collinear, remove_sticks, to_points};
use libslic3r::geometry::{BoundingBox, Point, Polygon};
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

fn polys_out(v: &mut Vec<i64>, pp: &[Polygon]) {
    v.push(pp.len() as i64);
    for p in pp {
        v.push(p.points.len() as i64);
        for q in &p.points {
            v.extend([q.x, q.y]);
        }
    }
}
fn bb(v: &mut Vec<i64>, b: &BoundingBox) {
    v.extend([b.is_defined() as i64, b.min.x, b.min.y, b.max.x, b.max.y]);
}

#[test]
fn polygons_overloads_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/polygons_overloads/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let m: usize = t[0].parse().unwrap();
        let mut i = 1;
        let mut pp: Vec<Polygon> = Vec::new();
        for _ in 0..m {
            let n: usize = t[i].parse().unwrap();
            i += 1;
            pp.push(Polygon::from_points((0..n).map(|k| Point::new(t[i + 2 * k].parse().unwrap(), t[i + 2 * k + 1].parse().unwrap())).collect()));
            i += 2 * n;
        }
        let angle = hexf(t[i]);
        let mut got = Vec::new();
        bb(&mut got, &get_extents(&pp));
        bb(&mut got, &get_extents_rotated(&pp, angle));
        for p in &pp {
            got.push(polygon_is_convex(&p.points) as i64);
        }
        let mut st = pp.clone();
        let r = remove_sticks(&mut st);
        got.push(r as i64);
        polys_out(&mut got, &st);
        let mut co = pp.clone();
        remove_collinear(&mut co);
        polys_out(&mut got, &co);
        let points = to_points(&pp);
        got.push(points.len() as i64);
        for q in &points {
            got.extend([q.x, q.y]);
        }
        let want: Vec<i64> = rhs.split_ascii_whitespace().map(|x| x.parse().unwrap()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                first.push(line.chars().take(160).collect::<String>());
            }
        }
    }
    eprintln!("Polygons overloads: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 3000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
