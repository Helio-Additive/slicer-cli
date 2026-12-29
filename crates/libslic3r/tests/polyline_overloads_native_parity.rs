//! Native parity of Polyline.cpp's get_extents (517-531) and Polyline.hpp's to_lines (170-195), both
//! overloads each (a Polyline and Polylines) under their C++ names, against vectors the pin's code wrote
//! (tests/data/polyline_overloads/gen.cpp).
use libslic3r::geometry::{get_extents_polyline as get_extents, to_lines_polyline as to_lines};
use libslic3r::geometry::{BoundingBox, Line, Point, Polyline};
use std::io::Read;

fn bb(v: &mut Vec<i64>, b: &BoundingBox) {
    v.extend([b.is_defined() as i64, b.min.x, b.min.y, b.max.x, b.max.y]);
}
fn lines(v: &mut Vec<i64>, ls: &[Line]) {
    v.push(ls.len() as i64);
    for l in ls {
        v.extend([l.a.x, l.a.y, l.b.x, l.b.y]);
    }
}

#[test]
fn polyline_overloads_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/polyline_overloads/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().map(|x| x.parse().unwrap()).collect();
        let m = t[0] as usize;
        let mut i = 1;
        let mut pls: Vec<Polyline> = Vec::new();
        for _ in 0..m {
            let n = t[i] as usize;
            i += 1;
            pls.push(Polyline::from_points((0..n).map(|k| Point::new(t[i + 2 * k], t[i + 2 * k + 1])).collect()));
            i += 2 * n;
        }
        let mut got = Vec::new();
        if m > 0 {
            bb(&mut got, &get_extents(&pls[0]));
        } else {
            got.extend([0, 0, 0, 0, 0]);
        }
        bb(&mut got, &get_extents(&pls));
        if m > 0 {
            lines(&mut got, &to_lines(&pls[0]));
        } else {
            got.push(0);
        }
        lines(&mut got, &to_lines(&pls));
        let want: Vec<i64> = rhs.split_ascii_whitespace().map(|x| x.parse().unwrap()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                let k = got.iter().zip(&want).position(|(a, b)| a != b).unwrap_or(got.len().min(want.len()));
                first.push(format!("{} | first difference at value {k}: got {:?} want {:?}", row.chars().take(120).collect::<String>(), &got[k.saturating_sub(1)..(k + 5).min(got.len())], &want[k.saturating_sub(1)..(k + 5).min(want.len())]));
            }
        }
    }
    eprintln!("Polyline overloads: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 4000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
