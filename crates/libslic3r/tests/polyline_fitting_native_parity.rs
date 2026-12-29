//! The fitting-result bookkeeping of geometry/polyline.rs's Polyline (Polyline.cpp 358-447) against the pin
//! (tests/data/polyline_fitting/gen.cpp): append_point (append_fitting_result_after_append_points), append of a
//! fitted or unfitted polyline onto a fitted, unfitted or empty one (append_fitting_result_after_append_polyline) and
//! reset_to_linear_move, on 1,500 pairs of polylines with arcs and straight runs fitted by the pin's
//! simplify_by_fitting_arc (the inputs' fitting results are read back from the vectors).
use libslic3r::arc_fitter::{EMovePathType, PathFittingData};
use libslic3r::circle::ArcSegment;
use libslic3r::geometry::{Point, Polyline};
use std::io::Read;

fn read_pl(t: &[i64], at: &mut usize) -> Polyline {
    let n = t[*at] as usize;
    let mut pl = Polyline::from_points((0..n).map(|k| Point::new(t[*at + 1 + 2 * k], t[*at + 2 + 2 * k])).collect());
    *at += 1 + 2 * n;
    let nf = t[*at] as usize;
    *at += 1;
    for _ in 0..nf {
        let ty = match t[*at + 2] {
            0 => EMovePathType::NoopMove,
            1 => EMovePathType::LinearMove,
            2 => EMovePathType::ArcMoveCw,
            _ => EMovePathType::ArcMoveCcw,
        };
        pl.fitting_result.push(PathFittingData::new(t[*at] as usize, t[*at + 1] as usize, ty, ArcSegment::default()));
        *at += 3;
    }
    pl
}

fn pr(out: &mut String, pl: &Polyline) {
    out.push_str(&format!(" {}", pl.points.len()));
    for p in &pl.points {
        out.push_str(&format!(" {} {}", p.x, p.y));
    }
    out.push_str(&format!(" {}", pl.fitting_result.len()));
    for f in &pl.fitting_result {
        let ty = match f.path_type {
            EMovePathType::NoopMove => 0,
            EMovePathType::LinearMove => 1,
            EMovePathType::ArcMoveCw => 2,
            EMovePathType::ArcMoveCcw => 3,
            #[allow(unreachable_patterns)]
            _ => 4,
        };
        out.push_str(&format!(" {} {} {}", f.start_point_index, f.end_point_index, ty));
    }
}

#[test]
fn polyline_fitting_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/polyline_fitting/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let mut at = 0usize;
        let a = read_pl(&t, &mut at);
        let b = read_pl(&t, &mut at);
        let q = Point::new(t[at], t[at + 1]);
        let empty_target = t[at + 2] != 0;
        let mut got = String::new();
        let mut a1 = a.clone();
        a1.append_point(q);
        pr(&mut got, &a1);
        let mut a2 = if empty_target { Polyline::new() } else { a.clone() };
        a2.append(&b);
        pr(&mut got, &a2);
        let mut a3 = a.clone();
        a3.reset_to_linear_move();
        pr(&mut got, &a3);
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {cases}:\n want {}\n got  {}", &rhs.trim()[..rhs.trim().len().min(400)], &got.trim()[..got.trim().len().min(400)]));
            }
        }
    }
    eprintln!("Polyline fitting bookkeeping: {cases} cases, {bad} differing");
    assert_eq!(cases, 1500);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
