//! Native parity of geometry/polyline.rs's Polyline members against vectors the pin wrote
//! (tests/data/polyline_members/gen.cpp): lines, is_closed, is_straight, equally_spaced_points,
//! equally_spaced_lines, simplify, rebase_at, append_before and clear, and the free total_length and
//! remove_degenerate over each case's polylines (straight, duplicate-point, random and closed ones).
use libslic3r::geometry::{remove_degenerate_polylines as remove_degenerate, total_length_polylines as total_length};
use libslic3r::geometry::{Point, Polyline, Polylines};
use std::io::Read;

fn pr_pts(out: &mut String, ps: &[Point]) {
    out.push_str(&format!(" {}", ps.len()));
    for p in ps {
        out.push_str(&format!(" {} {}", p.x, p.y));
    }
}

#[test]
fn polyline_members_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/polyline_members/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut polylines, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let dist = f64::from_bits(u64::from_str_radix(t[0], 16).unwrap());
        let tol = f64::from_bits(u64::from_str_radix(t[1], 16).unwrap());
        let npl: usize = t[2].parse().unwrap();
        let mut at = 3usize;
        let mut pls: Polylines = Vec::new();
        for _ in 0..npl {
            let n: usize = t[at].parse().unwrap();
            at += 1;
            pls.push(Polyline::from_points((0..n).map(|k| Point::new(t[at + 2 * k].parse().unwrap(), t[at + 2 * k + 1].parse().unwrap())).collect()));
            at += 2 * n;
        }
        // The indices and the points append_before adds come from the generator's stream: read them back.
        let r: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let mut got = String::new();
        let mut ri = 0usize;
        for pl in &pls {
            polylines += 1;
            let ls = pl.lines();
            got.push_str(&format!(" L {}", ls.len()));
            for l in &ls {
                got.push_str(&format!(" {} {} {} {}", l.a.x, l.a.y, l.b.x, l.b.y));
            }
            got.push_str(&format!(" {} {}", pl.is_closed() as i32, pl.is_straight() as i32));
            pr_pts(&mut got, &pl.equally_spaced_points(dist));
            let esl = pl.equally_spaced_lines(dist);
            got.push_str(&format!(" {}", esl.len()));
            for e in &esl {
                pr_pts(&mut got, &e.points);
            }
            let mut s = pl.clone();
            s.simplify(tol);
            pr_pts(&mut got, &s.points);
            // locate this polyline's rebase index in the expected row: it follows the same prefix
            let prefix: Vec<&str> = got.split_ascii_whitespace().collect();
            ri = prefix.len();
            let idx: usize = r.get(ri).and_then(|s| s.parse().ok()).unwrap_or(0);
            let rb = pl.rebase_at(idx);
            got.push_str(&format!(" {}", idx));
            pr_pts(&mut got, &rb.points);
            let prefix_len = got.split_ascii_whitespace().count();
            let (bx, by): (i64, i64) = (r.get(prefix_len + 1).and_then(|s| s.parse().ok()).unwrap_or(0), r.get(prefix_len + 2).and_then(|s| s.parse().ok()).unwrap_or(0));
            let mut ab = pl.clone();
            ab.append_before(Point::new(bx, by));
            pr_pts(&mut got, &ab.points);
            ab.clear();
            got.push_str(&format!(" {}", ab.points.len()));
        }
        let _ = ri;
        let mut rd = pls.clone();
        let changed = remove_degenerate(&mut rd);
        got.push_str(&format!(" | {:016x} {} {}", total_length(&pls).to_bits(), changed as i32, rd.len()));
        for pl in &rd {
            pr_pts(&mut got, &pl.points);
        }
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {cases}:\n want {}\n got  {}", &rhs.trim()[..rhs.trim().len().min(700)], &got.trim()[..got.trim().len().min(700)]));
            }
        }
    }
    eprintln!("Polyline members: {cases} cases, {polylines} polylines, {bad} mismatches");
    assert_eq!(cases, 500);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
