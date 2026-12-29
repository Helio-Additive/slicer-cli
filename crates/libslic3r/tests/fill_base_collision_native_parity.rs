//! Native parity of Fill/FillBase.cpp's static line_rounded_thick_segment_collision (665-747) and the
//! contour distances closed_contour_distance_ccw / _cw, path_length_along_contour_ccw and
//! path_lengths_along_contour (299-338) and both overloads of take (452-496) against vectors the pin's
//! code wrote
//! (tests/data/fill_base_collision/gen.cpp): every result bit-equal.
use libslic3r::fill::fill_base::{
    closed_contour_distance_ccw, closed_contour_distance_cw, line_rounded_thick_segment_collision, path_length_along_contour_ccw,
    path_lengths_along_contour, take, ContourIntersectionPoint,
};
use libslic3r::geometry::{Point, Polyline};
use libslic3r::geometry::Vec2d;
use std::io::Read;

#[test]
fn line_rounded_thick_segment_collision_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/fill_base_collision/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let d = |s: &str| f64::from_bits(u64::from_str_radix(s, 16).expect("double"));
    let (mut cases, mut hits, mut mismatches) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    let (mut d_cases, mut d_mismatches) = (0usize, 0usize);
    let (mut t_cases, mut t_mismatches) = (0usize, 0usize);
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        if lhs.starts_with("t ") || lhs.starts_with("k ") {
            let toks: Vec<&str> = lhs.split_ascii_whitespace().collect();
            let joints = toks[0] == "k";
            let mut i = 1usize;
            let mut next = || {
                i += 1;
                toks[i - 1]
            };
            fn pts<'a>(next: &mut impl FnMut() -> &'a str) -> Vec<Point> {
                let n: usize = next().parse().unwrap();
                (0..n).map(|_| Point::new(next().parse().unwrap(), next().parse().unwrap())).collect()
            }
            let contour = pts(&mut next);
            let mut cps = Vec::new();
            if joints {
                let q: usize = next().parse().unwrap();
                for j in 0..q {
                    let mut cp = ContourIntersectionPoint::new(0, next().parse().unwrap());
                    cp.contour_not_taken_length_prev = d(next());
                    cp.contour_not_taken_length_next = d(next());
                    cp.prev_on_contour = (j + q - 1) % q;
                    cp.next_on_contour = (j + 1) % q;
                    cps.push(cp);
                }
            }
            let start: usize = next().parse().unwrap();
            let end: usize = next().parse().unwrap();
            let clockwise = next() == "1";
            let mut pl1 = Polyline::from_points(pts(&mut next));
            let pl2 = Polyline::from_points(pts(&mut next));
            if joints {
                take(&mut pl1, &pl2, &contour, (&mut cps[..], start, end), clockwise);
            } else {
                take(&mut pl1, &pl2, &contour, (start, end), clockwise);
            }
            let mut got: Vec<String> = vec![pl1.points.len().to_string()];
            for p in &pl1.points {
                got.push(p.x.to_string());
                got.push(p.y.to_string());
            }
            for cp in &cps {
                got.push(format!("{:016x}", cp.contour_not_taken_length_prev.to_bits()));
                got.push(format!("{:016x}", cp.contour_not_taken_length_next.to_bits()));
                for b in [cp.consumed, cp.prev_trimmed, cp.next_trimmed] {
                    got.push((b as u8).to_string());
                }
            }
            let want: Vec<String> = rhs.split_ascii_whitespace().map(str::to_string).collect();
            t_cases += 1;
            if got != want {
                t_mismatches += 1;
                if first.len() < 4 {
                    first.push(format!("take: {}", line.chars().take(200).collect::<String>()));
                }
            }
            continue;
        }
        if let Some(args) = lhs.strip_prefix("d ") {
            let v: Vec<f64> = args.split_ascii_whitespace().map(d).collect();
            let w: Vec<u64> = rhs.split_ascii_whitespace().map(|s| d(s).to_bits()).collect();
            let (p1, p2, len) = (v[0], v[1], v[2]);
            let mut cps = vec![ContourIntersectionPoint::new(0, 0), ContourIntersectionPoint::new(0, 1)];
            cps[0].param = p1;
            cps[1].param = p2;
            let both = path_lengths_along_contour(&cps, 0, 1, len);
            let got = [
                closed_contour_distance_ccw(p1, p2, len).to_bits(),
                closed_contour_distance_cw(p1, p2, len).to_bits(),
                path_length_along_contour_ccw(&cps, 0, 1, len).to_bits(),
                both.0.to_bits(),
                both.1.to_bits(),
            ];
            d_cases += 1;
            if got[..] != w[..] {
                d_mismatches += 1;
                if first.len() < 4 {
                    first.push(format!("{line}\n  got {got:x?}"));
                }
            }
            continue;
        }
        let v: Vec<f64> = lhs.split_ascii_whitespace().map(d).collect();
        assert_eq!(v.len(), 9);
        let w: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let (want_hit, want0, want1) = (w[0] == "1", d(w[1]), d(w[2]));
        let mut out = (-7.0, -7.0);
        let hit = line_rounded_thick_segment_collision(
            Vec2d::new(v[0], v[1]),
            Vec2d::new(v[2], v[3]),
            Vec2d::new(v[4], v[5]),
            Vec2d::new(v[6], v[7]),
            v[8],
            &mut out,
        );
        cases += 1;
        hits += want_hit as usize;
        if hit != want_hit || out.0.to_bits() != want0.to_bits() || out.1.to_bits() != want1.to_bits() {
            mismatches += 1;
            if first.len() < 4 {
                first.push(format!("{line}\n  got {hit} {:016x} {:016x}", out.0.to_bits(), out.1.to_bits()));
            }
        }
    }
    eprintln!(
        "cases {cases}, hits {hits}, mismatches {mismatches}; contour distances {d_cases}, mismatches {d_mismatches}; take {t_cases}, mismatches {t_mismatches}"
    );
    assert_eq!((cases, d_cases, t_cases), (20_000, 4_000, 6_000));
    assert!(first.is_empty(), "{}", first.join("\n"));
}
