//! Native parity of libnest2d's placers::EdgeCache (nfpplacer.hpp:155-353; arrange::nfpplacer::EdgeCache):
//! the circumference, the optimizer's starting points by accuracy and the point at a relative distance,
//! on the contour and on each hole, against vectors the pin's code wrote (tests/data/edge_cache/gen.cpp).
use libslic3r::arrange::nfpplacer::EdgeCache;
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use std::io::Read;

fn dump(ec: &EdgeCache, hidx: Option<usize>, rels: &[f64], out: &mut Vec<String>) {
    let cs = match hidx {
        None => ec.corners(),
        Some(h) => ec.corners_hole(h),
    };
    let circ = match hidx {
        None => ec.circumference(),
        Some(h) => ec.circumference_hole(h),
    };
    out.push(format!("{:016x}", circ.to_bits()));
    out.push(cs.len().to_string());
    out.extend(cs.iter().map(|c| format!("{:016x}", c.to_bits())));
    out.push(rels.len().to_string());
    for r in rels {
        let p = match hidx {
            None => ec.coords(*r),
            Some(h) => ec.coords_hole(h, *r),
        };
        out.push(format!("{:016x}", r.to_bits()));
        out.push(p.x.to_string());
        out.push(p.y.to_string());
    }
}

#[test]
fn edge_cache_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/edge_cache/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let acc = f64::from_bits(u64::from_str_radix(t[1], 16).unwrap());
        let mut at = 2usize;
        let mut poly = |at: &mut usize| -> Polygon {
            let n: usize = t[*at].parse().unwrap();
            let pts = (0..n).map(|k| Point::new(t[*at + 1 + 2 * k].parse().unwrap(), t[*at + 2 + 2 * k].parse().unwrap())).collect();
            *at += 1 + 2 * n;
            Polygon::from_points(pts)
        };
        let contour = poly(&mut at);
        let nh: usize = t[at].parse().unwrap();
        at += 1;
        let holes: Vec<Polygon> = (0..nh).map(|_| poly(&mut at)).collect();
        let mut sh = ExPolygon::new(contour);
        sh.holes = holes;
        let mut ec = EdgeCache::new(&sh);
        ec.accuracy(acc);
        // the relative positions the generator asked for, read back from its output
        let parts: Vec<&str> = rhs.split(" | ").collect();
        let mut got: Vec<String> = Vec::new();
        for (pi, part) in parts.iter().enumerate() {
            let w: Vec<&str> = part.split_ascii_whitespace().collect();
            let nc: usize = w[1].parse().unwrap();
            let nr: usize = w[2 + nc].parse().unwrap();
            let rels: Vec<f64> = (0..nr).map(|k| f64::from_bits(u64::from_str_radix(w[3 + nc + 3 * k], 16).unwrap())).collect();
            if pi > 0 {
                got.push("|".to_string());
            }
            dump(&ec, if pi == 0 { None } else { Some(pi - 1) }, &rels, &mut got);
        }
        assert_eq!(parts.len(), 1 + ec.hole_count());
        let want: Vec<String> = rhs.split_ascii_whitespace().map(|s| s.to_string()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("{} | got {}", row.chars().take(220).collect::<String>(), got.join(" ").chars().take(220).collect::<String>()));
            }
        }
    }
    eprintln!("EdgeCache: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 2500);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
