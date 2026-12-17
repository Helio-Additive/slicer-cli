//! ClipperLib's Minkowski functions of `src/clipper.rs` (the build without `CLIPPERLIB_USE_XYZ`) against the
//! pin's src/clipper (tests/data/clipper_minkowski/gen.cpp): `Minkowski` (sum and difference, open and closed
//! paths), `MinkowskiSum` of a path and of paths, `MinkowskiDiff` and `TranslatePath`, every path and point equal.
use libslic3r::clipper::{minkowski, minkowski_diff, minkowski_sum, minkowski_sum_paths, translate_path, IntPoint, Path, Paths};
use std::io::Read;

fn read_paths(t: &[&str], at: &mut usize) -> Paths {
    let n: usize = t[*at].parse().unwrap();
    *at += 1;
    let mut out = Paths::new();
    for _ in 0..n {
        let m: usize = t[*at].parse().unwrap();
        *at += 1;
        out.push((0..m).map(|k| IntPoint::new(t[*at + 2 * k].parse().unwrap(), t[*at + 2 * k + 1].parse().unwrap())).collect());
        *at += 2 * m;
    }
    out
}

fn pr(out: &mut String, ps: &Paths) {
    out.push_str(&format!(" {}", ps.len()));
    for p in ps {
        out.push_str(&format!(" {}", p.len()));
        for q in p {
            out.push_str(&format!(" {} {}", q.x, q.y));
        }
    }
}

#[test]
fn clipper_minkowski_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/clipper_minkowski/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let closed = t[0] != "0";
        let mut at = 1usize;
        let single = read_paths(&t, &mut at);
        let paths = read_paths(&t, &mut at);
        let (pattern, path): (&Path, &Path) = (&single[0], &single[1]);
        let (mut s1, mut s2, mut s3, mut s4, mut s5) = (Paths::new(), Paths::new(), Paths::new(), Paths::new(), Paths::new());
        minkowski(pattern, path, &mut s1, true, closed);
        minkowski(pattern, path, &mut s2, false, closed);
        minkowski_sum(pattern, path, &mut s3, closed);
        minkowski_sum_paths(pattern, &paths, &mut s4, closed);
        minkowski_diff(pattern, path, &mut s5);
        let mut tp = Path::new();
        translate_path(path, &mut tp, &pattern[0]);
        let mut got = String::new();
        for s in [&s1, &s2, &s3, &s4, &s5] {
            pr(&mut got, s);
        }
        pr(&mut got, &vec![tp]);
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {cases}:\n want {}\n got  {}", &rhs.trim()[..rhs.trim().len().min(500)], &got.trim()[..got.trim().len().min(500)]));
            }
        }
    }
    eprintln!("clipper Minkowski: {cases} cases, {bad} differing");
    assert_eq!(cases, 400);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
