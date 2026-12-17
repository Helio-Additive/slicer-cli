//! mcut's math.cpp leaf functions (from the libmcut.a the engine links) against mcut-min's:
//! `cross_product`, `compute_polygon_plane_coefficients` + `compute_segment_plane_intersection`,
//! `coplaner`, both `collinear`, `compute_segment_intersection` (with `Parallellnt`), every output
//! bit for bit. Vectors from tests/data/math/gen.cpp.

use std::io::Read;

use mcut_min::math::*;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn math_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/math/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut counts = std::collections::BTreeMap::<String, usize>::new();
    let mut codes = std::collections::BTreeMap::<(String, i64), usize>::new();
    for (ln, line) in text.lines().enumerate() {
        let f: Vec<&str> = line.split_whitespace().collect();
        let tag = f[0];
        let mut k = 1usize;
        let mut d = || {
            let v = hexf(f[k]);
            k += 1;
            v
        };
        match tag {
            "cross" => {
                let a = [d(), d(), d()];
                let b = [d(), d(), d()];
                let want = [d(), d(), d()];
                let got = cross_product(&a, &b);
                assert_eq!(got.map(f64::to_bits), want.map(f64::to_bits), "line {ln}: cross_product");
            }
            "plane" => {
                let n: usize = f[1].parse().unwrap();
                k = 2;
                let mut d = || {
                    let v = hexf(f[k]);
                    k += 1;
                    v
                };
                let poly: Vec<Vec3> = (0..n).map(|_| [d(), d(), d()]).collect();
                let q = [d(), d(), d()];
                let r = [d(), d(), d()];
                let want_normal = [d(), d(), d()];
                let want_d = d();
                let want_lc: i32 = f[k].parse().unwrap();
                let want_c: i64 = f[k + 1].parse().unwrap();
                k += 2;
                let want_p = [hexf(f[k]), hexf(f[k + 1]), hexf(f[k + 2])];
                let mut normal = [0.0; 3];
                let mut dc = 0.0;
                let lc = compute_polygon_plane_coefficients(&mut normal, &mut dc, &poly, n as i32);
                assert_eq!((normal.map(f64::to_bits), dc.to_bits(), lc), (want_normal.map(f64::to_bits), want_d.to_bits(), want_lc), "line {ln}: compute_polygon_plane_coefficients");
                let mut p = [0.0; 3];
                let c = compute_segment_plane_intersection(&mut p, &normal, dc, &q, &r);
                assert_eq!((c as i64, p.map(f64::to_bits)), (want_c, want_p.map(f64::to_bits)), "line {ln}: compute_segment_plane_intersection");
                *codes.entry(("plane".into(), want_c)).or_default() += 1;
            }
            "coplaner" => {
                let a = [d(), d(), d()];
                let b = [d(), d(), d()];
                let c = [d(), d(), d()];
                let e = [d(), d(), d()];
                let want: i64 = f[k].parse().unwrap();
                assert_eq!(coplaner(&a, &b, &c, &e) as i64, want, "line {ln}: coplaner");
                *codes.entry(("coplaner".into(), want)).or_default() += 1;
            }
            "collinear" => {
                let a = [d(), d()];
                let b = [d(), d()];
                let c = [d(), d()];
                let want1: i64 = f[k].parse().unwrap();
                let want_pr = hexf(f[k + 1]);
                let want2: i64 = f[k + 2].parse().unwrap();
                let mut pr = 0.0;
                let r1 = collinear_pred(&a, &b, &c, &mut pr);
                assert_eq!((r1 as i64, pr.to_bits(), collinear(&a, &b, &c) as i64), (want1, want_pr.to_bits(), want2), "line {ln}: collinear");
                *codes.entry(("collinear".into(), want1)).or_default() += 1;
            }
            "segint" => {
                let a = [d(), d()];
                let b = [d(), d()];
                let c = [d(), d()];
                let e = [d(), d()];
                let want_code: i64 = f[k].parse().unwrap();
                k += 1;
                let want_p = [hexf(f[k]), hexf(f[k + 1])];
                let want_s = hexf(f[k + 2]);
                let want_t = hexf(f[k + 3]);
                let (mut p, mut s, mut t) = ([0.0; 2], 0.0, 0.0);
                let code = compute_segment_intersection(&a, &b, &c, &e, &mut p, &mut s, &mut t);
                assert_eq!((code as i64, p.map(f64::to_bits), s.to_bits(), t.to_bits()), (want_code, want_p.map(f64::to_bits), want_s.to_bits(), want_t.to_bits()), "line {ln}: compute_segment_intersection");
                // R1050: the cases where the pin's t (one FNMADD over a plain inner fmadd) differs
                // in its sign of zero from a build that folds the inner sum's negation as well
                let denom = c[0].mul_add(a[1] - b[1], e[0].mul_add(b[1] - a[1], a[0].mul_add(e[1] - c[1], b[0] * (c[1] - e[1]))));
                if denom != 0.0 {
                    let folded_inner = (-a[0]).mul_add(c[1] - b[1], -(b[0] * (a[1] - c[1])));
                    let folded = (-c[0]).mul_add(b[1] - a[1], folded_inner) / denom;
                    if folded.to_bits() != want_t.to_bits() {
                        *counts.entry("segint t sign-of-zero cases".into()).or_default() += 1;
                    }
                }
                *codes.entry(("segint".into(), want_code)).or_default() += 1;
            }
            _ => panic!("line {ln}: tag {tag}"),
        }
        *counts.entry(tag.to_string()).or_default() += 1;
    }
    eprintln!("mcut math: {counts:?}; result codes {codes:?}");
    assert!(counts.values().sum::<usize>() >= 4000);
    // the exact-zero block of the generator (R1050) must keep discriminating the two shapes
    assert_eq!(counts.get("segint t sign-of-zero cases").copied(), Some(47));
}
