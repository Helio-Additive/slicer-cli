//! `compute_intersection_points` over `Arr_segment_traits_2<Epeck>` against CGAL 5.4's
//! (tests/data/surface_sweep_2/gen.cpp): every output point, in order, with its exact
//! coordinates, with and without `report_endpoints`.

use cgal_min::arr_segment_traits_2::Arr_segment_2;
use cgal_min::exact_predicates_exact_constructions_kernel::Point_2;
use cgal_min::gmpq::Gmpq;
use cgal_min::mpzf::Mpzf;
use cgal_min::surface_sweep_2_algorithms::compute_intersection_points;
use std::io::Read;

fn hex_f64(s: &str) -> f64 {
    let (neg, s) = match s.strip_prefix('-') {
        Some(r) => (true, r),
        None => (false, s),
    };
    let s = s.strip_prefix("0x").expect("hex float");
    let (mant, exp) = s.split_once('p').expect("exponent");
    let exp: i32 = exp.parse().expect("exponent value");
    let (int_part, frac_part) = mant.split_once('.').unwrap_or((mant, ""));
    let mut v: f64 = u64::from_str_radix(int_part, 16).expect("int part") as f64;
    let mut scale = 1.0 / 16.0;
    for c in frac_part.chars() {
        v += c.to_digit(16).expect("hex digit") as f64 * scale;
        scale /= 16.0;
    }
    let r = v * 2f64.powi(exp);
    if neg {
        -r
    } else {
        r
    }
}

fn dec_mpzf(s: &str) -> Mpzf {
    let (neg, digits) = match s.strip_prefix('-') {
        Some(r) => (true, r),
        None => (false, s),
    };
    let ten = Mpzf::from_f64(10.0);
    let mut v = Mpzf::zero();
    for c in digits.chars() {
        v = v.mul(&ten).add(&Mpzf::from_f64(c.to_digit(10).expect("decimal digit") as f64));
    }
    if neg {
        Mpzf::zero().sub(&v)
    } else {
        v
    }
}

fn rational(s: &str) -> Gmpq {
    match s.split_once('/') {
        Some((n, d)) => Gmpq::from_num_den(dec_mpzf(n), dec_mpzf(d)),
        None => Gmpq::from_num_den(dec_mpzf(s), Mpzf::from_f64(1.0)),
    }
}

#[test]
fn compute_intersection_points_matches_cgal() {
    let default_path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/surface_sweep_2/vectors.txt.gz");
    let path = std::env::var("SS2_VECTORS").unwrap_or(default_path.to_string());
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut cases, mut points, mut nonempty) = (0usize, 0usize, 0usize);
    while let Some(line) = lines.next() {
        let n: usize = line.strip_prefix("case ").expect("case line").parse().expect("count");
        let mut curves = Vec::with_capacity(n);
        for _ in 0..n {
            let f: Vec<f64> = lines.next().unwrap().split_whitespace().skip(1).map(hex_f64).collect();
            curves.push(Arr_segment_2::new(Point_2::new(f[0], f[1]), Point_2::new(f[2], f[3])));
        }
        for report_endpoints in [false, true] {
            let hdr: Vec<usize> = lines.next().unwrap().split_whitespace().skip(1).map(|x| x.parse().unwrap()).collect();
            assert_eq!(hdr[0], report_endpoints as usize);
            let mut out = Vec::new();
            compute_intersection_points(&curves, report_endpoints, &mut out);
            let expected: Vec<String> = (0..hdr[1]).map(|_| lines.next().unwrap().to_string()).collect();
            if out.len() != hdr[1] && std::env::var("SS2_DIAG").is_ok() {
                for (i, p) in out.iter().enumerate() {
                    let found = expected.iter().position(|l| { let (xs, ys) = l.split_once(' ').unwrap(); Gmpq::equal(p.x(), &rational(xs)) && Gmpq::equal(p.y(), &rational(ys)) });
                    let dup = out[..i].iter().any(|q| Gmpq::equal(p.x(), q.x()) && Gmpq::equal(p.y(), q.y()));
                    let mut ends = 0; let mut interior = 0;
                    for c in &curves {
                        use cgal_min::exact_predicates_exact_constructions_kernel as k;
                        if k::equal_2(c.source(), p) || k::equal_2(c.target(), p) { ends += 1; }
                        else if k::orientation_2(c.source(), c.target(), p) == cgal_min::r#enum::Sign::ZERO && k::compare_xy_2(c.left(), p) == cgal_min::r#enum::Sign::NEGATIVE && k::compare_xy_2(p, c.right()) == cgal_min::r#enum::Sign::NEGATIVE { interior += 1; }
                    }
                    eprintln!("rust {i}: cgal index {found:?} dup {dup} ends {ends} interior {interior}");
                }
                for c in &curves { eprintln!("seg {:?}", c); }
            }
            assert_eq!(out.len(), hdr[1], "case {cases} report_endpoints {report_endpoints}: number of points");
            for (i, p) in out.iter().enumerate() {
                let l = &expected[i];
                let (xs, ys) = l.split_once(' ').unwrap();
                assert!(Gmpq::equal(p.x(), &rational(xs)) && Gmpq::equal(p.y(), &rational(ys)), "case {cases} report_endpoints {report_endpoints}: point {i} differs (CGAL {l})");
            }
            if !report_endpoints {
                points += out.len();
                nonempty += (!out.is_empty()) as usize;
            }
        }
        cases += 1;
    }
    println!("{cases} cases, {points} intersection points ({nonempty} cases with some), all equal");
    if std::env::var("SS2_VECTORS").is_err() {
        assert_eq!(cases, 260);
    }
}

/// Diagnostics: `SS2_FILE=<file of "x0 y0 x1 y1" hex-float lines>` prints the port's points.
#[test]
fn compute_intersection_points_of_file() {
    let Ok(path) = std::env::var("SS2_FILE") else { return };
    let text = std::fs::read_to_string(path).expect("file");
    let mut curves = Vec::new();
    for l in text.lines() {
        let f: Vec<f64> = l.split_whitespace().map(hex_f64).collect();
        if f.len() == 4 && !(f[0] == f[2] && f[1] == f[3]) {
            curves.push(Arr_segment_2::new(Point_2::new(f[0], f[1]), Point_2::new(f[2], f[3])));
        }
    }
    let mut out = Vec::new();
    compute_intersection_points(&curves, false, &mut out);
    println!("RUSTCOUNT {}", out.len());
}
