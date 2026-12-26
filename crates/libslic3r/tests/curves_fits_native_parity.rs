//! geometry/curves.rs fit_polynomial, fit_linear_spline and fit_catmul_rom_spline, PolynomialCurve::get_fitted_value
//! and PiecewiseFittedCurve::get_fitted_value against Geometry/Curves.hpp of the pin (tests/data/curves_fits/gen.cpp):
//! 400 sets of 8 to 37 weighted 2D float observations, polynomial orders 1 to 3, 2 to 6 segments, endpoints level of
//! freedom 0 and 1; coefficients and fitted values as float bits.
use libslic3r::geometry::bicubic::{CubicCatmulRomKernel, LinearKernel};
use libslic3r::geometry::curves::{fit_catmul_rom_spline, fit_linear_spline, fit_polynomial};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).unwrap())
}

fn pm(out: &mut String, m: &nalgebra::DMatrix<f32>) {
    out.push_str(&format!(" {} {}", m.nrows(), m.ncols()));
    for r in 0..m.nrows() {
        for c in 0..m.ncols() {
            out.push_str(&format!(" {:08x}", m[(r, c)].to_bits()));
        }
    }
}

#[test]
fn curves_fits_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/curves_fits/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    // fits differing in: fit_polynomial, fit_linear_spline, fit_catmul_rom_spline, the fitted values
    let mut section_bad = [0usize; 4];
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let n: usize = t[0].parse().unwrap();
        let (order, segs, eflf): (usize, usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap(), t[3].parse().unwrap());
        let mut obs = Vec::new();
        let mut pts = Vec::new();
        let mut w = Vec::new();
        for i in 0..n {
            obs.push(vec![hf(t[4 + 4 * i]), hf(t[5 + 4 * i])]);
            pts.push(hf(t[6 + 4 * i]));
            w.push(hf(t[7 + 4 * i]));
        }
        let mut got = String::new();
        let poly = fit_polynomial(&obs, &pts, &w, order, 2);
        pm(&mut got, &poly.coefficients);
        let poly_end = got.split_ascii_whitespace().count();
        let lin = fit_linear_spline(&obs, &pts, &w, segs, eflf, 2);
        pm(&mut got, &lin.coefficients);
        got.push_str(&format!(" {:08x} {:08x}", lin.start.to_bits(), lin.segment_size.to_bits()));
        let lin_end = got.split_ascii_whitespace().count();
        let cr = fit_catmul_rom_spline(&obs, &pts, &w, segs, eflf, 2);
        pm(&mut got, &cr.coefficients);
        got.push_str(&format!(" {:08x} {:08x}", cr.start.to_bits(), cr.segment_size.to_bits()));
        let cr_end = got.split_ascii_whitespace().count();
        // the query points are the generator's: read them back from the expected row (every 7 values at the end)
        let r: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let base = got.split_ascii_whitespace().count();
        for k in 0..5 {
            let q = hf(r[base + 7 * k]);
            let a = poly.get_fitted_value(q);
            let b = lin.get_fitted_value::<LinearKernel>(q);
            let d = cr.get_fitted_value::<CubicCatmulRomKernel>(q);
            got.push_str(&format!(
                " {:08x} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x}",
                q.to_bits(),
                a[0].to_bits(),
                a[1].to_bits(),
                b[0].to_bits(),
                b[1].to_bits(),
                d[0].to_bits(),
                d[1].to_bits()
            ));
        }
        {
            let g: Vec<&str> = got.split_ascii_whitespace().collect();
            for (s, (a, b)) in [(0, poly_end), (poly_end, lin_end), (lin_end, cr_end), (cr_end, g.len())].iter().enumerate() {
                if g.get(*a..*b) != r.get(*a..*b) {
                    section_bad[s] += 1;
                }
            }
        }
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                let g: Vec<&str> = got.split_ascii_whitespace().collect();
                let k = g.iter().zip(r.iter()).position(|(x, y)| x != y).unwrap_or(0);
                first.push(format!("case {cases}: first differing field {k} of {}: want {} got {}", r.len(), r.get(k).unwrap_or(&"?"), g.get(k).unwrap_or(&"?")));
            }
        }
    }
    eprintln!(
        "curves fits: {cases} cases, {bad} differing (fit_polynomial {}, fit_linear_spline {}, fit_catmul_rom_spline {}, fitted values {})",
        section_bad[0], section_bad[1], section_bad[2], section_bad[3]
    );
    assert_eq!(cases, 400);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
