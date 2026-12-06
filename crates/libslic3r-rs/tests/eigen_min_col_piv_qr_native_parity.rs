//! crates/eigen-min qr/col_piv_householder_qr.rs (and core/inner_product.rs `dot_f64`) against Eigen 5.0.1
//! (tests/data/eigen_min_col_piv_qr/gen.cpp, built with the engine's flags):
//! - 1,000 cases of Measure.cpp 807-814 `intersection_plane_plane`: b = (o1.dot(n1), o2.dot(n2)) and
//!   `m.colPivHouseholderQr().solve(b)` on the 2x3 matrix of two plane normals, `n1.cross(n2)` and its
//!   `normalized()` (geometry/ortho_methods.rs `cross3`);
//! - 700 general solves (2x2, 2x3, 3x2, 3x3, 4x3, 3x4, 5x5; every third one rank-deficient).
//! Every value bit for bit.
use eigen_min::core::inner_product::dot_f64;
use eigen_min::geometry::ortho_methods::cross3;
use eigen_min::qr::col_piv_householder_qr::ColPivHouseholderQrF64;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}
fn d(v: f64) -> String {
    format!("{:016x}", v.to_bits())
}

#[test]
fn eigen_min_col_piv_qr_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_min_col_piv_qr/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut p_rows, mut p_bad_b, mut p_bad_x, mut g_rows, mut g_bad, mut shown) = (0, 0, 0, 0, 0, 0);
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" ->").expect("arrow");
        let want: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let mut t = lhs.split_ascii_whitespace();
        match t.next() {
            Some("P") => {
                p_rows += 1;
                let v: Vec<f64> = t.map(hd).collect();
                let (n1, n2, o1, o2) = (&v[0..3], &v[3..6], &v[6..9], &v[9..12]);
                let b = [dot_f64(o1, n1), dot_f64(o2, n2)];
                // the 2x3 matrix, column-major
                let m = [n1[0], n2[0], n1[1], n2[1], n1[2], n2[2]];
                let x = ColPivHouseholderQrF64::new(2, 3, &m).solve(&b);
                if [d(b[0]), d(b[1])] != [want[0], want[1]] {
                    p_bad_b += 1;
                }
                let mut got: Vec<String> = x.iter().map(|&v| d(v)).collect();
                // n1.cross(n2) (OrthoMethods.h) and `.normalized()` (squaredNorm (a0^2 + a1^2) + a2^2, then a division)
                let cr = cross3(&[n1[0], n1[1], n1[2]], &[n2[0], n2[1], n2[2]]);
                got.extend(cr.iter().map(|&v| d(v)));
                let z = (cr[0] * cr[0] + cr[1] * cr[1]) + cr[2] * cr[2];
                let s = z.sqrt();
                got.extend(cr.iter().map(|&v| d(if z > 0.0 { v / s } else { v })));
                if got[..] != want[2..] {
                    p_bad_x += 1;
                    if shown < 5 {
                        shown += 1;
                        eprintln!("P row {p_rows}: got {got:?} want {:?}", &want[2..]);
                    }
                }
            }
            Some("G") => {
                g_rows += 1;
                let r: usize = t.next().unwrap().parse().unwrap();
                let k: usize = t.next().unwrap().parse().unwrap();
                let v: Vec<f64> = t.map(hd).collect();
                let x = ColPivHouseholderQrF64::new(r, k, &v[..r * k]).solve(&v[r * k..]);
                let got: Vec<String> = x.iter().map(|&v| d(v)).collect();
                if got[..] != want[..] {
                    g_bad += 1;
                    if shown < 10 {
                        shown += 1;
                        eprintln!("G row {g_rows} ({r}x{k}): got {got:?} want {want:?}");
                    }
                }
            }
            _ => panic!("bad line"),
        }
    }
    eprintln!(
        "intersection_plane_plane: b {} of {p_rows}, x {} of {p_rows} equal; general solves {} of {g_rows} equal",
        p_rows - p_bad_b,
        p_rows - p_bad_x,
        g_rows - g_bad
    );
    assert_eq!((p_rows, g_rows), (1000, 700));
    assert_eq!((p_bad_b, p_bad_x, g_bad), (0, 0, 0), "eigen-min ColPivHouseholderQR differs from Eigen");
}
