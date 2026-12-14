//! eigen-min core/matrix.rs (`MatrixXd`, its product with a fixed-size 3x3 as the product's evaluator evaluates it,
//! and the column inner products), core/diagonal_matrix.rs (`DiagonalMatrix`, `asDiagonal`) and geometry/scaling.rs (`Scaling`) against
//! Eigen 5.0.1 compiled with the engine's flags (tests/data/eigen_scaling_product/gen.cpp), as Geometry.cpp's
//! `Transformation::volume_to_bed_transformation` (Geometry.cpp 645-674) and TransformationSVD (Geometry.cpp 750,
//! 756) write them: 3,000 cases of `(R * Scaling(v) * V).inverse().transpose()`, `auto qs = pts * ...` with
//! `pts` an n x 3 MatrixXd (n = 1..13) and `pts.col(i).dot(qs.col(i)) / pts.col(i).dot(pts.col(i))`, and 1,000
//! cases of `m0 * DiagonalMatrix(a, b, c)`, `DiagonalMatrix(a, b, c) * m0` and `v.asDiagonal()`, bit for bit.
use eigen_min::core::diagonal_matrix::{as_diagonal, DiagonalMatrix};
use eigen_min::core::matrix::{Matrix3d, MatrixXd};
use eigen_min::core::product_evaluators::mat3_mul;
use eigen_min::geometry::quaternion::Quaterniond;
use eigen_min::geometry::scaling::scaling;
use eigen_min::lu::inverse_impl::compute_inverse_size3;
use std::io::Read;

fn hd(s: &str) -> u64 {
    u64::from_str_radix(s, 16).expect("hex")
}

/// gen.cpp's `Rng` (splitmix64).
struct Rng {
    s: u64,
}

impl Rng {
    fn next(&mut self) -> u64 {
        self.s = self.s.wrapping_add(0x9e3779b97f4a7c15);
        let mut z = self.s;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        z ^ (z >> 31)
    }
    // `lo + (hi - lo) * x`, contracted by clang to fma(hi - lo, x, lo)
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        (hi - lo).mul_add((self.next() >> 11) as f64 * (1.0 / 9007199254740992.0), lo)
    }
    fn coord(&mut self, lo: f64, hi: f64) -> f64 {
        let k = self.next() % 8;
        if k == 0 {
            return 0.0;
        }
        if k == 1 {
            return ((self.next() % 41) as i64 - 20) as f64;
        }
        self.range(lo, hi)
    }
}

fn rand_m3(r: &mut Rng, family: u64) -> Matrix3d {
    let mut m = [[0.0; 3]; 3];
    if family == 0 {
        for row in m.iter_mut() {
            for x in row.iter_mut() {
                *x = r.range(-2.0, 2.0);
            }
        }
    } else {
        let mut a = [0.0; 3];
        for x in a.iter_mut() {
            // `q * (pi / 2) + d`, contracted to fma(q, pi / 2, d)
            let q = (r.next() % 4) as i32 as f64;
            let d = if r.next() % 3 == 0 { r.range(-1e-3, 1e-3) } else { 0.0 };
            *x = q.mul_add(3.14159265358979323846 / 2.0, d);
        }
        let qz = Quaterniond::from_angle_axis(a[2], &[0.0, 0.0, 1.0]);
        let qy = Quaterniond::from_angle_axis(a[1], &[0.0, 1.0, 0.0]);
        let qx = Quaterniond::from_angle_axis(a[0], &[1.0, 0.0, 0.0]);
        m = qz.mul(&qy).mul(&qx).to_rotation_matrix();
    }
    m
}

fn bits9(m: &Matrix3d) -> Vec<u64> {
    m.iter().flat_map(|r| r.iter().map(|v| v.to_bits())).collect()
}

#[test]
fn eigen_scaling_product_matches_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_scaling_product/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut lines = text.lines();
    let mut r = Rng { s: 0x5ca1ab1e2024 };
    let (mut s_bad, mut d_bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for c in 0..3000 {
        let n = 1 + (r.next() % 13) as usize;
        let fam = r.next() % 2;
        let rm = rand_m3(&mut r, fam);
        let vm = rand_m3(&mut r, fam);
        let mut v = [0.0; 3];
        for x in v.iter_mut() {
            let s = r.range(0.05, 8.0);
            *x = if r.next() % 4 == 0 { -s } else { s };
        }
        let mut pts = MatrixXd::new(n, 3);
        for i in 0..n {
            for j in 0..3 {
                let x = r.coord(-60.0, 60.0);
                pts.set(i, j, x);
            }
        }
        // Geometry.cpp 666-670
        let p = mat3_mul(&scaling(v).mul_from_left(&rm), &vm);
        let inv = compute_inverse_size3(&p);
        let mut it = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                it[i][j] = inv[j][i];
            }
        }
        let qs = pts.product3(&it);
        assert_eq!((pts.rows(), pts.cols(), qs.rows(), qs.cols()), (n, 3, n, 3));
        let mut got: Vec<u64> = bits9(&it);
        let (mut d1, mut d2) = ([0.0; 3], [0.0; 3]);
        for i in 0..3 {
            d1[i] = pts.col_dot(i, &qs, i);
            d2[i] = pts.col_dot(i, &pts, i);
        }
        got.extend(d1.iter().map(|x| x.to_bits()));
        got.extend(d2.iter().map(|x| x.to_bits()));
        got.extend((0..3).map(|i| (d1[i] / d2[i]).to_bits()));
        let line = lines.next().expect("S line");
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        assert_eq!((t[0], t[1].parse::<usize>().unwrap()), ("S", n), "case {c}");
        let want: Vec<u64> = t[2..].iter().map(|x| hd(x)).collect();
        if got != want {
            s_bad += 1;
            if first.is_none() {
                first = Some(format!("S case {c} n {n}: got {:x?} want {:x?}", got, want));
            }
        }
    }
    for c in 0..1000usize {
        let m = rand_m3(&mut r, 0);
        let k = r.range(0.1, 50.0);
        let mut m0 = m;
        for row in m0.iter_mut() {
            for x in row.iter_mut() {
                *x *= k;
            }
        }
        let a = if c % 4 == 0 { -1.0 } else { r.range(-3.0, 3.0) };
        let b = if c % 4 == 0 { 1.0 } else { r.range(-3.0, 3.0) };
        let cc = if c % 4 == 0 { 1.0 } else { r.range(-3.0, 3.0) };
        let d = DiagonalMatrix::from_xyz(a, b, cc);
        assert_eq!(d.diagonal(), DiagonalMatrix::new([a, b, cc]).diagonal());
        let mut got = bits9(&d.mul_from_left(&m0));
        got.extend(bits9(&d.mul(&m0)));
        got.extend(bits9(&as_diagonal([a, b, cc]).to_dense()));
        let line = lines.next().expect("D line");
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        assert_eq!(t[0], "D");
        let want: Vec<u64> = t[1..].iter().map(|x| hd(x)).collect();
        if got != want {
            d_bad += 1;
            if first.is_none() {
                first = Some(format!("D case {c}: got {:x?} want {:x?}", got, want));
            }
        }
    }
    assert!(lines.next().is_none());
    eprintln!("eigen_scaling_product: S 3000 cases, {s_bad} differ; D 1000 cases, {d_bad} differ");
    assert_eq!((s_bad, d_bad), (0, 0), "{}", first.unwrap_or_default());
}
