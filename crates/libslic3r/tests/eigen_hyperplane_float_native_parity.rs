//! eigen-min geometry/hyperplane.rs `Hyperplane3f`, geometry/parametrized_line.rs `ParametrizedLine3f` and
//! geometry/quaternion.rs `Quaternionf` (`setFromTwoVectors(UnitZ, n)`, `q * p`) against Eigen 5.0.1 compiled with
//! the engine's flags as SLA/Hollowing.cpp 154-262 uses them (tests/data/eigen_hyperplane_float/gen.cpp): every
//! float bit for bit, per method.
use eigen_min::geometry::hyperplane::Hyperplane3f;
use eigen_min::geometry::parametrized_line::ParametrizedLine3f;
use eigen_min::geometry::quaternion::Quaternionf;
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn eigen_float_hyperplane_line_and_quaternion_match_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_hyperplane_float/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let names = [
        "offset", "signed", "proj", "proj", "proj", "sqdist", "lproj", "lproj", "lproj", "pointAt", "pointAt", "pointAt", "lparam", "lpt", "lpt", "lpt", "quat",
        "quat", "quat", "quat", "q*p+e", "q*p+e", "q*p+e",
    ];
    let mut bad = std::collections::BTreeMap::<&str, usize>::new();
    let mut n_rows = 0usize;
    let mut svd = 0usize;
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        assert_eq!(t[0], "P");
        let v = |o: usize| -> [f32; 3] { [hf(t[o]), hf(t[o + 1]), hf(t[o + 2])] };
        n_rows += 1;
        let (n, e, p, o, d, tt) = (v(1), v(4), v(7), v(10), v(13), hf(t[16]));
        if n[2] < -1.0 + 1e-5 {
            svd += 1;
        }
        let h = Hyperplane3f::new(&n, &e);
        let l = ParametrizedLine3f::new(&o, &d);
        let pr = h.projection(&p);
        let lp = l.projection(&p);
        let at = l.point_at(tt);
        let ip = l.intersection_point(&h);
        let q = Quaternionf::set_from_two_vectors(&[0.0, 0.0, 1.0], &n);
        let qp = q.mul_vec(&p);
        let got = [
            h.offset,
            h.signed_distance(&p),
            pr[0], pr[1], pr[2],
            l.squared_distance(&p),
            lp[0], lp[1], lp[2],
            at[0], at[1], at[2],
            l.intersection_parameter(&h),
            ip[0], ip[1], ip[2],
            q.x, q.y, q.z, q.w,
            qp[0] + e[0], qp[1] + e[1], qp[2] + e[2],
        ];
        let want: Vec<f32> = t[18..41].iter().map(|s| hf(s)).collect();
        assert_eq!(want.len(), got.len());
        for k in 0..got.len() {
            // a NaN compares by being a NaN (0 / 0 of a line parallel to the plane): its payload is the CPU's
            let same = got[k].to_bits() == want[k].to_bits() || (got[k].is_nan() && want[k].is_nan());
            if !same {
                *bad.entry(names[k]).or_default() += 1;
                first.get_or_insert(format!("line {}: {} got {:08x} want {:08x}", ln + 1, names[k], got[k].to_bits(), want[k].to_bits()));
            }
        }
    }
    eprintln!("eigen float hyperplane: {n_rows} rows ({svd} normals straight down within the precision), differing: {bad:?}");
    assert_eq!(n_rows, 6000);
    assert!(bad.is_empty(), "{}", first.unwrap_or_default());
}
