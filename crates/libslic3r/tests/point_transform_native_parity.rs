//! geometry/point.rs `transform` (Point.cpp 29-46, `dst = t * src.colwise().homogeneous()` over a 3 x n MatrixXd)
//! against the pin's (tests/data/point_transform/gen.cpp): 600 random affine transforms with 1 to 20 points each,
//! every transformed coordinate bit for bit (rows 0 and 1 a packet, fma(m2, p2, fma(m1, p1, m0 * p0)), row 2 alone,
//! m0 * p0 + (m1 * p1 + m2 * p2), then the translation added).
use libslic3r::geometry::{transform, Point3F, Transform3D};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn point_transform_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/point_transform/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let tk: Vec<&str> = row.split_ascii_whitespace().collect();
        assert_eq!(tk[0], "T");
        let n: usize = tk[1].parse().unwrap();
        let v: Vec<f64> = tk[2..].iter().map(|x| hd(x)).collect();
        assert_eq!(v.len(), 12 + 6 * n);
        let mut t = Transform3D::identity();
        for r in 0..3 {
            for c in 0..4 {
                t.set(r, c, v[4 * r + c]);
            }
        }
        let pts: Vec<Point3F> = (0..n).map(|k| Point3F::new(v[12 + 3 * k], v[13 + 3 * k], v[14 + 3 * k])).collect();
        let out = transform(&pts, &t);
        let got: Vec<u64> = out.iter().flat_map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]).collect();
        let want: Vec<u64> = v[12 + 3 * n..].iter().map(|x| x.to_bits()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            first.get_or_insert(format!("line {}: got {:x?} want {:x?}", ln + 1, got, want));
        }
    }
    eprintln!("point_transform: {cases} transforms, {bad} differ");
    assert_eq!(cases, 600);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
