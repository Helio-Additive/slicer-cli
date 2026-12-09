//! The fixed-size vector types as libslic3r writes them, through eigen-min, against Eigen 5.0.1 compiled with the
//! engine's flags (tests/data/eigen_fixed_vectors/gen.cpp), bit for bit: `Eigen::Vector2f(0, r)` rotated by a
//! `Rotation2Df` (TriangleMesh.cpp 1038-1042 its_make_cylinder, 1323-1329 / 1376 / 1391 its_make_snap; geometry/
//! rotation_2d.rs `Rotation2Df::mul_vec`), `Eigen::Vector2d(0, r)` rotated by a `Rotation2Dd` (SLA/SupportTreeMesher.cpp
//! 45 / 61) and the `Eigen::Vector3f` bounding box of MeshDiagnostics.cpp 102-109 (plugins/matrix_cwise_binary_ops.rs
//! `cwise_min3` / `cwise_max3` over the vertices, then the cast to double).
use eigen_min::geometry::rotation_2d::{Rotation2Dd, Rotation2Df};
use eigen_min::plugins::matrix_cwise_binary_ops::{cwise_max3, cwise_min3};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

/// TriangleMesh.cpp 1038 (`i == 0`: `Eigen::Rotation2Df(0.f) * Eigen::Vector2f(0, r)`) and 1042.
fn cylinder_point(r: f64, angle_step: f64, i: usize) -> [f32; 2] {
    if i == 0 {
        return Rotation2Df::new(0.0).mul_vec(&[0.0, r as f32]);
    }
    Rotation2Df::new((angle_step * i as f64) as f32).mul_vec(&[0.0, r as f32])
}

/// SupportTreeMesher.cpp 44 `std::sqrt(std::abs(rho*rho - z*z))`: a plain C expression, which the pin's clang contracts
/// into `fma(rho, rho, -(z * z))` (the unfused form differs in 320 of these 1,000 cases, `fma(-z, z, rho * rho)` in 325).
fn sphere_radius(rho: f64, z: f64) -> f64 {
    rho.mul_add(rho, -(z * z)).abs().sqrt()
}

#[test]
fn eigen_fixed_vectors_match_eigen() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_fixed_vectors/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = [0usize; 4];
    let mut bad = 0usize;
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let (kind, got, want): (usize, Vec<u64>, Vec<u64>) = match t[0] {
            "C" => {
                let p = cylinder_point(hd(t[1]), hd(t[2]), t[3].parse().unwrap());
                (0, p.iter().map(|v| v.to_bits() as u64).collect(), t[4..6].iter().map(|s| hf(s).to_bits() as u64).collect())
            }
            "S" => {
                let vec = [0.0_f32, hf(t[1])];
                let p = Rotation2Df::new(hf(t[2])).mul_vec(&vec);
                (1, p.iter().map(|v| v.to_bits() as u64).collect(), t[3..5].iter().map(|s| hf(s).to_bits() as u64).collect())
            }
            "D" => {
                let (rho, z) = (hd(t[1]), hd(t[2]));
                let r = sphere_radius(rho, z);
                let b = Rotation2Dd::new(hd(t[3])).mul_vec(&[0.0, r]);
                (2, b.iter().map(|v| v.to_bits()).collect(), t[4..6].iter().map(|s| hd(s).to_bits()).collect())
            }
            "B" => {
                let n: usize = t[1].parse().unwrap();
                let vs: Vec<[f32; 3]> = (0..n).map(|k| [hf(t[2 + 3 * k]), hf(t[3 + 3 * k]), hf(t[4 + 3 * k])]).collect();
                let mut bmin_f = vs[0];
                let mut bmax_f = bmin_f;
                for v in &vs {
                    bmin_f = cwise_min3(&bmin_f, v);
                    bmax_f = cwise_max3(&bmax_f, v);
                }
                let got = bmin_f.iter().chain(bmax_f.iter()).map(|&v| (v as f64).to_bits()).collect();
                (3, got, t[2 + 3 * n..].iter().map(|s| hd(s).to_bits()).collect())
            }
            other => panic!("line {}: kind {other}", ln + 1),
        };
        counts[kind] += 1;
        if got != want {
            bad += 1;
            first.get_or_insert(format!("line {} ({}): got {:x?} want {:x?}", ln + 1, t[0], got, want));
        }
    }
    eprintln!("eigen fixed vectors: cylinder {} snap {} sphere {} bbox {}, {bad} differ", counts[0], counts[1], counts[2], counts[3]);
    assert_eq!(counts, [1000; 4]);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
