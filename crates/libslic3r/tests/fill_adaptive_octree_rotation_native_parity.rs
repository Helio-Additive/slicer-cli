//! fill/fill_adaptive.rs, the octree's rotation under the faithful gate EIGEN_MIN_FILL_ADAPTIVE_PIN, against the pin
//! (tests/data/fill_adaptive_octree_rotation/gen.cpp, FillAdaptive.cpp 404-415, 1463, 1504, 1510-1512):
//! `transform_to_world().toRotationMatrix()`, `transform_to_octree() * Vec3d(0, 0, 1)` and `rot * center` for 2,000
//! centers, bit for bit. Also counts what the =0 arm (nalgebra's UnitQuaternion) gives.
use libslic3r::fill::fill_adaptive::{mat3_mul_vec_eigen, quaternion_transform_vector, transform_to_octree, transform_to_octree_eigen, transform_to_world, transform_to_world_eigen};
use libslic3r::geometry::Vec3d;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

#[test]
fn fill_adaptive_octree_rotation_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/fill_adaptive_octree_rotation/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let m = transform_to_world_eigen().to_rotation_matrix();
    let rot = nalgebra::Matrix3::new(m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]);
    let rot_nalgebra = transform_to_world().to_rotation_matrix().into_inner();
    let (mut bad, mut bad_nalgebra, mut rows) = (0usize, 0usize, 0usize);
    for line in text.lines() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        match t[0] {
            "R" => {
                let want: Vec<u64> = t[1..].iter().map(|s| hd(s).to_bits()).collect();
                let got: Vec<u64> = (0..3).flat_map(|i| (0..3).map(move |j| (i, j))).map(|(i, j)| m[i][j].to_bits()).collect();
                assert_eq!(got, want, "toRotationMatrix");
                let got_n: Vec<u64> = (0..3).flat_map(|i| (0..3).map(move |j| (i, j))).map(|(i, j)| rot_nalgebra[(i, j)].to_bits()).collect();
                eprintln!("toRotationMatrix: eigen-min equal; nalgebra arm equal: {}", got_n == want);
            }
            "U" => {
                let want: Vec<u64> = t[1..].iter().map(|s| hd(s).to_bits()).collect();
                let u = quaternion_transform_vector(&transform_to_octree_eigen(), [0.0, 0.0, 1.0]);
                assert_eq!(u.iter().map(|v| v.to_bits()).collect::<Vec<_>>(), want, "transform_to_octree() * (0, 0, 1)");
                let un = transform_to_octree() * nalgebra::Vector3::new(0.0, 0.0, 1.0);
                eprintln!("up vector: eigen-min equal; nalgebra arm equal: {}", [un.x, un.y, un.z].iter().map(|v| v.to_bits()).collect::<Vec<_>>() == want);
            }
            "P" => {
                rows += 1;
                let v: Vec<f64> = t[1..4].iter().map(|s| hd(s)).collect();
                let want: Vec<u64> = t[5..8].iter().map(|s| hd(s).to_bits()).collect();
                let q = mat3_mul_vec_eigen(&rot, Vec3d::new(v[0], v[1], v[2]));
                if [q.x.to_bits(), q.y.to_bits(), q.z.to_bits()] != want[..] {
                    bad += 1;
                }
                let qn = rot * nalgebra::Vector3::new(v[0], v[1], v[2]);
                if [qn.x.to_bits(), qn.y.to_bits(), qn.z.to_bits()] != want[..] {
                    bad_nalgebra += 1;
                }
            }
            _ => panic!("bad line"),
        }
    }
    eprintln!("rot * center: eigen-min {} of {rows} equal; nalgebra arm {} of {rows}", rows - bad, rows - bad_nalgebra);
    assert_eq!(rows, 2000);
    assert_eq!(bad, 0);
}
