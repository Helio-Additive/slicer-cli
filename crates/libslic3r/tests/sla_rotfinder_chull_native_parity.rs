//! SLA/Rotfinder.cpp against the pin's own translation unit (tests/data/sla_rotfinder_chull/gen.cpp):
//! - Q: `Eigen::Quaternionf{}.FromTwoVectors(normal, DOWN)` (227 / 451; crates/eigen-min Quaternionf, with the 2x3
//!   JacobiSVD of nearly opposite vectors), the float matrix of `Transform3f::Identity() * q` and `from_transform3f`
//!   of it (190-194), on 4,000 normals (random, the axes, straight up, nearly up and down, horizontal);
//! - T: `to_transform3f(rot)` (181-188, two `Eigen::AngleAxisf` rotations) on 3,000 rotations;
//! - C: `get_chull_rotations(mesh, max_count)` (205-253) on 300 meshes (boxes, prisms, cylinders, cones, pyramids,
//!   spheres; turned, merged in pairs, with vertices pushed slightly off), through `convex_hull_3d` (qhull "Qt").
//! Every float and double bit for bit.
use libslic3r::model::ModelMesh;
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::sla::rotfinder::{face_down_rotation, from_transform3f, get_chull_rotations, to_transform3f};
use libslic3r::triangle_mesh::{Vec3f, Vec3i};
use std::io::Read;

fn f(hex: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(hex, 16).expect("float bits"))
}
fn d(hex: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(hex, 16).expect("double bits"))
}
fn mat(t: &nalgebra::Matrix4<f32>) -> String {
    let mut s = String::new();
    for r in 0..4 {
        for c in 0..4 {
            s += &format!(" {:08x}", t[(r, c)].to_bits());
        }
    }
    s
}

#[test]
fn sla_rotfinder_chull_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sla_rotfinder_chull/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut nq, mut nt, mut nc) = (0usize, 0usize, 0usize);
    let (mut bad_q, mut bad_m, mut bad_r, mut bad_t, mut bad_c) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut svd = 0usize;
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        match t[0] {
            "Q" => {
                nq += 1;
                let n = Vec3f::new(f(t[1]), f(t[2]), f(t[3]));
                if n.z > 1.0 - 1e-5 {
                    svd += 1;
                }
                let want: Vec<&str> = rhs.split(" |").collect();
                let (q, tr) = face_down_rotation(&n);
                let gq: String = q.iter().map(|v| format!(" {:08x}", v.to_bits())).collect();
                let rot = from_transform3f(&tr);
                let gr = format!(" {:016x} {:016x}", rot[0].to_bits(), rot[1].to_bits());
                if gq != want[0] {
                    bad_q += 1;
                    first.get_or_insert(format!("line {} Q quaternion: got{gq} want{}", ln + 1, want[0]));
                }
                if mat(&tr) != want[1] {
                    bad_m += 1;
                    first.get_or_insert(format!("line {} Q matrix: got{} want{}", ln + 1, mat(&tr), want[1]));
                }
                if gr != want[2] {
                    bad_r += 1;
                    first.get_or_insert(format!("line {} Q rotation: got{gr} want{}", ln + 1, want[2]));
                }
            }
            "T" => {
                nt += 1;
                let tr = to_transform3f(&[d(t[1]), d(t[2])]);
                if mat(&tr) != rhs {
                    bad_t += 1;
                    first.get_or_insert(format!("line {} T: got{} want{rhs}", ln + 1, mat(&tr)));
                }
            }
            "C" => {
                nc += 1;
                let max_count: usize = t[1].parse().unwrap();
                let (nv, nf): (usize, usize) = (t[2].parse().unwrap(), t[3].parse().unwrap());
                let mut its = indexed_triangle_set::default();
                let mut k = 4;
                for _ in 0..nv {
                    its.vertices.push(Vec3f::new(f(t[k]), f(t[k + 1]), f(t[k + 2])));
                    k += 3;
                }
                for _ in 0..nf {
                    its.indices.push(Vec3i::new(t[k].parse().unwrap(), t[k + 1].parse().unwrap(), t[k + 2].parse().unwrap()));
                    k += 3;
                }
                let rots = get_chull_rotations(&ModelMesh::from_its(its), max_count);
                let mut got = format!(" {}", rots.len());
                for r in &rots {
                    got += &format!(" {:016x} {:016x}", r[0].to_bits(), r[1].to_bits());
                }
                if got != rhs {
                    bad_c += 1;
                    first.get_or_insert(format!("line {} C: got{} want{}", ln + 1, &got[..got.len().min(300)], &rhs[..rhs.len().min(300)]));
                }
            }
            other => panic!("line kind {other}"),
        }
    }
    eprintln!(
        "sla rotfinder: Q {nq} ({svd} straight up within the precision): quaternion {bad_q}, matrix {bad_m}, rotation {bad_r} differ; T {nt}: {bad_t} differ; C {nc}: {bad_c} differ"
    );
    assert_eq!((nq, nt, nc), (4000, 3000, 300));
    assert_eq!((bad_q, bad_m, bad_r, bad_t, bad_c), (0, 0, 0, 0, 0), "{}", first.unwrap_or_default());
}
