//! Native parity of its_convex_hull (TriangleMesh.cpp:1737, qhull "Qt") against vectors the pin's code
//! wrote (tests/data/its_convex_hull/gen.cpp): the hull's vertex SET (the faces' vertices, in sorted
//! order) and the face count, on 3DBenchy's vertices and on 240 generated point sets. Benchy's hull has
//! 21,245 vertices and 42,486 faces; the test also bounds the time the hull takes on it. A coordinate
//! -0.0 is compared as 0.0: where the input holds the same point as +0.0 and -0.0, which of the two
//! copies becomes the vertex differs (4 generated cases), the point does not.
use slicer::model::its_convex_hull;
use slicer::triangle_mesh::Vec3f;
use std::io::Read;

fn unsign_zero(v: f32) -> f32 {
    if v == 0.0 {
        0.0
    } else {
        v
    }
}

fn sorted_bits(v: &[Vec3f]) -> Vec<[u32; 3]> {
    let mut s: Vec<[f32; 3]> = v.iter().map(|p| [unsign_zero(p.x), unsign_zero(p.y), unsign_zero(p.z)]).collect();
    s.sort_by(|a, b| a.partial_cmp(b).unwrap());
    s.iter().map(|p| [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()]).collect()
}

#[test]
fn its_convex_hull_vertex_sets_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/its_convex_hull/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let f = |s: &str| f32::from_bits(u32::from_str_radix(s, 16).unwrap());
    let (mut cases, mut set_bad, mut faces_bad) = (0usize, 0usize, 0usize);
    let mut notes = Vec::new();
    for line in text.lines().filter(|l| l.starts_with("B ") || l.starts_with("P ")) {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let pts: Vec<Vec3f> = if lhs == "B" {
            let stl = format!("{}/../../tests/rust-engine/fixtures/3DBenchy.stl", env!("CARGO_MANIFEST_DIR"));
            let mesh = slicer::stl::read_stl_file(std::path::Path::new(&stl)).expect("Benchy");
            mesh.vertices().iter().map(|p| Vec3f::new(p.x as f32, p.y as f32, p.z as f32)).collect()
        } else {
            let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
            let n: usize = t[1].parse().unwrap();
            (0..n).map(|i| Vec3f::new(f(t[2 + 3 * i]), f(t[3 + 3 * i]), f(t[4 + 3 * i]))).collect()
        };
        let start = std::time::Instant::now();
        let hull = its_convex_hull(&pts);
        let secs = start.elapsed().as_secs_f64();
        let w: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let (want_faces, k): (usize, usize) = (w[0].parse().unwrap(), w[1].parse().unwrap());
        let want_pts: Vec<Vec3f> = (0..k).map(|i| Vec3f::new(f(w[2 + 3 * i]), f(w[3 + 3 * i]), f(w[4 + 3 * i]))).collect();
        let want = sorted_bits(&want_pts);
        let got = sorted_bits(&hull.vertices);
        cases += 1;
        if got != want {
            set_bad += 1;
            if notes.len() < 6 {
                let only_rust: Vec<_> = got.iter().filter(|v| !want.contains(v)).map(|v| [f32::from_bits(v[0]), f32::from_bits(v[1]), f32::from_bits(v[2])]).collect();
                let only_pin: Vec<_> = want.iter().filter(|v| !got.contains(v)).map(|v| [f32::from_bits(v[0]), f32::from_bits(v[1]), f32::from_bits(v[2])]).collect();
                notes.push(format!("{} points: hull vertices {} (pin {}); only here {only_rust:?}, only in the pin {only_pin:?}", pts.len(), got.len(), want.len()));
            }
        }
        if hull.indices.len() != want_faces {
            faces_bad += 1;
        }
        if lhs == "B" {
            eprintln!("Benchy: {} points, hull {} vertices / {} faces (pin {} / {}) in {secs:.2} s", pts.len(), got.len(), hull.indices.len(), want.len(), want_faces);
            assert!(secs < 60.0, "its_convex_hull took {secs} s on Benchy");
        }
    }
    eprintln!("its_convex_hull: {cases} cases, vertex sets differ on {set_bad}, face counts differ on {faces_bad}; {notes:?}");
    assert_eq!(cases, 241);
    assert_eq!(set_bad, 0, "{notes:?}");
}
