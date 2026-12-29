//! TriangleMesh.cpp 1737-1818 `its_convex_hull` (qhull 2020.2 "Qt" through `orgQhull::Qhull`, crates/qhull-min)
//! against the pin's own function as slicer_cli links it (tests/data/its_convex_hull/gen.cpp): random boxes,
//! spheres, grids on box faces, lattices, cylinders, near-coplanar perturbations, duplicates, prisms, flat /
//! collinear / tiny sets (qhull's error exits: an empty result), and every k-th vertex of 3DBenchy, Cube_25.6, a
//! sphere and a tube. Every output vertex (bits) and face (order and orientation) equal.
use libslic3r::triangle_mesh::its_convex_hull;
use std::io::Read;

type Vec3f = nalgebra::Vector3<f32>;

fn f(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn its_convex_hull_matches_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/its_convex_hull/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad, mut empty, mut meshes) = (0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        if !row.starts_with("H ") {
            continue; // the pin's "Unable to create convex hull" log line (Boost.Log writes to stdout)
        }
        let (lhs, rhs) = row.split_once(" = ").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let kind: i32 = t[1].parse().unwrap();
        let n: usize = t[2].parse().unwrap();
        let pts: Vec<Vec3f> = (0..n).map(|i| Vec3f::new(f(t[3 + 3 * i]), f(t[4 + 3 * i]), f(t[5 + 3 * i]))).collect();
        let its = its_convex_hull(&pts); // ITS_CONVEX_HULL_QHULL (faithful): its_convex_hull_qhull
        let mut got = format!("{}", its.vertices.len());
        for v in &its.vertices {
            got += &format!(" {:08x} {:08x} {:08x}", v.x.to_bits(), v.y.to_bits(), v.z.to_bits());
        }
        got += &format!(" {}", its.indices.len());
        for i in &its.indices {
            got += &format!(" {} {} {}", i[0], i[1], i[2]);
        }
        cases += 1;
        if its.vertices.is_empty() {
            empty += 1;
        }
        if kind > 100 {
            meshes += 1;
        }
        if got != rhs {
            bad += 1;
            if first.is_none() {
                first = Some(format!("line {} kind {kind} n {n}: got {} .. want {} ..", ln + 1, &got[..got.len().min(200)], &rhs[..rhs.len().min(200)]));
            }
        }
    }
    eprintln!("its_convex_hull: {cases} point sets ({meshes} meshes, {empty} empty results), {bad} differ");
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
    assert!(cases >= 1000 && meshes == 4);
}
