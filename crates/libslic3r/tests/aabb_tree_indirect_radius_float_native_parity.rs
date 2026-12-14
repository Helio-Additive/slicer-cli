//! `is_any_triangle_in_radius` over the float tree (`Tree3f`, aabb_tree_indirect.rs `TreeF`) with a `Vec3f` point
//! and a float squared radius, as the seam placer asks it (SeamPlacer.cpp 287-299, faithful gate
//! SEAM_RADIUS_TREE3F), against the pin (tests/data/aabb_tree_indirect_radius_float/gen.cpp): 80 meshes, 4,800
//! points near the surface and away from it. The double search of the earlier arm is counted for comparison.
use libslic3r::aabb_tree_indirect::{build_aabb_tree_over_indexed_triangle_set, build_aabb_tree_over_indexed_triangle_set_f, is_any_triangle_in_radius, is_any_triangle_in_radius_f};
use libslic3r::geometry::aabb_tree::Vec3;
use libslic3r::geometry::Point3F;
use libslic3r::triangle_mesh::{Vec3f, Vec3i};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).unwrap())
}

#[test]
fn aabb_tree_indirect_radius_float_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/aabb_tree_indirect_radius_float/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut meshes, mut queries, mut found, mut bad, mut bad_double) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut first = Vec::new();
    let mut verts: Vec<Vec3f> = Vec::new();
    let mut faces: Vec<Vec3i> = Vec::new();
    let mut tree = build_aabb_tree_over_indexed_triangle_set_f(&verts, &faces, 0.0);
    let mut verts_d: Vec<Point3F> = Vec::new();
    let mut faces_d: Vec<[usize; 3]> = Vec::new();
    let mut tree_d = build_aabb_tree_over_indexed_triangle_set(&verts_d, &faces_d);
    for row in text.lines() {
        if let Some(rest) = row.strip_prefix("M ") {
            meshes += 1;
            let t: Vec<&str> = rest.split_ascii_whitespace().collect();
            let nv: usize = t[0].parse().unwrap();
            verts = (0..nv).map(|k| Vec3f::new(hf(t[1 + 3 * k]), hf(t[2 + 3 * k]), hf(t[3 + 3 * k]))).collect();
            let at = 1 + 3 * nv;
            let nf: usize = t[at].parse().unwrap();
            faces = (0..nf).map(|k| Vec3i::new(t[at + 1 + 3 * k].parse().unwrap(), t[at + 2 + 3 * k].parse().unwrap(), t[at + 3 + 3 * k].parse().unwrap())).collect();
            tree = build_aabb_tree_over_indexed_triangle_set_f(&verts, &faces, 0.0);
            verts_d = verts.iter().map(|v| Point3F::new(v.x as f64, v.y as f64, v.z as f64)).collect();
            faces_d = faces.iter().map(|f| [f.x as usize, f.y as usize, f.z as usize]).collect();
            tree_d = build_aabb_tree_over_indexed_triangle_set(&verts_d, &faces_d);
            continue;
        }
        queries += 1;
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let p = Vec3f::new(hf(t[0]), hf(t[1]), hf(t[2]));
        let r2 = hf(t[3]);
        let want = rhs.trim() == "1";
        found += want as usize;
        let got = is_any_triangle_in_radius_f(&verts, &faces, &tree, &p, r2);
        if got != want {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("mesh {meshes} point {:?} r2 {r2}: want {want} got {got}", p));
            }
        }
        let got_d = is_any_triangle_in_radius(&verts_d, &faces_d, &tree_d, Vec3::new(p.x as f64, p.y as f64, p.z as f64), r2 as f64);
        bad_double += (got_d != want) as usize;
    }
    eprintln!("is_any_triangle_in_radius (Tree3f): {meshes} meshes, {queries} queries, {found} in radius, {bad} differing (the double search: {bad_double})");
    assert_eq!((meshes, queries), (80, 4800));
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
