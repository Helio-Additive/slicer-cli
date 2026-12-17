//! Native parity of AABBTreeIndirect over an indexed triangle set (aabb_tree_indirect.rs:
//! build_aabb_tree_over_indexed_triangle_set, intersect_ray_first_hit, intersect_ray_all_hits,
//! squared_distance_to_indexed_triangle_set, is_any_triangle_in_radius, all_triangles_in_radius) against vectors
//! the pin's templates wrote with double vertices (tests/data/aabb_tree_indirect_queries/gen.cpp). The ray
//! parameter is compared as the float igl::Hit keeps.
use libslic3r::aabb_tree_indirect::{
    all_triangles_in_radius, build_aabb_tree_over_indexed_triangle_set, intersect_ray_all_hits, intersect_ray_first_hit,
    is_any_triangle_in_radius, squared_distance_to_indexed_triangle_set,
};
use libslic3r::geometry::aabb_tree::Vec3;
use libslic3r::geometry::Point3F;
use std::io::Read;

fn hb(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

#[test]
fn aabb_tree_indirect_queries_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/aabb_tree_indirect_queries/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut meshes, mut queries, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    let mut verts: Vec<Point3F> = Vec::new();
    let mut faces: Vec<[usize; 3]> = Vec::new();
    let mut tree = build_aabb_tree_over_indexed_triangle_set(&verts, &faces);
    for row in text.lines() {
        if let Some(rest) = row.strip_prefix("M ") {
            meshes += 1;
            let t: Vec<&str> = rest.split_ascii_whitespace().collect();
            let nv: usize = t[0].parse().unwrap();
            verts = (0..nv).map(|k| Point3F::new(hb(t[1 + 3 * k]), hb(t[2 + 3 * k]), hb(t[3 + 3 * k]))).collect();
            let at = 1 + 3 * nv;
            let nf: usize = t[at].parse().unwrap();
            faces = (0..nf).map(|k| [t[at + 1 + 3 * k].parse().unwrap(), t[at + 2 + 3 * k].parse().unwrap(), t[at + 3 + 3 * k].parse().unwrap()]).collect();
            tree = build_aabb_tree_over_indexed_triangle_set(&verts, &faces);
            continue;
        }
        queries += 1;
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let v: Vec<f64> = lhs.split_ascii_whitespace().skip(1).map(hb).collect();
        let (o, d) = (Point3F::new(v[0], v[1], v[2]), Point3F::new(v[3], v[4], v[5]));
        let p = Vec3::new(v[6], v[7], v[8]);
        let r2 = v[9];
        let fh = intersect_ray_first_hit(&verts, &faces, &tree, &o, &d);
        let ah = intersect_ray_all_hits(&verts, &faces, &tree, &o, &d);
        let (d2, idx, hp) = squared_distance_to_indexed_triangle_set(&verts, &faces, &tree, p);
        let any = is_any_triangle_in_radius(&verts, &faces, &tree, p, r2);
        let inr = all_triangles_in_radius(&verts, &faces, &tree, p, r2);
        let mut got = match fh {
            Some((t, id, _)) => format!("1 {} {:08x}", id, (t as f32).to_bits()),
            None => format!("0 -1 {:08x}", 0f32.to_bits()),
        };
        got.push_str(&format!(" | {}", ah.len()));
        for (t, id, _) in &ah {
            got.push_str(&format!(" {} {:08x}", id, (*t as f32).to_bits()));
        }
        got.push_str(&format!(" | {:016x} {} {:016x} {:016x} {:016x} | {} | {}", d2.to_bits(), idx, hp.x.to_bits(), hp.y.to_bits(), hp.z.to_bits(), any as i32, inr.len()));
        for i in &inr {
            got.push_str(&format!(" {i}"));
        }
        if got != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("want {}\n got  {got}", rhs.trim()));
            }
        }
    }
    eprintln!("AABBTreeIndirect: {meshes} meshes, {queries} queries, {bad} mismatches");
    assert_eq!((meshes, queries), (60, 3000));
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
