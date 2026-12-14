//! The float AABB tree (`AABBTreeIndirect::Tree3f`, `TreeF` here) over an indexed triangle set
//! against the pin: every node of `build_aabb_tree_over_indexed_triangle_set` with float vertices,
//! `squared_distance_to_indexed_triangle_set` (distance, face and closest point, float bits) and
//! `traverse` with the `intersecting` predicate, a callback that stops early included.
//! Vectors: tests/data/aabb_tree_indirect_float/gen.cpp.
use libslic3r::aabb_tree_indirect::{build_aabb_tree_over_indexed_triangle_set_f, intersecting_f, squared_distance_to_indexed_triangle_set_f, traverse_f, BoundingBox3f, TreeF};
use libslic3r::triangle_mesh::{Vec3f, Vec3i};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).unwrap())
}

fn list(out: &mut String, l: &[usize]) {
    out.push_str(&format!(" | {}", l.len()));
    for i in l {
        out.push_str(&format!(" {i}"));
    }
}

#[test]
fn aabb_tree_indirect_float_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/aabb_tree_indirect_float/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut meshes, mut nodes, mut queries, mut bad) = (0usize, 0usize, 0usize, 0usize);
    let mut first = Vec::new();
    let mut verts: Vec<Vec3f> = Vec::new();
    let mut faces: Vec<Vec3i> = Vec::new();
    let mut tree = build_aabb_tree_over_indexed_triangle_set_f(&verts, &faces, 0.0);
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
            continue;
        }
        if let Some(rest) = row.strip_prefix("N ") {
            let mut got = format!("{} {}", tree.empty() as i32, tree.nodes().len());
            for n in tree.nodes() {
                nodes += 1;
                got.push_str(&format!(" {}", n.idx as u64));
                if n.is_valid() {
                    let b = &n.bbox;
                    got.push_str(&format!(
                        " {}{} {:08x} {:08x} {:08x} {:08x} {:08x} {:08x}",
                        n.is_inner() as i32,
                        n.is_leaf() as i32,
                        b.min.x.to_bits(),
                        b.min.y.to_bits(),
                        b.min.z.to_bits(),
                        b.max.x.to_bits(),
                        b.max.y.to_bits(),
                        b.max.z.to_bits()
                    ));
                }
            }
            for (i, n) in tree.nodes().iter().enumerate() {
                if n.is_inner() {
                    let (l, r) = (TreeF::left_child_idx(i), TreeF::right_child_idx(i));
                    if (l, r) != (2 * i + 1, 2 * i + 2) || !tree.node(l).is_valid() || !tree.node(r).is_valid() {
                        got.push_str(" child-index");
                    }
                }
            }
            if got != rest.trim() {
                bad += 1;
                if first.len() < 4 {
                    first.push(format!("mesh {meshes} nodes:\n want {}\n got  {got}", &rest.trim()[..rest.trim().len().min(400)]));
                }
            }
            continue;
        }
        queries += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let v: Vec<f32> = t[..9].iter().map(|s| hf(s)).collect();
        let stop: usize = t[9].parse().unwrap();
        let p = Vec3f::new(v[0], v[1], v[2]);
        let bbox = BoundingBox3f::new(Vec3f::new(v[3], v[4], v[5]), Vec3f::new(v[6], v[7], v[8]));
        let mut idx = 0usize;
        let mut hp = Vec3f::new(0.0, 0.0, 0.0);
        let d2 = squared_distance_to_indexed_triangle_set_f(&verts, &faces, &tree, &p, &mut idx, &mut hp);
        let (mut hits_i, mut hits_s) = (Vec::new(), Vec::new());
        traverse_f(&tree, intersecting_f(bbox), |n| {
            hits_i.push(n.idx);
            true
        });
        traverse_f(&tree, intersecting_f(bbox), |n| {
            hits_s.push(n.idx);
            hits_s.len() < stop
        });
        let mut got = format!("{:08x} {} {:08x} {:08x} {:08x}", d2.to_bits(), if d2 < 0.0 { 0 } else { idx }, hp.x.to_bits(), hp.y.to_bits(), hp.z.to_bits());
        list(&mut got, &hits_i);
        list(&mut got, &hits_s);
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("mesh {meshes} query:\n want {}\n got  {}", rhs.trim(), got.trim()));
            }
        }
    }
    let mut cleared = tree.clone();
    cleared.clear();
    assert!(cleared.empty() && cleared.nodes().is_empty());
    eprintln!("AABBTreeIndirect float: {meshes} meshes, {nodes} nodes, {queries} queries, {bad} mismatches");
    assert_eq!((meshes, queries), (80, 2400));
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
