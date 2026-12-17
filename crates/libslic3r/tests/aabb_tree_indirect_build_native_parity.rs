//! The AABB tree over an indexed triangle set against the pin: every node of
//! `build_aabb_tree_over_indexed_triangle_set` (AABBTreeIndirect.hpp `Tree::build`,
//! `build_recursive`, `partition_input`), `get_candidate_idxs` and `traverse` with the pin's
//! `intersecting` / `within` predicates (the crate's `intersecting` / `within`) (AABBTreeIndirect.hpp 899-1007), including a callback that
//! stops the traversal. Vectors: tests/data/aabb_tree_indirect_build/gen.cpp.
use libslic3r::aabb_tree_indirect::{build_aabb_tree_over_indexed_triangle_set, get_candidate_idxs, intersecting, traverse, within, Node, Tree};
use libslic3r::geometry::BoundingBox3F;
use libslic3r::geometry::Point3F;
use std::io::Read;

fn hb(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

// Eigen AlignedBox::intersects: (m_min <= b.max).all() && (b.min <= m_max).all()
fn intersects(lo: &Point3F, hi: &Point3F, n: &Node) -> bool {
    lo.x <= n.bbox.max.x && lo.y <= n.bbox.max.y && lo.z <= n.bbox.max.z && n.bbox.min.x <= hi.x && n.bbox.min.y <= hi.y && n.bbox.min.z <= hi.z
}

// Eigen AlignedBox::contains(box): (m_min <= b.min).all() && (b.max <= m_max).all()
fn contains(lo: &Point3F, hi: &Point3F, n: &Node) -> bool {
    lo.x <= n.bbox.min.x && lo.y <= n.bbox.min.y && lo.z <= n.bbox.min.z && n.bbox.max.x <= hi.x && n.bbox.max.y <= hi.y && n.bbox.max.z <= hi.z
}

fn list(out: &mut String, l: &[usize]) {
    out.push_str(&format!(" | {}", l.len()));
    for i in l {
        out.push_str(&format!(" {i}"));
    }
}

#[test]
fn aabb_tree_indirect_build_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/aabb_tree_indirect_build/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut meshes, mut nodes, mut queries, mut bad) = (0usize, 0usize, 0usize, 0usize);
    let mut first = Vec::new();
    let mut tree = Tree::new();
    for row in text.lines() {
        if let Some(rest) = row.strip_prefix("M ") {
            meshes += 1;
            let t: Vec<&str> = rest.split_ascii_whitespace().collect();
            let nv: usize = t[0].parse().unwrap();
            let verts: Vec<Point3F> = (0..nv).map(|k| Point3F::new(hb(t[1 + 3 * k]), hb(t[2 + 3 * k]), hb(t[3 + 3 * k]))).collect();
            let at = 1 + 3 * nv;
            let nf: usize = t[at].parse().unwrap();
            let faces: Vec<[usize; 3]> = (0..nf).map(|k| [t[at + 1 + 3 * k].parse().unwrap(), t[at + 2 + 3 * k].parse().unwrap(), t[at + 3 + 3 * k].parse().unwrap()]).collect();
            tree = build_aabb_tree_over_indexed_triangle_set(&verts, &faces);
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
                        " {}{} {:016x} {:016x} {:016x} {:016x} {:016x} {:016x}",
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
            // Tree::left_child_idx / right_child_idx address the children of every inner node.
            for (i, n) in tree.nodes().iter().enumerate() {
                if n.is_inner() {
                    let (l, r) = (Tree::left_child_idx(i), Tree::right_child_idx(i));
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
        let v: Vec<f64> = t[..9].iter().map(|s| hb(s)).collect();
        let stop: usize = t[9].parse().unwrap();
        let p = Point3F::new(v[0], v[1], v[2]);
        let (lo, hi) = (Point3F::new(v[3], v[4], v[5]), Point3F::new(v[6], v[7], v[8]));
        let mut cand = Vec::new();
        get_candidate_idxs(&tree, p, &mut cand, 0);
        let (mut hits_i, mut hits_w, mut hits_s) = (Vec::new(), Vec::new(), Vec::new());
        // the pin's predicates `intersecting(box)` / `within(box)` (AABBTreeIndirect.hpp 923-956) as the crate ports
        // them, checked against the Eigen semantics written out here
        let qbox = BoundingBox3F::from_points_minmax(lo, hi);
        let mut pi = intersecting(qbox.clone());
        let mut pw = within(qbox.clone());
        for n in tree.nodes().iter().filter(|n| n.is_valid()) {
            let w = if n.is_leaf() { contains(&lo, &hi, n) } else { intersects(&lo, &hi, n) };
            assert_eq!((pi(n), pw(n)), (intersects(&lo, &hi, n), w), "predicates");
        }
        traverse(&tree, intersecting(qbox.clone()), |n| {
            hits_i.push(n.idx);
            true
        });
        traverse(&tree, within(qbox.clone()), |n| {
            hits_w.push(n.idx);
            true
        });
        traverse(&tree, intersecting(qbox), |n| {
            hits_s.push(n.idx);
            hits_s.len() < stop
        });
        let mut got = String::new();
        for l in [&cand, &hits_i, &hits_w, &hits_s] {
            list(&mut got, l);
        }
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("mesh {meshes} query:\n want {}\n got  {}", rhs.trim(), got.trim()));
            }
        }
    }
    // Tree::clear empties the tree.
    let mut cleared = tree.clone();
    cleared.clear();
    assert!(cleared.empty() && cleared.nodes().is_empty());
    eprintln!("AABBTreeIndirect build: {meshes} meshes, {nodes} nodes, {queries} queries, {bad} mismatches");
    assert_eq!((meshes, queries), (80, 2000));
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
