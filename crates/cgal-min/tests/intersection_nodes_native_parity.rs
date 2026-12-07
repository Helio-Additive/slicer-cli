//! CGAL 5.4's `Corefinement::Intersection_nodes<Mesh, VPM, VPM, true, false>` and Epeck's lazy
//! `Point_3` against cgal-min's on the vectors of tests/data/intersection_nodes/gen.cpp: per node the
//! approximation's bounds after `add_new_node`, Epeck's `Orientation_3` on runs of nodes, then per
//! node the bounds at the end (the exact stage refines them) and `nodes[i]` (Cartesian_converter
//! <Epeck, Epick>), all bit for bit; between them the corefinement's predicates (predicates.h) and
//! Epeck's `Coplanar_orientation_3` / `Collinear_are_strictly_ordered_along_line_3` on the nodes.

use std::io::Read;

use cgal_min::exact_predicates_exact_constructions_kernel::lazy_3::{collinear_are_strictly_ordered_along_line, coplanar_orientation_3_4, orientation_3};
use cgal_min::polygon_mesh_processing::internal::corefinement::predicates::{are_triangles_coplanar_same_side, less_along_a_halfedge, p_is_below_q, sorted_around_edge};
use cgal_min::polygon_mesh_processing::internal::corefinement::intersection_nodes::Intersection_nodes;
use cgal_min::surface_mesh::{SM_Face_index, SM_Halfedge_index, Surface_mesh};

fn bounds(p: &cgal_min::exact_predicates_exact_constructions_kernel::lazy_3::Point_3) -> [u64; 6] {
    let a = p.approx();
    [a[0].inf().to_bits(), a[0].sup().to_bits(), a[1].inf().to_bits(), a[1].sup().to_bits(), a[2].inf().to_bits(), a[2].sup().to_bits()]
}

#[test]
fn intersection_nodes_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/intersection_nodes/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut total_nodes, mut total_orient, mut refined, mut total_pred) = (0usize, 0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        let toks: Vec<&str> = line.split(' ').collect();
        let mut k = 0usize;
        let mut next = || {
            k += 1;
            toks[k - 1]
        };
        assert_eq!(next(), "case");
        let case: usize = next().parse().unwrap();
        let hex = |s: &str| u64::from_str_radix(s, 16).unwrap();
        let mut meshes = Vec::new();
        for _ in 0..2 {
            let mut m = Surface_mesh::new();
            let nf: usize = next().parse().unwrap();
            for _ in 0..nf {
                let mut vs = Vec::new();
                for _ in 0..3 {
                    let p = [f64::from_bits(hex(next())), f64::from_bits(hex(next())), f64::from_bits(hex(next()))];
                    vs.push(m.add_vertex(p));
                }
                m.add_face(vs[0], vs[1], vs[2]);
            }
            meshes.push(m);
        }
        let (tm_a, tm_b) = (&meshes[0], &meshes[1]);
        let mut nodes = Intersection_nodes::new(false);
        let mut node_edge = Vec::new();
        assert_eq!(next(), "nodes");
        loop {
            let t = next();
            if t == "end" {
                break;
            }
            let h = SM_Halfedge_index::new(t.parse().unwrap());
            let fb = SM_Face_index::new(next().parse().unwrap());
            let i: usize = next().parse().unwrap();
            nodes.add_new_node(h, fb, tm_a, tm_b);
            node_edge.push(h);
            assert_eq!(nodes.size(), i + 1);
            let want: Vec<u64> = (0..6).map(|_| hex(next())).collect();
            assert_eq!(bounds(&nodes.exact_node(i)).to_vec(), want, "case {case}: node {i}'s approximation after add_new_node");
        }
        nodes.all_nodes_created();
        let n = nodes.size();
        assert_eq!(next(), "orient");
        let q = tm_a.point(tm_a.vertices().next().unwrap());
        let mut got = Vec::new();
        for i in 0..n.saturating_sub(3).min(6) {
            got.push(orientation_3(&nodes.exact_node(i), &nodes.exact_node(i + 1), &nodes.exact_node(i + 2), &nodes.exact_node(i + 3)).as_i32());
        }
        for i in 0..n.saturating_sub(2).min(6) {
            got.push(orientation_3(&nodes.exact_node(i), &nodes.exact_node(i + 1), &nodes.exact_node(i + 2), &Intersection_nodes::to_exact(&q)).as_i32());
        }
        for (j, g) in got.iter().enumerate() {
            let w: i32 = next().parse().unwrap();
            assert_eq!(*g, w, "case {case}: orientation #{j}");
        }
        total_orient += got.len();
        assert_eq!(next(), "pred");
        let en = |i: usize| nodes.exact_node(i);
        let eq = Intersection_nodes::to_exact(&q);
        let mut got: Vec<i32> = Vec::new();
        for i in 0..n.saturating_sub(4).min(4) {
            got.push(sorted_around_edge(&en(i), &en(i + 1), &en(i + 2), &en(i + 3), &en(i + 4)) as i32);
        }
        for i in 0..n.saturating_sub(2).min(4) {
            got.push(p_is_below_q(&en(i), &en(i + 1), &en(i + 2), &eq) as i32);
        }
        for i in 0..n.saturating_sub(3).min(4) {
            got.push(are_triangles_coplanar_same_side(&en(i), &en(i + 1), &en(i + 2), &en(i + 3)) as i32);
            got.push(coplanar_orientation_3_4(&en(i), &en(i + 1), &en(i + 2), &en(i + 3)).as_i32());
        }
        for i in 0..n.saturating_sub(2).min(6) {
            got.push(collinear_are_strictly_ordered_along_line(&en(i), &en(i + 1), &en(i + 2)) as i32);
        }
        for i in 0..n.saturating_sub(1).min(6) {
            got.push(less_along_a_halfedge(node_edge[i], tm_a, &nodes, i, i + 1) as i32);
            got.push(less_along_a_halfedge(node_edge[i], tm_a, &nodes, i + 1, i) as i32);
        }
        for (j, g) in got.iter().enumerate() {
            let w: i32 = next().parse().unwrap();
            assert_eq!(*g, w, "case {case}: predicate #{j}");
        }
        total_pred += got.len();
        assert_eq!(next(), "final");
        for i in 0..n {
            let want: Vec<u64> = (0..6).map(|_| hex(next())).collect();
            let b = bounds(&nodes.exact_node(i));
            refined += nodes.exact_node(i).is_exact_computed() as usize;
            assert_eq!(b.to_vec(), want, "case {case}: node {i}'s approximation at the end");
            let d = nodes.get(i);
            let wd = [hex(next()), hex(next()), hex(next())];
            assert_eq!([d[0].to_bits(), d[1].to_bits(), d[2].to_bits()], wd, "case {case}: nodes[{i}]");
        }
        assert_eq!(k, toks.len(), "case {case}: tokens left");
        total_nodes += n;
        cases += 1;
        if cases % 50 == 0 {
            eprintln!("intersection_nodes: {cases} cases");
        }
    }
    eprintln!("intersection_nodes: {cases} cases, {total_nodes} nodes ({refined} exact), {total_orient} orientations, {total_pred} answers of the corefinement's predicates, all equal");
    assert_eq!(cases, 400);
}
