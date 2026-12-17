//! CGAL 5.4's `Corefinement::Patch_container` and `extract_patch_simplices` (face_graph_utils.h
//! 600-730) on the patches Face_graph_output_builder cuts a corefined mesh into
//! (`connected_components` with `edge_is_constrained_map(Border_edge_map)`), against cgal-min's, on
//! the vectors of tests/data/patch_container/gen.cpp: both meshes corefined by `corefine` with an
//! edge-is-constrained map each, then for each mesh the number of intersection edges and patches and
//! every patch's faces, interior vertices, interior edges and shared edges, then
//! `next_marked_halfedge_around_target_vertex` from both halfedges of every intersection edge, all
//! equal.

use std::collections::{BTreeSet, VecDeque};
use std::io::Read;

use cgal_min::polygon_mesh_processing::connected_components::connected_components_constrained;
use cgal_min::polygon_mesh_processing::corefinement::{corefine, parameters};
use cgal_min::polygon_mesh_processing::internal::corefinement::face_graph_utils::{next_marked_halfedge_around_target_vertex, Border_edge_map, Patch_container};
use cgal_min::polygon_mesh_processing::internal::corefinement::visitor::Default_visitor;
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::surface_mesh::{Point_3, SM_Edge_index, Surface_mesh};

/// the generator's case count
const CASES: usize = 144;

#[test]
fn patch_container_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/patch_container/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut patches, mut shared, mut walked) = (0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let case: usize = t.next().unwrap().parse().unwrap();
        let tm1_lt_tm2 = t.next() == Some("1");
        let mut meshes = Vec::new();
        for _ in 0..2 {
            let np: usize = t.next().unwrap().parse().unwrap();
            let points: Vec<Point_3> = (0..np)
                .map(|_| {
                    let mut c = [0.0; 3];
                    for x in c.iter_mut() {
                        *x = f64::from_bits(u64::from_str_radix(t.next().unwrap(), 16).unwrap());
                    }
                    c
                })
                .collect();
            let nf: usize = t.next().unwrap().parse().unwrap();
            let polygons: Vec<Vec<usize>> = (0..nf)
                .map(|_| {
                    let n: usize = t.next().unwrap().parse().unwrap();
                    (0..n).map(|_| t.next().unwrap().parse().unwrap()).collect()
                })
                .collect();
            let mut m = Surface_mesh::new();
            polygon_soup_to_polygon_mesh(&points, &polygons, &mut m);
            meshes.push(m);
        }
        assert_eq!(t.next(), Some("boxes"));
        let o1 = t.next() == Some("1");
        let o2 = t.next() == Some("1");
        assert_eq!(t.next(), Some("cb"));
        let ngroups: usize = t.next().unwrap().parse().unwrap();
        let mut ranks_queue = VecDeque::new();
        for _ in 0..ngroups {
            let n: usize = t.next().unwrap().parse().unwrap();
            ranks_queue.push_back((0..n).map(|_| t.next().unwrap().parse().unwrap()).collect::<Vec<usize>>());
        }
        let want: Vec<&str> = t.collect();
        assert_eq!(want.last(), Some(&"end"));
        let want = &want[..want.len() - 1];

        let (mut tm2, mut tm1) = (meshes.pop().unwrap(), meshes.pop().unwrap());
        let np1 = parameters::edge_is_constrained_map(vec![false; tm1.num_edges() as usize]).throw_on_self_intersection(false);
        let np2 = parameters::edge_is_constrained_map(vec![false; tm2.num_edges() as usize]);
        let (_, marks) = corefine(&mut tm1, &mut tm2, np1, np2, Default_visitor, tm1_lt_tm2, [o1, o2], ranks_queue).expect("no self-intersection");

        let mut got: Vec<String> = Vec::new();
        for (m, tm) in [&tm1, &tm2].into_iter().enumerate() {
            let map = marks[m].as_ref().expect("an edge map");
            let intersection_edges: BTreeSet<SM_Edge_index> = tm.edges().filter(|e| map.get(e.idx() as usize).copied().unwrap_or(false)).collect();
            let is_marked = Border_edge_map { intersection_edges: &intersection_edges, tm };
            let mut patch_ids: Vec<usize> = vec![usize::MAX; tm.num_faces() as usize];
            let nb = connected_components_constrained(tm, &mut patch_ids, |e| is_marked.get(e));
            let mut pc = Patch_container::new(tm, &patch_ids, &intersection_edges, nb);
            got.push("P".into());
            got.push(m.to_string());
            got.push(intersection_edges.len().to_string());
            got.push(nb.to_string());
            for i in 0..nb {
                let p = pc.get(i);
                got.push("p".into());
                got.push(p.faces.len().to_string());
                got.extend(p.faces.iter().map(|f| f.idx().to_string()));
                got.push(p.interior_vertices.len().to_string());
                got.extend(p.interior_vertices.iter().map(|v| v.idx().to_string()));
                got.push(p.interior_edges.len().to_string());
                got.extend(p.interior_edges.iter().map(|h| h.idx().to_string()));
                got.push(p.shared_edges.len().to_string());
                got.extend(p.shared_edges.iter().map(|h| h.idx().to_string()));
                shared += p.shared_edges.len();
            }
            patches += nb;
            got.push("N".into());
            for e in tm.edges() {
                if intersection_edges.contains(&e) {
                    for j in 0..2 {
                        got.push(next_marked_halfedge_around_target_vertex(tm.halfedge_of_edge(e, j), tm, &intersection_edges).idx().to_string());
                        walked += 1;
                    }
                }
            }
        }
        for (j, w) in want.iter().enumerate() {
            assert!(j < got.len(), "case {case}: the port stops at token {j} of {} (want {w})", want.len());
            assert_eq!(got[j], *w, "case {case}: token {j} (want {:?}, got {:?})", &want[j.saturating_sub(40)..(j + 10).min(want.len())], &got[j.saturating_sub(40)..(j + 10).min(got.len())]);
        }
        assert_eq!(got.len(), want.len(), "case {case}: token count");
        cases += 1;
    }
    assert_eq!(cases, CASES);
    eprintln!("patch_container: {cases} corefined mesh pairs, {patches} patches, {shared} shared halfedges: every patch's faces, interior vertices, interior edges and shared edges equal; next_marked_halfedge_around_target_vertex from {walked} intersection halfedges equal");
}
