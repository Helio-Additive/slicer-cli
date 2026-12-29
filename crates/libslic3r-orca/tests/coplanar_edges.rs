//! `coplanar_edges()` (TriangleMeshSlicer.cpp) against the flags of the C++, data/coplanar_edges/gen.cpp: flat and nearly flat
//! meshes, on both sides of the tolerance.

use libslic3r::normal_utils::{indexed_triangle_set, StlVertex};
use libslic3r::triangle_mesh::{its_face_edge_ids, Vec3i};
use libslic3r_orca::triangle_mesh_slicer::coplanar_edges;

#[test]
fn coplanar_edges_of_the_cpp() {
    libslic3r_orca::install().expect("one engine in this process");
    let vectors = include_str!("data/coplanar_edges/vectors.txt");
    let mut lines = vectors.lines();
    let mut cases = 0;
    while let Some(head) = lines.next() {
        let mut next = || lines.next().expect("a line of the case").split_whitespace();
        let trafo: Vec<f64> = next().map(|w| f64::from_bits(u64::from_str_radix(w, 16).unwrap())).collect();
        let vertices: Vec<f32> = next().map(|w| f32::from_bits(u32::from_str_radix(w, 16).unwrap())).collect();
        let triples = |values: Vec<i32>| -> Vec<Vec3i> { values.chunks_exact(3).map(|v| Vec3i::new(v[0], v[1], v[2])).collect() };
        let indices = triples(next().map(|w| w.parse().unwrap()).collect());
        let edges = triples(next().map(|w| w.parse().unwrap()).collect());
        let flags: Vec<bool> = next().next().unwrap().bytes().map(|b| b == b'1').collect();
        let its = indexed_triangle_set { vertices: vertices.chunks_exact(3).map(|v| StlVertex::new(v[0], v[1], v[2])).collect(), indices, ..Default::default() };
        assert!(its_face_edge_ids(&its) == edges, "{head} {cases}: the edges");
        let found = coplanar_edges(&its, &edges, &trafo.try_into().unwrap());
        assert_eq!(found, flags, "case {cases}");
        cases += 1;
    }
    assert_eq!(cases, 40);
}
