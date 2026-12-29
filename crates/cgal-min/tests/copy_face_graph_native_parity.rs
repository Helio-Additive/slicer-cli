//! CGAL 5.4's `copy_face_graph(sm, tm, np1)` (boost/graph/copy_face_graph.h) against cgal-min's on
//! the vectors of tests/data/copy_face_graph/gen.cpp: the target's whole state after the copy and the
//! vertex, halfedge and face maps in the order the output iterators receive them.

use std::io::Read;

use cgal_min::boost::graph::copy_face_graph::copy_face_graph;
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::polygon_mesh_processing::stitch_borders::stitch_borders;
use cgal_min::surface_mesh::{Point_3, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

fn ix(i: u32) -> String {
    if i == u32::MAX {
        "-1".to_string()
    } else {
        i.to_string()
    }
}

#[test]
fn copy_face_graph_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/copy_face_graph/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut cases, mut stitched, mut copied_faces, mut removed) = (0usize, 0usize, 0usize, 0usize);
    while let Some(soup) = lines.next() {
        let state = lines.next().expect("tm line");
        let mut t = soup.split(' ').skip(1);
        let mut next = || t.next().expect("token");
        let np: usize = next().parse().unwrap();
        let points: Vec<Point_3> = (0..np)
            .map(|_| {
                let mut c = [0.0; 3];
                for x in c.iter_mut() {
                    *x = f64::from_bits(u64::from_str_radix(next(), 16).unwrap());
                }
                c
            })
            .collect();
        let nf: usize = next().parse().unwrap();
        let polygons: Vec<Vec<usize>> = (0..nf)
            .map(|_| {
                let n: usize = next().parse().unwrap();
                (0..n).map(|_| next().parse().unwrap()).collect()
            })
            .collect();
        assert_eq!(next(), "flags");
        let stitch = next() == "1";
        let prefill = next() == "1";
        let mut sm = Surface_mesh::new();
        polygon_soup_to_polygon_mesh(&points, &polygons, &mut sm);
        if stitch {
            stitch_borders(&mut sm);
            stitched += 1;
            removed += sm.number_of_removed_edges() as usize;
        }
        let mut tm = Surface_mesh::new();
        if prefill {
            let v0 = tm.add_vertex([5.0, 5.0, 5.0]);
            let v1 = tm.add_vertex([6.0, 5.0, 5.0]);
            let v2 = tm.add_vertex([5.0, 6.0, 5.0]);
            tm.add_face(v0, v1, v2);
        }
        let maps = copy_face_graph(&sm, &mut tm);
        let mut got: Vec<String> = vec![tm.num_vertices().to_string()];
        for i in 0..tm.num_vertices() {
            let v = SM_Vertex_index::new(i);
            got.push(ix(tm.halfedge_v(v).idx()));
            for c in tm.point(v) {
                got.push(format!("{:x}", c.to_bits()));
            }
        }
        got.push(tm.num_halfedges().to_string());
        for i in 0..tm.num_halfedges() {
            let h = SM_Halfedge_index::new(i);
            for x in [tm.target(h).idx(), tm.face(h).idx(), tm.next(h).idx(), tm.prev(h).idx()] {
                got.push(ix(x));
            }
        }
        got.push(tm.num_faces().to_string());
        for i in 0..tm.num_faces() {
            got.push(ix(tm.halfedge_f(SM_Face_index::new(i)).idx()));
        }
        got.push("maps".to_string());
        got.push(maps.v2v.len().to_string());
        for (a, b) in &maps.v2v {
            got.push(a.idx().to_string());
            got.push(b.idx().to_string());
        }
        got.push(maps.h2h.len().to_string());
        for (a, b) in &maps.h2h {
            got.push(a.idx().to_string());
            got.push(b.idx().to_string());
        }
        got.push(maps.f2f.len().to_string());
        for (a, b) in &maps.f2f {
            got.push(a.idx().to_string());
            got.push(b.idx().to_string());
        }
        let want: Vec<String> = state.split(' ').skip(1).map(|s| s.to_string()).collect();
        if got != want {
            let i = (0..got.len().min(want.len())).find(|&i| got[i] != want[i]).unwrap_or(got.len().min(want.len()));
            panic!("case {cases}: first difference at token {i}: {:?} for CGAL's {:?}", got.get(i), want.get(i));
        }
        copied_faces += maps.f2f.len();
        cases += 1;
    }
    eprintln!("copy_face_graph: {cases} copies ({stitched} of stitched meshes, {removed} removed edges skipped), {copied_faces} faces copied, target state and maps equal");
    assert!(removed > 0);
    assert_eq!(cases, 200);
}
