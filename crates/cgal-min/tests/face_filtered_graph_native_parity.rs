//! MeshBoolean.cpp 305-334's segment copy with CGAL 5.4 against cgal-min: a `Face_filtered_graph`
//! of the mesh, `set_selected_faces(id, patch_map)` for every patch, `copy_face_graph(segment_mesh,
//! out)`; the copy's whole state and its maps (tests/data/face_filtered_graph/gen.cpp).

use std::io::Read;

use cgal_min::boost::graph::copy_face_graph::copy_face_graph;
use cgal_min::boost::graph::face_filtered_graph::Face_filtered_graph;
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
fn face_filtered_graph_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/face_filtered_graph/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines().peekable();
    let (mut cases, mut segments, mut faces) = (0usize, 0usize, 0usize);
    while let Some(soup) = lines.next() {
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
        let k: usize = next().parse().unwrap();
        assert_eq!(next(), "pids");
        let n: usize = next().parse().unwrap();
        let pid: Vec<usize> = (0..n).map(|_| next().parse().unwrap()).collect();
        let mut sm = Surface_mesh::new();
        polygon_soup_to_polygon_mesh(&points, &polygons, &mut sm);
        if stitch {
            stitch_borders(&mut sm);
        }
        assert_eq!(sm.num_faces() as usize, n);
        let mut segment_mesh = Face_filtered_graph::new(&sm);
        for id in 0..k {
            segment_mesh.set_selected_faces(id, &pid);
            let mut tm = Surface_mesh::new();
            let maps = copy_face_graph(&segment_mesh, &mut tm);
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
            let seg = lines.next().expect("seg line");
            let want: Vec<String> = seg.split(' ').skip(1).map(|s| s.to_string()).collect();
            if got != want {
                let i = (0..got.len().min(want.len())).find(|&i| got[i] != want[i]).unwrap_or(got.len().min(want.len()));
                panic!("case {cases}, patch {id}: first difference at token {i}: {:?} for CGAL's {:?}", got.get(i), want.get(i));
            }
            faces += maps.f2f.len();
            segments += 1;
        }
        cases += 1;
    }
    eprintln!("face_filtered_graph: {cases} meshes, {segments} patches copied ({faces} faces), state and maps equal");
    assert_eq!(cases, 200);
}
