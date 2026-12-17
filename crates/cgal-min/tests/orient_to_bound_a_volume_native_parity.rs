//! CGAL 5.4's `Polygon_mesh_processing::does_bound_a_volume` and `orient_to_bound_a_volume` against
//! cgal-min's on the vectors of tests/data/orient_to_bound_a_volume/gen.cpp (closed meshes of nested
//! and separate components, each outward or inward): the answer before, the whole mesh after the
//! orientation and the answer after it equal.

use std::io::Read;

use cgal_min::polygon_mesh_processing::orientation::{does_bound_a_volume, orient_to_bound_a_volume};
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::surface_mesh::{Point_3, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

fn dump(tm: &Surface_mesh, out: &mut Vec<String>) {
    out.push("mesh".into());
    out.push(tm.number_of_vertices().to_string());
    out.push(tm.number_of_halfedges().to_string());
    for i in 0..tm.number_of_halfedges() {
        let h = SM_Halfedge_index::new(i);
        for x in [tm.next(h).idx(), tm.prev(h).idx(), tm.target(h).idx(), tm.face(h).idx()] {
            out.push(x.to_string());
        }
    }
    for i in 0..tm.number_of_vertices() {
        out.push(tm.halfedge_v(SM_Vertex_index::new(i)).idx().to_string());
    }
}

#[test]
fn orient_to_bound_a_volume_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_to_bound_a_volume/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut changed, mut bounding_before, mut bounding_after) = (0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let case: usize = t.next().unwrap().parse().unwrap();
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
        let want: Vec<&str> = t.collect();
        let mut tm = Surface_mesh::new();
        polygon_soup_to_polygon_mesh(&points, &polygons, &mut tm);
        let mut before = Vec::new();
        dump(&tm, &mut before);

        let mut got: Vec<String> = vec!["dbv".into(), (does_bound_a_volume(&tm) as i32).to_string()];
        bounding_before += (got[1] == "1") as usize;
        orient_to_bound_a_volume(&tm);
        let mut after = Vec::new();
        dump(&tm, &mut after);
        changed += (before != after) as usize;
        got.extend(after);
        got.push("dbv".into());
        let b = does_bound_a_volume(&tm);
        bounding_after += b as usize;
        got.push((b as i32).to_string());
        for (j, w) in want.iter().enumerate() {
            assert!(j < got.len(), "case {case}: the port stops at token {j}");
            assert_eq!(got[j], *w, "case {case}: token {j}");
        }
        assert_eq!(got.len(), want.len(), "case {case}: token count");
        cases += 1;
    }
    assert_eq!(cases, 300);
    eprintln!("orient_to_bound_a_volume: {cases} closed meshes ({changed} reoriented; {bounding_before} bound a volume before, {bounding_after} after): the answers and every mesh equal");
}
