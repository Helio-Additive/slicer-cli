//! CGAL 5.4's `connected_components`, `internal::is_outward_oriented`, `is_outward_oriented` and
//! `reverse_face_orientations` (of a face range, then of the whole mesh) against cgal-min's on the
//! vectors of tests/data/orientation/gen.cpp: the component labels and count, the answers at each
//! component's vertex of maximal z and for the whole mesh, and the whole mesh after each reversal.

use std::io::Read;

use cgal_min::polygon_mesh_processing::connected_components::connected_components;
use cgal_min::polygon_mesh_processing::orientation::{internal, is_outward_oriented, reverse_face_orientations, reverse_face_orientations_range};
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::surface_mesh::{Point_3, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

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
fn orientation_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orientation/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut components, mut outward, mut inward) = (0usize, 0usize, 0usize, 0usize);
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
        let tm = {
            let mut m = Surface_mesh::new();
            polygon_soup_to_polygon_mesh(&points, &polygons, &mut m);
            m
        };

        let mut got: Vec<String> = Vec::new();
        let mut face_cc: Vec<usize> = vec![usize::MAX; tm.num_faces() as usize];
        let nb_cc = connected_components(&tm, &mut face_cc);
        got.push("cc".into());
        got.push(nb_cc.to_string());
        got.extend(face_cc.iter().map(|f| f.to_string()));

        // the vertex of maximal z of every component (orientation.h 906-919)
        let mut xtrm = vec![Surface_mesh::null_vertex(); nb_cc];
        for vd in tm.vertices() {
            let mut h = tm.halfedge_v(vd);
            if tm.is_border_h(h) {
                h = tm.opposite(h);
            }
            let cc_id = face_cc[tm.face(h).idx() as usize];
            if xtrm[cc_id] == Surface_mesh::null_vertex() || tm.point(vd)[2] > tm.point(xtrm[cc_id])[2] {
                xtrm[cc_id] = vd;
            }
        }
        got.push("out".into());
        for &v in &xtrm {
            let o = internal::is_outward_oriented(v, &tm);
            if o {
                outward += 1;
            } else {
                inward += 1;
            }
            got.push(v.idx().to_string());
            got.push((o as i32).to_string());
        }
        got.push("all".into());
        got.push((is_outward_oriented(&tm) as i32).to_string());

        let range: Vec<SM_Face_index> = tm.faces().filter(|f| face_cc[f.idx() as usize] % 2 == 1).collect();
        reverse_face_orientations_range(&range, &tm);
        dump(&tm, &mut got);
        reverse_face_orientations(&tm);
        dump(&tm, &mut got);

        for (j, w) in want.iter().enumerate() {
            assert!(j < got.len(), "case {case}: the port stops at token {j}");
            assert_eq!(got[j], *w, "case {case}: token {j} (context {:?})", &want[j.saturating_sub(8)..j]);
        }
        assert_eq!(got.len(), want.len(), "case {case}: token count");
        cases += 1;
        components += nb_cc;
    }
    assert_eq!(cases, 300);
    eprintln!("orientation: {cases} meshes, {components} components ({outward} outward, {inward} inward at their top vertex), both reversals equal");
}
