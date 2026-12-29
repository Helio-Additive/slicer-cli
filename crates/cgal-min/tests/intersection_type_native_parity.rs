//! CGAL 5.4's `Corefinement::intersection_type(h_1, f_2, tm1, tm2, vpm1, vpm2)` against cgal-min's
//! on the vectors of tests/data/intersection_type/gen.cpp: every halfedge of tm1 against every face
//! of tm2, the type, the halfedge and both flags.

use std::io::Read;

use cgal_min::polygon_mesh_processing::internal::corefinement::intersect_triangle_and_segment_3::intersection_type;
use cgal_min::surface_mesh::Surface_mesh;

#[test]
fn intersection_type_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/intersection_type/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut pairs) = (0usize, 0usize);
    let mut per_type = [0usize; 5];
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let case: usize = t.next().unwrap().parse().unwrap();
        let mut meshes = Vec::new();
        for _ in 0..2 {
            let mut m = Surface_mesh::new();
            let nf: usize = t.next().unwrap().parse().unwrap();
            for _ in 0..nf {
                let mut vs = Vec::new();
                for _ in 0..3 {
                    let mut p = [0.0; 3];
                    for x in p.iter_mut() {
                        *x = f64::from_bits(u64::from_str_radix(t.next().unwrap(), 16).unwrap());
                    }
                    vs.push(m.add_vertex(p));
                }
                m.add_face(vs[0], vs[1], vs[2]);
            }
            meshes.push(m);
        }
        let (tm1, tm2) = (&meshes[0], &meshes[1]);
        assert_eq!(t.next(), Some("res"));
        for h in tm1.halfedges() {
            for f in tm2.faces() {
                let (ty, hh, a, b) = intersection_type(h, f, tm1, tm2);
                let got = [ty as i32, if hh == cgal_min::surface_mesh::SM_Halfedge_index::null() { -1 } else { hh.idx() as i32 }, a as i32, b as i32];
                let want: Vec<i32> = (0..4).map(|_| t.next().unwrap().parse().unwrap()).collect();
                assert_eq!(got.to_vec(), want, "case {case}: halfedge {} against face {}", h.idx(), f.idx());
                per_type[ty as usize] += 1;
                pairs += 1;
            }
        }
        assert_eq!(t.next(), None);
        cases += 1;
    }
    eprintln!("intersection_type: {cases} cases, {pairs} pairs (ON_VERTEX {}, ON_EDGE {}, ON_FACE {}, EMPTY {}, COPLANAR_TRIANGLES {})", per_type[0], per_type[1], per_type[2], per_type[3], per_type[4]);
    assert_eq!(cases, 500);
}
