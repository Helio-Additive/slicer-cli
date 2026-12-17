//! CGAL 5.4's `Corefinement::intersection_coplanar_faces` with Epeck against cgal-min's on the
//! vectors of tests/data/intersection_of_coplanar_triangles_3/gen.cpp: the points in list order with
//! both types and halfedges, the approximation's bounds and the point converted to Epick.

use std::io::Read;

use cgal_min::cartesian_converter::Cartesian_converter;
use cgal_min::polygon_mesh_processing::internal::corefinement::intersection_of_coplanar_triangles_3::{intersection_coplanar_faces, List};
use cgal_min::surface_mesh::Surface_mesh;

fn ix(i: u32) -> i64 {
    if i == u32::MAX {
        -1
    } else {
        i as i64
    }
}

#[test]
fn intersection_of_coplanar_triangles_3_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/intersection_of_coplanar_triangles_3/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut points, mut exact) = (0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let case: usize = t.next().unwrap().parse().unwrap();
        let mut hex = || f64::from_bits(u64::from_str_radix(t.next().unwrap(), 16).unwrap());
        let mut meshes = Vec::new();
        for _ in 0..2 {
            let mut m = Surface_mesh::new();
            let mut vs = Vec::new();
            for _ in 0..3 {
                let p = [hex(), hex(), hex()];
                vs.push(m.add_vertex(p));
            }
            m.add_face(vs[0], vs[1], vs[2]);
            meshes.push(m);
        }
        let (tm1, tm2) = (&meshes[0], &meshes[1]);
        let mut inter_pts = List::default();
        intersection_coplanar_faces(tm1.faces().next().unwrap(), tm2.faces().next().unwrap(), tm1, tm2, &mut inter_pts);
        let pts = inter_pts.to_vec();
        let mut got: Vec<String> = vec!["pts".to_string(), pts.len().to_string()];
        for ipt in &pts {
            got.push((ipt.type_1 as i32).to_string());
            got.push((ipt.type_2 as i32).to_string());
            got.push(ix(ipt.info_1.idx()).to_string());
            got.push(ix(ipt.info_2.idx()).to_string());
            let a = ipt.point.approx();
            for b in [a[0].inf(), a[0].sup(), a[1].inf(), a[1].sup(), a[2].inf(), a[2].sup()] {
                got.push(format!("{:x}", b.to_bits()));
            }
            exact += ipt.point.is_exact_computed() as usize;
            let q = Cartesian_converter.epeck_to_epick_point_3(&ipt.point);
            for c in q {
                got.push(format!("{:x}", c.to_bits()));
            }
        }
        let want: Vec<String> = t.map(|s| s.to_string()).collect();
        if got != want {
            let i = (0..got.len().min(want.len())).find(|&i| got[i] != want[i]).unwrap_or(got.len().min(want.len()));
            panic!("case {case}: first difference at token {i}: {:?} for CGAL's {:?}\n{line}", got.get(i), want.get(i));
        }
        points += pts.len();
        cases += 1;
    }
    eprintln!("intersection_of_coplanar_triangles_3: {cases} face pairs, {points} points ({exact} exact before the conversion) equal");
    assert_eq!(cases, 600);
}
