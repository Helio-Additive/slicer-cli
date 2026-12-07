//! CGAL 5.4's corefinement filter (`Intersection_of_triangle_meshes::filter_intersections`,
//! manifold case, `throw_on_self_intersection`) against cgal-min's on the vectors of
//! tests/data/intersection_impl/gen.cpp: per call the edge-to-faces map, the coplanar face pairs,
//! the collected faces of both meshes and the self-intersection answer.

use std::collections::BTreeSet;
use std::io::Read;

use cgal_min::polygon_mesh_processing::internal::corefinement::intersection_callbacks::{Coplanar_face_set, Edge_to_faces};
use cgal_min::polygon_mesh_processing::internal::corefinement::intersection_impl::filter_intersections;
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::surface_mesh::{Point_3, SM_Face_index, Surface_mesh};

#[test]
fn filter_intersections_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/intersection_impl/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut entries, mut coplanar, mut si) = (0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let case: usize = t.next().unwrap().parse().unwrap();
        let mut next = || t.next().expect("token");
        let mut meshes = Vec::new();
        for _ in 0..2 {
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
            let mut m = Surface_mesh::new();
            polygon_soup_to_polygon_mesh(&points, &polygons, &mut m);
            meshes.push(m);
        }
        for (f, e) in [(0usize, 1usize), (1, 0)] {
            assert_eq!(next(), "call");
            let lt = next() == "1";
            let (mut e2f, mut cop): (Edge_to_faces, Coplanar_face_set) = Default::default();
            let (mut ff, mut ef): (BTreeSet<SM_Face_index>, BTreeSet<SM_Face_index>) = Default::default();
            let res = filter_intersections(&meshes[f], &meshes[e], true, &mut ff, &mut ef, true, &mut e2f, &mut cop, lt, true);
            // the generator prints the map in edge order with sorted sets (its contents do not depend on the order of the callbacks)
            let sorted: std::collections::BTreeMap<u32, BTreeSet<u32>> = e2f.iter().map(|(k, s)| (k.idx(), s.in_order().iter().map(|f| f.idx()).collect())).collect();
            let mut got: Vec<String> = vec!["e2f".into(), e2f.len().to_string()];
            for (k, v) in &sorted {
                got.push(k.to_string());
                got.push(v.len().to_string());
                got.extend(v.iter().map(|f| f.to_string()));
            }
            got.push("cop".into());
            got.push(cop.len().to_string());
            for (a, b) in &cop {
                got.push(a.idx().to_string());
                got.push(b.idx().to_string());
            }
            got.push("ff".into());
            got.push(ff.len().to_string());
            got.extend(ff.iter().map(|f| f.idx().to_string()));
            got.push("ef".into());
            got.push(ef.len().to_string());
            got.extend(ef.iter().map(|f| f.idx().to_string()));
            got.push("si".into());
            got.push((res.is_err() as i32).to_string());
            for (j, g) in got.iter().enumerate() {
                let w = next();
                assert_eq!(g, w, "case {case}, call ({f}, {e}): token {j}");
            }
            entries += e2f.len();
            coplanar += cop.len();
            si += res.is_err() as usize;
        }
        assert_eq!(t.next(), None);
        cases += 1;
    }
    eprintln!("filter_intersections: {cases} mesh pairs both ways, {entries} edge entries, {coplanar} coplanar pairs, {si} self-intersection reports, equal");
    assert_eq!(cases, 300);
}
