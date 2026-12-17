//! CGAL 5.4's `PMP::remove_degenerate_faces(tmesh)` (with the `remove_degenerate_edges` and
//! `remove_a_border_edge` it calls) against cgal-min's port, as TextureToColor/Repair.hpp 100 and
//! 178 call it: the returned bool and the whole state of the mesh afterwards, removed elements
//! included (per vertex index its removed flag, halfedge and point, per halfedge index its target,
//! face, next and prev, per edge its removed flag, per face index its removed flag and halfedge), on
//! meshes `PMP::polygon_soup_to_polygon_mesh` built from the soups of
//! `tests/data/remove_degenerate_faces/gen.cpp` (grids and closed boxes with edges of length zero,
//! caps, needles and strips of collinear faces; small polyhedra and grids with snapped and merged
//! points; a starred triangle with flaps whose border edge of length zero needs
//! `remove_a_border_edge`).

use std::io::Read;

use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::polygon_mesh_processing::repair_degeneracies::{remove_degenerate_faces, Remove_degenerate_parameters};
use cgal_min::surface_mesh::{Point_3, Surface_mesh};

fn idx(i: u32) -> i64 {
    if i == u32::MAX {
        -1
    } else {
        i as i64
    }
}

#[test]
fn remove_degenerate_faces_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/remove_degenerate_faces/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut cases, mut not_all, mut changed, mut cleared, mut faces_removed) = (0usize, 0usize, 0usize, 0usize, 0usize);
    while let Some(soup) = lines.next() {
        let mesh = lines.next().expect("mesh line");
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
        let mut m = Surface_mesh::new();
        polygon_soup_to_polygon_mesh(&points, &polygons, &mut m);
        let faces_before = m.number_of_faces() as usize;
        let before = m.raw();
        let all = remove_degenerate_faces(&mut m, &Remove_degenerate_parameters::default());
        let raw = m.raw();
        let mut got: Vec<String> = vec![(all as i32).to_string(), raw.vconn.len().to_string()];
        for i in 0..raw.vconn.len() {
            got.push((raw.vremoved[i] as i32).to_string());
            got.push(idx(raw.vconn[i]).to_string());
            for c in raw.points[i] {
                got.push(format!("{:x}", c.to_bits()));
            }
        }
        got.push(raw.hconn.len().to_string());
        for h in &raw.hconn {
            // [face, vertex, next, prev] -> target, face, next, prev
            for x in [idx(h[1]), idx(h[0]), idx(h[2]), idx(h[3])] {
                got.push(x.to_string());
            }
        }
        got.push(raw.eremoved.len().to_string());
        got.extend(raw.eremoved.iter().map(|r| (*r as i32).to_string()));
        got.push(raw.fconn.len().to_string());
        for i in 0..raw.fconn.len() {
            got.push((raw.fremoved[i] as i32).to_string());
            got.push(idx(raw.fconn[i]).to_string());
        }
        let want: Vec<String> = mesh.split(' ').skip(1).map(|s| s.to_string()).collect();
        assert_eq!(got, want, "case {cases}: {soup}");
        if !all {
            not_all += 1;
        }
        if raw != before {
            changed += 1;
        }
        if raw.fconn.is_empty() && faces_before > 0 {
            cleared += 1;
        }
        faces_removed += faces_before - m.number_of_faces() as usize;
        cases += 1;
    }
    eprintln!("remove_degenerate_faces {cases} meshes: {changed} changed, {cleared} cleared, {not_all} not all removed, {faces_removed} faces fewer");
    assert_eq!(cases, 900);
}
