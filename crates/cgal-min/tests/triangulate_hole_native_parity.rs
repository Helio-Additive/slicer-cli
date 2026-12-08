//! CGAL 5.4's `PMP::triangulate_hole(pmesh, h, out, parameters::use_delaunay_triangulation(false))`
//! (Triangulate_hole_polygon_mesh.h with Triangulate_hole_polyline.h's search over all triangles,
//! `Weight_min_max_dihedral_and_area`, `Is_valid_existing_edges_and_degenerate_triangle`,
//! `Tracer_polyhedron`) against cgal-min's port, on every border cycle `extract_boundary_cycles`
//! finds, as TextureToColor/Repair.hpp 93-98 loops: per hole the faces appended to the output, and
//! the whole state of the mesh after all holes (per vertex index its removed flag, halfedge and
//! point, per halfedge index its target, face, next and prev, per edge its removed flag, per face
//! index its removed flag and halfedge), on the meshes of `tests/data/triangulate_hole/gen.cpp`.
//! The default call (`use_delaunay_triangulation(true)`, a `Delaunay_triangulation_3` first) is not
//! ported.

use std::io::Read;

use cgal_min::polygon_mesh_processing::border::extract_boundary_cycles;
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::polygon_mesh_processing::triangulate_hole::triangulate_hole_without_delaunay_triangulation;
use cgal_min::surface_mesh::{Point_3, Surface_mesh};

fn idx(i: u32) -> i64 {
    if i == u32::MAX {
        -1
    } else {
        i as i64
    }
}

#[test]
fn triangulate_hole_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/triangulate_hole/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut cases, mut holes, mut filled, mut empty, mut faces) = (0usize, 0usize, 0usize, 0usize, 0usize);
    while let Some(soup) = lines.next() {
        let holes_line = lines.next().expect("holes line");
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
        let border_cycles = extract_boundary_cycles(&m);
        let mut got_holes: Vec<String> = vec![border_cycles.len().to_string()];
        for &h in border_cycles.iter() {
            let mut patch = Vec::new();
            triangulate_hole_without_delaunay_triangulation(&mut m, h, &mut patch);
            got_holes.push(idx(h.0).to_string());
            got_holes.push(patch.len().to_string());
            got_holes.extend(patch.iter().map(|f| idx(f.0).to_string()));
            holes += 1;
            if patch.is_empty() {
                empty += 1;
            } else {
                filled += 1;
            }
            faces += patch.len();
        }
        let want_holes: Vec<String> = holes_line.split(' ').skip(1).map(|s| s.to_string()).collect();
        assert_eq!(got_holes, want_holes, "case {cases} holes: {soup}");
        let raw = m.raw();
        let mut got: Vec<String> = vec![raw.vconn.len().to_string()];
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
        assert_eq!(got, want, "case {cases} mesh: {soup}");
        cases += 1;
    }
    eprintln!("triangulate_hole {cases} meshes, {holes} holes: {filled} filled with {faces} faces, {empty} left open");
    assert_eq!(cases, 258);
}
