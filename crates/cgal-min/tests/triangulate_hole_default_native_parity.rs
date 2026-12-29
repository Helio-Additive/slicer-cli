//! CGAL 5.4's `PMP::triangulate_hole(pmesh, h, out)` with its default parameters (as MeshBoolean.cpp
//! 347 and TextureToColor/Repair.hpp 97 call it): `Triangulate_hole_polyline_DT` over a
//! `Delaunay_triangulation_3` of the hole's points (the address order of its cell blocks recorded by
//! the generator), then the search over all triangles when that finds no valid patch; on every
//! border cycle in `extract_boundary_cycles` order. Per hole the faces appended, then the whole mesh
//! after all holes, equal. Vectors from tests/data/triangulate_hole_default/gen.cpp.

use std::io::Read;

use cgal_min::polygon_mesh_processing::border::extract_boundary_cycles;
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::polygon_mesh_processing::triangulate_hole::triangulate_hole_with_cell_block_address_ranks;
use cgal_min::surface_mesh::{Point_3, Surface_mesh};

fn idx(i: u32) -> i64 {
    if i == u32::MAX {
        -1
    } else {
        i as i64
    }
}

#[test]
fn triangulate_hole_default_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/triangulate_hole_default/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut cases, mut holes, mut filled, mut empty, mut faces, mut unordered_blocks) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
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
        let want_tokens: Vec<&str> = holes_line.split(' ').skip(1).collect();
        let mut wt = 1usize;
        let mut got_holes: Vec<String> = vec![border_cycles.len().to_string()];
        for &h in border_cycles.iter() {
            // the hole's tokens: h, the number of cell blocks and their address ranks, the patch
            let nb: usize = want_tokens[wt + 1].parse().unwrap();
            let ranks: Vec<usize> = (0..nb).map(|k| want_tokens[wt + 2 + k].parse().unwrap()).collect();
            let np: usize = want_tokens[wt + 2 + nb].parse().unwrap();
            wt += 3 + nb + np;
            let mut patch = Vec::new();
            triangulate_hole_with_cell_block_address_ranks(&mut m, h, &mut patch, if nb == 0 { None } else { Some(ranks.clone()) });
            got_holes.push(idx(h.0).to_string());
            got_holes.push(nb.to_string());
            got_holes.extend(ranks.iter().map(|r| r.to_string()));
            if nb > 1 && ranks.windows(2).any(|w| w[0] > w[1]) {
                unordered_blocks += 1;
            }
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
    eprintln!("triangulate_hole (default) {cases} meshes, {holes} holes ({unordered_blocks} with cell blocks out of address order): {filled} filled with {faces} faces, {empty} left open");
    assert!(cases >= 250);
}
