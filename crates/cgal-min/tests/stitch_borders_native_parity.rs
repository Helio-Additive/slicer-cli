//! CGAL 5.4's `PMP::stitch_borders(pmesh)` against cgal-min's port: the number of halfedge pairs
//! stitched and the whole state of the mesh afterwards, removed elements included (per vertex index
//! its removed flag, halfedge and point, per halfedge index its target, face, next and prev, per
//! edge its removed flag, per face index its removed flag and halfedge), on meshes
//! `PMP::polygon_soup_to_polygon_mesh` built from the soups of `tests/data/stitch_borders/gen.cpp`.

use std::io::Read;

use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::polygon_mesh_processing::stitch_borders::stitch_borders;
use cgal_min::surface_mesh::{Point_3, Surface_mesh};

fn idx(i: u32) -> i64 {
    if i == u32::MAX {
        -1
    } else {
        i as i64
    }
}

#[test]
fn stitch_borders_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/stitch_borders/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut cases, mut stitched, mut removed) = (0usize, 0usize, 0usize);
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
        let n = stitch_borders(&mut m);
        let raw = m.raw();
        let mut got: Vec<String> = vec![n.to_string(), raw.vconn.len().to_string()];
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
        stitched += n;
        removed += m.number_of_removed_edges() as usize;
        cases += 1;
    }
    eprintln!("stitch_borders {cases} meshes, {stitched} halfedge pairs stitched, {removed} edges removed");
    assert_eq!(cases, 208);
}
