//! CGAL 5.4's `PMP::duplicate_non_manifold_vertices` against cgal-min's port: the number of new
//! vertices, every vertex's halfedge and point, every halfedge's target / face / next / prev and
//! every face's halfedge, on meshes `PMP::polygon_soup_to_polygon_mesh` built from the soups of
//! `tests/data/manifoldness/gen.cpp`.

use std::io::Read;

use cgal_min::polygon_mesh_processing::manifoldness::duplicate_non_manifold_vertices;
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::surface_mesh::{Point_3, Surface_mesh};

fn idx(i: u32) -> i64 {
    if i == u32::MAX {
        -1
    } else {
        i as i64
    }
}

#[test]
fn duplicate_non_manifold_vertices_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/manifoldness/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut cases, mut created) = (0usize, 0usize);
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
        let n = duplicate_non_manifold_vertices(&mut m);
        let mut got: Vec<String> = vec![n.to_string(), m.number_of_vertices().to_string()];
        for v in m.vertices() {
            let p = m.point(v);
            got.push(idx(m.halfedge_v(v).0).to_string());
            for c in p {
                got.push(format!("{:x}", c.to_bits()));
            }
        }
        got.push(m.number_of_halfedges().to_string());
        for h in m.halfedges() {
            for x in [idx(m.target(h).0), idx(m.face(h).0), idx(m.next(h).0), idx(m.prev(h).0)] {
                got.push(x.to_string());
            }
        }
        got.push(m.number_of_faces().to_string());
        got.extend(m.faces().map(|f| idx(m.halfedge_f(f).0).to_string()));
        let want: Vec<String> = mesh.split(' ').skip(1).map(|s| s.to_string()).collect();
        assert_eq!(got, want, "case {cases}: {soup}");
        created += n;
        cases += 1;
    }
    eprintln!("duplicate_non_manifold_vertices {cases} meshes, {created} vertices created");
    assert_eq!(cases, 150);
}
