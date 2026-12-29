//! CGAL 5.4's `PMP::polygon_soup_to_polygon_mesh` into a `Surface_mesh<Epick::Point_3>` against
//! cgal-min's port: the connectivity (every vertex's halfedge, every halfedge's target, face, next
//! and prev, every face's halfedge) on the vectors `tests/data/polygon_soup_to_polygon_mesh/gen.cpp`
//! printed, and `PMP::face_area` of every triangle of the result.

use cgal_min::polygon_mesh_processing::measure::face_area;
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
fn polygon_soup_to_polygon_mesh_native_parity() {
    let text = include_str!("data/polygon_soup_to_polygon_mesh/vectors.txt");
    let mut lines = text.lines();
    let mut cases = 0usize;
    let mut areas = 0usize;
    while let Some(soup) = lines.next() {
        let mesh = lines.next().expect("mesh line");
        let area = lines.next().expect("area line");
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
        let mut got: Vec<i64> = vec![m.number_of_vertices() as i64];
        got.extend(m.vertices().map(|v| idx(m.halfedge_v(v).0)));
        got.push(m.number_of_halfedges() as i64);
        for h in m.halfedges() {
            got.extend([idx(m.target(h).0), idx(m.face(h).0), idx(m.next(h).0), idx(m.prev(h).0)]);
        }
        got.push(m.number_of_faces() as i64);
        got.extend(m.faces().map(|f| idx(m.halfedge_f(f).0)));
        let want: Vec<i64> = mesh.split(' ').skip(1).map(|x| x.parse().unwrap()).collect();
        assert_eq!(got, want, "case {cases}: {soup}");
        for (i, p) in points.iter().enumerate() {
            assert_eq!(m.point(cgal_min::surface_mesh::SM_Vertex_index(i as u32)), *p);
        }
        // PMP::face_area of every triangle, bit for bit
        let got_area: Vec<String> = m
            .faces()
            .filter(|&f| m.vertices_around_face(m.halfedge_f(f)).len() == 3)
            .map(|f| format!("{:x}", face_area(f, &m).to_bits()))
            .collect();
        let want_area: Vec<String> = area.split(' ').skip(1).map(|s| s.to_string()).collect();
        assert_eq!(got_area, want_area, "case {cases}: face_area");
        areas += got_area.len();
        cases += 1;
    }
    eprintln!("polygon_soup_to_polygon_mesh {cases} soups, face_area {areas} triangles");
    assert_eq!(cases, 120);
}
