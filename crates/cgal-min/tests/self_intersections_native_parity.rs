//! CGAL 5.4's `PMP::does_self_intersect(tmesh)` against cgal-min's port, on meshes
//! `PMP::polygon_soup_to_polygon_mesh` built from the soups of
//! `tests/data/self_intersections/gen.cpp`.

use std::io::Read;

use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::polygon_mesh_processing::self_intersections::does_self_intersect;
use cgal_min::surface_mesh::{Point_3, Surface_mesh};

#[test]
fn does_self_intersect_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/self_intersections/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut positives) = (0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ').skip(1);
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
        assert_eq!(next(), "si");
        let want: bool = next() == "1";
        let mut m = Surface_mesh::new();
        polygon_soup_to_polygon_mesh(&points, &polygons, &mut m);
        assert_eq!(does_self_intersect(&m), want, "case {cases}: {line}");
        positives += want as usize;
        cases += 1;
    }
    eprintln!("does_self_intersect {cases} meshes, {positives} self-intersecting");
    assert_eq!(cases, 400);
}
