//! CGAL 5.4's `PMP::does_self_intersect(tmesh)` against cgal-min's port, on meshes
//! `PMP::polygon_soup_to_polygon_mesh` built from the soups of
//! `tests/data/self_intersections/gen.cpp`.

use std::io::Read;

use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::polygon_mesh_processing::self_intersections::{does_self_intersect, self_intersections};
use cgal_min::surface_mesh::{Point_3, Surface_mesh};

#[test]
fn does_self_intersect_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/self_intersections/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut positives, mut total_pairs, mut big) = (0usize, 0usize, 0usize, 0usize);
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
        assert_eq!(next(), "pairs");
        let np: usize = next().parse().unwrap();
        let want_pairs: Vec<(u32, u32)> = (0..np).map(|_| (next().parse().unwrap(), next().parse().unwrap())).collect();
        let pairs: Vec<(u32, u32)> = self_intersections(&m).iter().map(|(f, g)| (f.idx(), g.idx())).collect();
        assert_eq!(pairs, want_pairs, "case {cases}: self_intersections' pairs in CGAL's order");
        positives += want as usize;
        total_pairs += np;
        big += (nf >= 2000) as usize;
        cases += 1;
    }
    eprintln!("does_self_intersect {cases} meshes ({big} with 2,000 faces or more), {positives} self-intersecting; self_intersections {total_pairs} pairs in CGAL's order");
    assert_eq!(cases, 416);
}
