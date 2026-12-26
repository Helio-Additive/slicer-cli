//! CGAL 5.4's `PMP::orient_polygon_soup` against cgal-min's port: the returned flag, the points
//! (with the duplicated ones appended) and every polygon, on the vectors
//! `tests/data/orient_polygon_soup/gen.cpp` printed.

use std::io::Read;

use cgal_min::polygon_mesh_processing::orient_polygon_soup::orient_polygon_soup;
use cgal_min::surface_mesh::Point_3;

fn parse_soup(line: &str) -> (Vec<Point_3>, Vec<Vec<usize>>) {
    let mut t = line.split(' ').skip(1);
    let mut next = || t.next().expect("token");
    let np: usize = next().parse().unwrap();
    let points = (0..np)
        .map(|_| {
            let mut c = [0.0; 3];
            for x in c.iter_mut() {
                *x = f64::from_bits(u64::from_str_radix(next(), 16).unwrap());
            }
            c
        })
        .collect();
    let nf: usize = next().parse().unwrap();
    let polygons = (0..nf)
        .map(|_| {
            let n: usize = next().parse().unwrap();
            (0..n).map(|_| next().parse().unwrap()).collect()
        })
        .collect();
    (points, polygons)
}

#[test]
fn orient_polygon_soup_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_polygon_soup/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut cases, mut duplicated) = (0usize, 0usize);
    while let Some(soup) = lines.next() {
        let ret = lines.next().expect("ret line");
        let out = lines.next().expect("out line");
        let (mut points, mut polygons) = parse_soup(soup);
        let got = orient_polygon_soup(&mut points, &mut polygons);
        let want = ret == "ret 1";
        assert_eq!(got, want, "case {cases} flag");
        let (wp, wpoly) = parse_soup(out);
        assert_eq!(points, wp, "case {cases} points");
        assert_eq!(polygons, wpoly, "case {cases} polygons");
        duplicated += (!want) as usize;
        cases += 1;
    }
    eprintln!("orient_polygon_soup {cases} soups, {duplicated} with duplicated vertices");
    assert_eq!(cases, 200);
}
