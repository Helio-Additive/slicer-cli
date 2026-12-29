//! `PMP::repair_polygon_soup(points, polygons)` against CGAL 5.4's
//! (tests/data/repair_polygon_soup/gen.cpp): the repaired points (bits) and polygons (indices, in
//! order) of every soup.

use cgal_min::polygon_mesh_processing::repair_polygon_soup::repair_polygon_soup;
use cgal_min::surface_mesh::Point_3;
use std::io::Read;

fn hex_f64(s: &str) -> f64 {
    let (neg, s) = match s.strip_prefix('-') {
        Some(r) => (true, r),
        None => (false, s),
    };
    let s = s.strip_prefix("0x").expect("hex float");
    let (mant, exp) = s.split_once('p').expect("exponent");
    let exp: i32 = exp.parse().expect("exponent value");
    let (int_part, frac_part) = mant.split_once('.').unwrap_or((mant, ""));
    let mut v: f64 = u64::from_str_radix(int_part, 16).expect("int part") as f64;
    let mut scale = 1.0 / 16.0;
    for c in frac_part.chars() {
        v += c.to_digit(16).expect("hex digit") as f64 * scale;
        scale /= 16.0;
    }
    let r = v * 2f64.powi(exp);
    if neg {
        -r
    } else {
        r
    }
}

fn parse_soup(line: &str, tag: &str) -> (Vec<Point_3>, Vec<Vec<usize>>) {
    let mut t = line.split_whitespace();
    assert_eq!(t.next(), Some(tag));
    let np: usize = t.next().unwrap().parse().unwrap();
    let pts: Vec<Point_3> = (0..np).map(|_| [hex_f64(t.next().unwrap()), hex_f64(t.next().unwrap()), hex_f64(t.next().unwrap())]).collect();
    assert_eq!(t.next(), Some("|"));
    let nf: usize = t.next().unwrap().parse().unwrap();
    let polys = (0..nf)
        .map(|_| {
            let k: usize = t.next().unwrap().parse().unwrap();
            (0..k).map(|_| t.next().unwrap().parse().unwrap()).collect()
        })
        .collect();
    (pts, polys)
}

#[test]
fn repair_polygon_soup_matches_cgal() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/repair_polygon_soup/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut cases, mut removed_points, mut removed_polygons) = (0usize, 0usize, 0isize);
    while let Some(l_in) = lines.next() {
        let l_out = lines.next().expect("out line");
        let (mut pts, mut polys) = parse_soup(l_in, "in");
        let (want_pts, want_polys) = parse_soup(l_out, "out");
        let (n0, f0) = (pts.len(), polys.len());
        repair_polygon_soup(&mut pts, &mut polys);
        let bits = |v: &Vec<Point_3>| v.iter().map(|p| [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()]).collect::<Vec<_>>();
        assert_eq!(bits(&pts), bits(&want_pts), "case {cases}: points");
        assert_eq!(polys, want_polys, "case {cases}: polygons");
        removed_points += n0 - pts.len();
        removed_polygons += f0 as isize - polys.len() as isize;
        cases += 1;
    }
    println!("{cases} soups equal ({removed_points} points removed, {removed_polygons} polygons removed net)");
    assert_eq!(cases, 300);
}
