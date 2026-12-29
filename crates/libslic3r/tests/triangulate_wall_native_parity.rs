//! triangulate_wall.rs `triangulate_wall` against TriangulateWall.hpp 116-140 `triangulate_wall<float, int>`
//! compiled with the engine's flags (tests/data/triangulate_wall/gen.cpp): 300 polygon pairs, the points bit for
//! bit and the triangles index for index.
use libslic3r::geometry::{Point, Polygon};
use libslic3r::triangulate_wall::triangulate_wall;
use std::io::Read;

fn poly(t: &[&str]) -> Polygon {
    let n: usize = t[1].parse().unwrap();
    Polygon::from_points((0..n).map(|k| Point::new(t[2 + 2 * k].parse().unwrap(), t[3 + 2 * k].parse().unwrap())).collect())
}

#[test]
fn triangulate_wall_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/triangulate_wall/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let rows: Vec<Vec<&str>> = text.lines().map(|l| l.split_ascii_whitespace().collect()).collect();
    let (mut cases, mut bad, mut pts_bad, mut triangles) = (0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for c in rows.chunks(5) {
        assert_eq!((c[0][0], c[1][0], c[2][0], c[3][0], c[4][0]), ("L", "U", "Z", "P", "I"));
        cases += 1;
        let (lower, upper) = (poly(&c[0]), poly(&c[1]));
        let lz = f64::from_bits(u64::from_str_radix(c[2][1], 16).unwrap());
        let uz = f64::from_bits(u64::from_str_radix(c[2][2], 16).unwrap());
        let want_p: Vec<u32> = c[3][2..].iter().map(|s| u32::from_str_radix(s, 16).unwrap()).collect();
        let want_i: Vec<usize> = c[4][2..].iter().map(|s| s.parse().unwrap()).collect();
        triangles += want_i.len() / 3;
        let (p, i) = triangulate_wall(&lower, &upper, lz, uz).expect("triangulate_wall");
        let got_p: Vec<u32> = p.iter().flat_map(|v| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()]).collect();
        let got_i: Vec<usize> = i.iter().flat_map(|t| [t[0], t[1], t[2]]).collect();
        if got_p != want_p {
            pts_bad += 1;
        }
        if got_p != want_p || got_i != want_i {
            bad += 1;
            if first.is_none() {
                let k = got_i.iter().zip(&want_i).position(|(a, b)| a != b);
                first = Some(format!("case {cases}: {} / {} points, {} / {} indices, first index difference at {:?}", got_p.len() / 3, want_p.len() / 3, got_i.len(), want_i.len(), k));
            }
        }
    }
    eprintln!("triangulate_wall: {} of {cases} equal ({triangles} triangles; points differ in {pts_bad}) {:?}", cases - bad, first);
    assert_eq!(cases, 300);
    assert_eq!(bad, 0);
}
