//! geometry/voronoi_offset.rs `boost_polygon::signed_vertex_distances` (after `boost_polygon::annotate_inside_outside`)
//! on the faithful diagram (`boost-polygon-voronoi`) against VoronoiOffset.cpp 650 and 969-1010 of the pin
//! (tests/data/voronoi_signed_distances/gen.cpp): 300 diagrams of the lines of random star polygons, every third with
//! a hole; one signed distance per vertex, bit for bit.
use boost_polygon_voronoi as bpv;
use slicer::geometry::voronoi_offset::boost_polygon::{annotate_inside_outside, signed_vertex_distances};
use slicer::geometry::{Line, Point};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

#[test]
fn voronoi_signed_distances_match_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/voronoi_signed_distances/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut lines: Vec<Line> = Vec::new();
    let (mut cases, mut bad, mut vertices) = (0usize, 0usize, 0usize);
    let mut first = None;
    for row in text.lines() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        if t[0] == "S" {
            let n: usize = t[1].parse().unwrap();
            lines = (0..n)
                .map(|k| {
                    let v: Vec<i64> = (0..4).map(|j| t[2 + 4 * k + j].parse().unwrap()).collect();
                    Line::new(Point::new(v[0], v[1]), Point::new(v[2], v[3]))
                })
                .collect();
            continue;
        }
        cases += 1;
        let segs: Vec<[i32; 4]> = lines.iter().map(|l| [l.a.x as i32, l.a.y as i32, l.b.x as i32, l.b.y as i32]).collect();
        let mut vd = bpv::VoronoiDiagram::new();
        bpv::construct_voronoi(&segs, &mut vd);
        annotate_inside_outside(&mut vd, &lines);
        let d = signed_vertex_distances(&vd, &lines);
        let want: Vec<f64> = t[2..].iter().map(|s| hd(s)).collect();
        vertices += want.len();
        if d.len() != want.len() || d.iter().zip(&want).any(|(a, b)| a.to_bits() != b.to_bits()) {
            bad += 1;
            if first.is_none() {
                first = Some(format!("case {cases}: {} / {} vertices", d.len(), want.len()));
            }
        }
    }
    eprintln!("signed_vertex_distances: {} of {cases} diagrams equal ({vertices} vertices) {:?}", cases - bad, first);
    assert_eq!(cases, 300);
    assert_eq!(bad, 0);
}
