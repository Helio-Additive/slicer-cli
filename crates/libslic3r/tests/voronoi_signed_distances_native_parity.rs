//! geometry/voronoi_offset.rs `boost_polygon::signed_vertex_distances` (after `boost_polygon::annotate_inside_outside`)
//! on the faithful diagram (`boost-polygon-voronoi`) against VoronoiOffset.cpp 650 and 969-1010 of the pin
//! (tests/data/voronoi_signed_distances/gen.cpp): 300 diagrams of the lines of random star polygons, every third with
//! a hole; one signed distance per vertex, and `boost_polygon::skeleton_edges_rough` (VoronoiOffset.cpp 1535-1606,
//! threshold pi/3 or 2 pi/3) one point per edge, bit for bit (NaN as NaN).
use boost_polygon_voronoi as bpv;
use libslic3r::geometry::voronoi_offset::boost_polygon::{annotate_inside_outside, signed_vertex_distances, skeleton_edges_rough};
use libslic3r::geometry::{Line, Point};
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
    let (mut sk_cases, mut sk_bad, mut sk_points) = (0usize, 0usize, 0usize);
    let mut kinds = [0usize; 3];
    let mut vd = bpv::VoronoiDiagram::new();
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
        if t[0] == "K" {
            sk_cases += 1;
            let alpha = if sk_cases % 2 == 0 { std::f64::consts::PI / 3.0 } else { 2.0 * std::f64::consts::PI / 3.0 };
            let sk = skeleton_edges_rough(&vd, &lines, alpha);
            let want: Vec<u64> = t[2..].iter().map(|s| { let v = hd(s); if v.is_nan() { u64::MAX } else { v.to_bits() } }).collect();
            let got: Vec<u64> = sk.iter().flat_map(|p| [p.x, p.y]).map(|v| if v.is_nan() { u64::MAX } else { v.to_bits() }).collect();
            sk_points += sk.iter().filter(|p| !p.x.is_nan()).count();
            // Which branch of VoronoiOffset.cpp 1571-1600 produced each skeleton point: segment-segment,
            // point-segment (point_segment_dr_dl_thresholds) or point-point (point_point_dr_dl_thresholds).
            for (e, p) in sk.iter().enumerate() {
                if !p.x.is_nan() {
                    let twin = vd.edges()[e].twin().unwrap();
                    let c1 = vd.cells()[vd.edges()[e].cell().unwrap()];
                    let c2 = vd.cells()[vd.edges()[twin].cell().unwrap()];
                    kinds[c1.contains_point() as usize + c2.contains_point() as usize] += 1;
                }
            }
            if got != want {
                sk_bad += 1;
            }
            continue;
        }
        cases += 1;
        let segs: Vec<[i32; 4]> = lines.iter().map(|l| [l.a.x as i32, l.a.y as i32, l.b.x as i32, l.b.y as i32]).collect();
        vd = bpv::VoronoiDiagram::new();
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
    eprintln!(
        "skeleton_edges_rough: {} of {sk_cases} diagrams equal ({sk_points} skeleton points; segment-segment / point-segment / point-point {kinds:?})",
        sk_cases - sk_bad
    );
    assert_eq!(cases, 300);
    assert_eq!(sk_cases, 300);
    assert_eq!((bad, sk_bad), (0, 0));
    assert!(kinds.iter().all(|&k| k > 0), "every branch of skeleton_edges_rough runs: {kinds:?}");
}
