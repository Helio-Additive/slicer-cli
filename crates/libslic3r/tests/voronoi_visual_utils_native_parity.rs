//! geometry/voronoi_visual_utils.rs on the faithful diagram (`boost-polygon-voronoi`) against Geometry/
//! VoronoiVisualUtils.hpp of the pin (tests/data/voronoi_visual_utils/gen.cpp): 300 diagrams of the edges of random
//! polygons; `color_exterior` of every infinite edge (the colors of every vertex and edge afterwards) and
//! `clip_infinite_edge` (with `retrieve_point`) of every infinite edge and `sample_curved_edge` (with boost's
//! `discretize`) of every finite curved edge, coordinates bit for bit. The 8 curved edges with a NaN end (the
//! unrepaired diagram's degenerate vertex) are where the pin's discretize never returns; the faithful diagram has the
//! same NaN vertices there, and they are not sampled.
use boost_polygon_voronoi as bpv;
use libslic3r::geometry::voronoi_visual_utils::{clip_infinite_edge, color_exterior, sample_curved_edge, Point, Segment};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

#[test]
fn voronoi_visual_utils_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/voronoi_visual_utils/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut vd = bpv::VoronoiDiagram::new();
    let mut segments: Vec<Segment> = Vec::new();
    let (mut cases, mut bad_colors, mut clips, mut bad_clips) = (0usize, 0usize, 0usize, 0usize);
    let (mut samples, mut bad_samples, mut hangs, mut bad_hangs) = (0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        match t[0] {
            "S" => {
                cases += 1;
                let n: usize = t[1].parse().unwrap();
                let mut segs32 = Vec::new();
                segments.clear();
                for k in 0..n {
                    let v: Vec<i32> = (0..4).map(|j| t[2 + 4 * k + j].parse().unwrap()).collect();
                    segs32.push([v[0], v[1], v[2], v[3]]);
                    segments.push(Segment::new(Point::new(v[0] as f64, v[1] as f64), Point::new(v[2] as f64, v[3] as f64)));
                }
                vd = bpv::VoronoiDiagram::new();
                bpv::construct_voronoi(&segs32, &mut vd);
                for e in 0..vd.edges().len() {
                    if vd.is_infinite(e) {
                        color_exterior(&mut vd, e);
                    }
                }
            }
            "C" => {
                let nv: usize = t[1].parse().unwrap();
                let mut got: Vec<String> = vec![nv.to_string()];
                got.extend(vd.vertices().iter().map(|v| v.color().to_string()));
                got.push(vd.edges().len().to_string());
                got.extend(vd.edges().iter().map(|e| e.color().to_string()));
                if got[..] != t[1..] || nv != vd.vertices().len() {
                    bad_colors += 1;
                }
            }
            "I" => {
                clips += 1;
                let ei: usize = t[1].parse().unwrap();
                let mut out = Vec::new();
                clip_infinite_edge(&vd, &[], &segments, ei, 2_000_000.0, &mut out);
                let want: Vec<f64> = t[3..].iter().map(|s| hd(s)).collect();
                let got: Vec<f64> = out.iter().flat_map(|p| [p.x(), p.y()]).collect();
                if got.len() != want.len() || got.iter().zip(&want).any(|(a, b)| a.to_bits() != b.to_bits()) {
                    bad_clips += 1;
                }
            }
            "Q" => {
                samples += 1;
                let ei: usize = t[1].parse().unwrap();
                let v0 = vd.edges()[ei].vertex0().unwrap();
                let v1 = vd.vertex1(ei).unwrap();
                let mut out = vec![
                    Point::new(vd.vertices()[v0].x(), vd.vertices()[v0].y()),
                    Point::new(vd.vertices()[v1].x(), vd.vertices()[v1].y()),
                ];
                sample_curved_edge(&vd, &[], &segments, ei, &mut out, 400.0);
                let want: Vec<f64> = t[3..].iter().map(|s| hd(s)).collect();
                let got: Vec<f64> = out.iter().flat_map(|p| [p.x(), p.y()]).collect();
                if got.len() != want.len() || got.iter().zip(&want).any(|(a, b)| a.to_bits() != b.to_bits()) {
                    bad_samples += 1;
                }
            }
            "H" => {
                // The pin's discretize does not return here: an end of the edge is a NaN vertex of the unrepaired
                // diagram (or the point lies on the segment's line). The faithful diagram has the same NaN vertex.
                hangs += 1;
                let ei: usize = t[1].parse().unwrap();
                let v0 = vd.edges()[ei].vertex0().unwrap();
                let v1 = vd.vertex1(ei).unwrap();
                let finite = [vd.vertices()[v0].x(), vd.vertices()[v0].y(), vd.vertices()[v1].x(), vd.vertices()[v1].y()]
                    .iter()
                    .all(|c| c.is_finite());
                if finite {
                    bad_hangs += 1;
                }
            }
            _ => panic!("bad line"),
        }
    }
    eprintln!("color_exterior: {} of {cases} diagrams equal; clip_infinite_edge: {} of {clips} equal", cases - bad_colors, clips - bad_clips);
    eprintln!("sample_curved_edge: {} of {samples} equal; {hangs} edges the pin cannot sample (NaN ends), {bad_hangs} of them finite here", samples - bad_samples);
    assert_eq!(cases, 300);
    assert_eq!((bad_colors, bad_clips, bad_samples, bad_hangs), (0, 0, 0, 0));
}
