//! `VoronoiUtilsCgal::is_voronoi_diagram_planar_intersection` (VoronoiUtilsCgal.cpp 146-178) and
//! `VoronoiUtilsCgal::is_voronoi_diagram_planar_angle` (290-324) on the faithful boost::polygon
//! diagram against the pin's (tests/data/voronoi_planar_intersection/gen.cpp): both answers for 300
//! diagrams built without repair from star polygons, notched and nearly collinear polygons, fans of
//! chords and parallel strips.

use std::io::Read;

use boost_polygon_voronoi as bpv;
use libslic3r::geometry::voronoi_utils_cgal::VoronoiUtilsCgal;
use libslic3r::geometry::{Line, Point};

#[test]
fn is_voronoi_diagram_planar_intersection_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/voronoi_planar_intersection/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut non_planar, mut non_planar_angle) = (0usize, 0usize, 0usize);
    for line in text.lines() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        assert_eq!(t[0], "S");
        let n: usize = t[1].parse().unwrap();
        let segs: Vec<[i32; 4]> = (0..n).map(|k| [0, 1, 2, 3].map(|j| t[2 + 4 * k + j].parse().unwrap())).collect();
        assert_eq!(t[2 + 4 * n], "r");
        let want = t[3 + 4 * n] == "1";
        assert_eq!(t[4 + 4 * n], "a");
        let want_angle = t[5 + 4 * n] == "1";
        let mut vd = bpv::VoronoiDiagram::new();
        bpv::construct_voronoi(&segs, &mut vd);
        assert_eq!(VoronoiUtilsCgal::is_voronoi_diagram_planar_intersection(&vd), want, "case {cases}: {line}");
        let lines: Vec<Line> = segs.iter().map(|s| Line::new(Point::new(s[0] as i64, s[1] as i64), Point::new(s[2] as i64, s[3] as i64))).collect();
        assert_eq!(VoronoiUtilsCgal::is_voronoi_diagram_planar_angle(&vd, &lines), want_angle, "case {cases} (angle): {line}");
        non_planar += (!want) as usize;
        non_planar_angle += (!want_angle) as usize;
        cases += 1;
    }
    eprintln!("{cases} diagrams: {non_planar} not planar by intersection, {non_planar_angle} by angle");
    assert_eq!(cases, 300);
}
