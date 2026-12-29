//! Native parity of EdgeGrid::Grid (edge_grid.rs) built from polygons with its signed distance field, against
//! vectors the pin's EdgeGrid wrote (tests/data/edge_grid_sdf/gen.cpp): has_intersecting_edges, the contours'
//! open / closed / num_segments / get_segment, and for 40 points per grid signed_distance_bilinear,
//! signed_distance_edges (with on_segment) and signed_distance, bit for bit.
use libslic3r::edge_grid::EdgeGrid;
use libslic3r::geometry::{Point, Polygon};
use std::io::Read;

#[test]
fn edge_grid_sdf_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/edge_grid_sdf/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut grids, mut queries, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    let mut grid = EdgeGrid::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let got = if row.starts_with('G') {
            grids += 1;
            let res = t[0];
            let np = t[1] as usize;
            let mut at = 2usize;
            let mut polys = Vec::new();
            for _ in 0..np {
                let n = t[at] as usize;
                polys.push(Polygon::from_points((0..n).map(|k| Point::new(t[at + 1 + 2 * k], t[at + 2 + 2 * k])).collect()));
                at += 1 + 2 * n;
            }
            grid = EdgeGrid::new();
            grid.create_from_polygons(&polys, res);
            grid.calculate_sdf();
            let mut g = format!("{} {}", grid.has_intersecting_edges() as i32, grid.contours().len());
            for ct in grid.contours() {
                let s0 = ct.get_segment(0);
                g.push_str(&format!(" {} {} {} {} {} {} {}", ct.num_segments(), ct.open() as i32, ct.closed() as i32, s0.a.x, s0.a.y, s0.b.x, s0.b.y));
            }
            g
        } else {
            queries += 1;
            let pt = Point::new(t[0], t[1]);
            let radius = t[2];
            let bl = grid.signed_distance_bilinear(&pt);
            let e = grid.signed_distance_edges(&pt, radius);
            let sd = grid.signed_distance(&pt, radius);
            format!(
                "{:08x} {} {:016x} {} {} {:016x}",
                bl.to_bits(),
                e.is_some() as i32,
                e.map(|v| v.0).unwrap_or(0.0).to_bits(),
                e.map(|v| v.1 as i32).unwrap_or(0),
                sd.is_some() as i32,
                sd.unwrap_or(0.0).to_bits()
            )
        };
        if got != rhs.trim() {
            bad += 1;
            if first.len() < 5 {
                first.push(format!("{} | got {got}", row.chars().take(160).collect::<String>()));
            }
        }
    }
    eprintln!("EdgeGrid SDF: {grids} grids, {queries} queries, {bad} mismatches");
    assert_eq!((grids, queries), (150, 6000));
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
