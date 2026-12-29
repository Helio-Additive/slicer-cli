//! Native parity of EdgeGrid::Grid (edge_grid.rs) built from polygons against vectors the pin's
//! EdgeGrid wrote (tests/data/edge_grid_cells/gen.cpp): the grid's bbox, resolution, rows and cols;
//! visit_cells_intersecting_box (cells and order, a visitor that stops early included) with each
//! visited cell's cell_data_range and the segment of every entry; closest_point_signed_distance
//! (contour, start point, distance and t bit for bit).
use libslic3r::edge_grid::EdgeGrid;
use libslic3r::geometry::{BoundingBox, Point, Polygon};
use std::io::Read;

#[test]
fn edge_grid_cells_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/edge_grid_cells/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut grids, mut queries, mut cells, mut bad) = (0usize, 0usize, 0usize, 0usize);
    let mut first = Vec::new();
    let mut grid = EdgeGrid::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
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
            let bb = grid.bbox();
            format!(" {} {} {} {} {} {} {}", bb.min.x, bb.min.y, bb.max.x, bb.max.y, grid.resolution(), grid.rows(), grid.cols())
        } else {
            queries += 1;
            let (lo, hi) = (Point::new(t[0], t[1]), Point::new(t[2], t[3]));
            let stop = t[4] as usize;
            let (pt, radius) = (Point::new(t[5], t[6]), t[7]);
            let mut g = String::new();
            let mut visited = 0usize;
            grid.visit_cells_intersecting_box(BoundingBox::from_points_minmax(lo, hi), |iy, ix| {
                cells += 1;
                let range = grid.cell_data_range_at(iy, ix);
                g.push_str(&format!(" {},{}:{}", iy, ix, range.len()));
                for &(ci, si) in range {
                    let seg = grid.segment((ci, si));
                    let ln = grid.line((ci, si));
                    g.push_str(&format!(" {}/{}/{}/{}/{}/{}", ci, si, seg.a.x, seg.a.y, seg.b.x, seg.b.y));
                    g.push_str(&format!("/{}/{}/{}/{}", ln.a.x, ln.a.y, ln.b.x, ln.b.y));
                }
                visited += 1;
                visited < stop
            });
            let r = grid.closest_point_signed_distance(&pt, radius);
            g.push_str(&format!(" | {} {} {} {:016x} {:016x}", r.valid() as i32, r.contour_idx as u64, r.start_point_idx as u64, r.distance.to_bits(), r.t.to_bits()));
            g
        };
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("row {}:\n want {}\n got  {}", grids + queries, &rhs.trim()[..rhs.trim().len().min(500)], &got.trim()[..got.trim().len().min(500)]));
            }
        }
    }
    eprintln!("EdgeGrid cells: {grids} grids, {queries} queries, {cells} cells visited, {bad} mismatches");
    assert_eq!((grids, queries), (120, 2400));
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
