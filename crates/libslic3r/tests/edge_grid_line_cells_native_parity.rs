//! EdgeGrid's visit_cells_intersecting_line (edge_grid.rs: need_consider_eps false, and
//! visit_cells_intersecting_line_eps for true; EdgeGrid.hpp 291-366) against the pin
//! (tests/data/edge_grid_line_cells/gen.cpp): 150 grids, 3,000 segments inside the grid's box (endpoints on cell
//! boundaries and a few units off them included), the cells visited in order, a visitor that stops early.
use libslic3r::edge_grid::EdgeGrid;
use libslic3r::geometry::{Point, Polygon};
use std::io::Read;

#[test]
fn edge_grid_line_cells_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/edge_grid_line_cells/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut grids, mut queries, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    let mut grid = EdgeGrid::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        if row.starts_with('G') {
            grids += 1;
            let (res, np) = (t[0], t[1] as usize);
            let mut at = 2usize;
            let mut polys = Vec::new();
            for _ in 0..np {
                let n = t[at] as usize;
                polys.push(Polygon::from_points((0..n).map(|k| Point::new(t[at + 1 + 2 * k], t[at + 2 + 2 * k])).collect()));
                at += 1 + 2 * n;
            }
            grid = EdgeGrid::new();
            grid.create_from_polygons(&polys, res);
            continue;
        }
        queries += 1;
        let (p1, p2) = (Point::new(t[0], t[1]), Point::new(t[2], t[3]));
        let (eps, stop) = (t[4] != 0, t[5] as usize);
        let mut got = String::new();
        let mut visited = 0usize;
        let visitor = |iy: usize, ix: usize| {
            got.push_str(&format!(" {iy},{ix}"));
            visited += 1;
            visited < stop
        };
        if eps {
            grid.visit_cells_intersecting_line_eps(p1, p2, visitor);
        } else {
            grid.visit_cells_intersecting_line(p1, p2, visitor);
        }
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("query {queries} (eps {eps}):\n want {}\n got  {}", &rhs.trim()[..rhs.trim().len().min(300)], &got.trim()[..got.trim().len().min(300)]));
            }
        }
    }
    eprintln!("EdgeGrid line cells: {grids} grids, {queries} segments, {bad} differing");
    assert_eq!((grids, queries), (150, 3000));
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
