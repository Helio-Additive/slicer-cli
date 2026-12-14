//! EdgeGrid's contours (edge_grid.rs) against the pin (tests/data/edge_grid_contours/gen.cpp): a grid created from
//! open and closed polylines (`create(const std::vector<Points>&, resolution, open_polylines)`, EdgeGrid.cpp 52-73),
//! then for every contour num_segments, open, segment_idx_prev / segment_idx_next of every segment
//! (EdgeGrid.hpp 50-62) and get_segments (72-81).
use libslic3r::edge_grid::EdgeGrid;
use libslic3r::geometry::{Point, Polyline};
use std::io::Read;

#[test]
fn edge_grid_contours_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/edge_grid_contours/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut grids, mut contours, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        grids += 1;
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let (res, open, np) = (t[0], t[1] != 0, t[2] as usize);
        let mut at = 3usize;
        let mut pls = Vec::new();
        for _ in 0..np {
            let n = t[at] as usize;
            pls.push(Polyline::from_points((0..n).map(|k| Point::new(t[at + 1 + 2 * k], t[at + 2 + 2 * k])).collect()));
            at += 1 + 2 * n;
        }
        let mut grid = EdgeGrid::new();
        grid.create_from_polylines_flag(&pls, res, open);
        let mut got = format!("{}", grid.contours().len());
        for ct in grid.contours() {
            contours += 1;
            got.push_str(&format!(" [{} {}", ct.num_segments(), ct.open() as i32));
            // Contour::begin / end: the points of [begin, end)
            let pts: Vec<&Point> = ct.begin().take(ct.begin().len() - ct.end().len()).collect();
            got.push_str(&format!(" {}", pts.len()));
            for p in pts {
                got.push_str(&format!(" {} {}", p.x, p.y));
            }
            for i in 0..ct.num_segments() {
                if i > 0 || !ct.open() {
                    got.push_str(&format!(" {}", ct.segment_idx_prev(i)));
                } else {
                    got.push_str(" -");
                }
                got.push_str(&format!(" {}", ct.segment_idx_next(i)));
            }
            let ls = ct.get_segments();
            got.push_str(&format!(" | {}", ls.len()));
            for l in &ls {
                got.push_str(&format!(" {} {} {} {}", l.a.x, l.a.y, l.b.x, l.b.y));
            }
            got.push(']');
        }
        if got != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("grid {grids}:\n want {}\n got  {got}", rhs.trim()));
            }
        }
    }
    eprintln!("EdgeGrid contours: {grids} grids, {contours} contours, {bad} differing");
    assert_eq!(grids, 300);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
