//! The pin's `Slic3r::Triangulation::triangulate` (Triangulation.cpp) against triangulation.rs on
//! crates/cgal-min's constrained Delaunay triangulation: the index triples of every overload
//! (Points + HalfEdges, Polygon, Polygons, ExPolygon, ExPolygons with shared vertices through
//! `create_changes`), on the vectors that crates/cgal-min/tests/data/constrained_delaunay_triangulation_2/gen.cpp
//! prints in mode `tri` (star polygons, polygons with holes, rectangles with collinear points on
//! their sides, grids with constraints through grid vertices, collinear sets, large clouds with a
//! star of constraints). Also the TRIANGULATION_CGAL_CDT=0 arm (no triangles).

use std::io::Read;

use libslic3r::geometry::{ExPolygon, Point, Polygon};
use libslic3r::triangulation::{triangulate, triangulate_expolygon, triangulate_expolygons, triangulate_polygon, triangulate_polygons, HalfEdges, Indices};

fn parse_polygon(line: &str) -> Polygon {
    let t: Vec<i64> = line.split(' ').skip(1).map(|x| x.parse().unwrap()).collect();
    let n = t[0] as usize;
    Polygon::from_points((0..n).map(|k| Point::new(t[1 + 2 * k], t[2 + 2 * k])).collect())
}

fn parse_indices<'a, I: Iterator<Item = &'a str>>(lines: &mut I) -> Indices {
    let head: Vec<&str> = lines.next().unwrap().split(' ').collect();
    assert_eq!(head[0], "tri");
    let n: usize = head[1].parse().unwrap();
    (0..n)
        .map(|_| {
            let t: Vec<i32> = lines.next().unwrap().split(' ').skip(1).map(|x| x.parse().unwrap()).collect();
            [t[0], t[1], t[2]]
        })
        .collect()
}

#[test]
fn triangulation_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/triangulation/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let mut counts = [0usize; 5];
    let mut triangles = 0usize;
    let mut case = 0usize;
    while let Some(line) = lines.next() {
        let t: Vec<&str> = line.split(' ').collect();
        if std::env::var("TRI_TRACE").is_ok() {
            eprintln!("case {case}: {}", t[0]);
        }
        let (kind, got) = match t[0] {
            "points" => {
                let np: usize = t[1].parse().unwrap();
                let ne: usize = t[2].parse().unwrap();
                let points: Vec<Point> = (0..np)
                    .map(|_| {
                        let l: Vec<i64> = lines.next().unwrap().split(' ').skip(1).map(|x| x.parse().unwrap()).collect();
                        Point::new(l[0], l[1])
                    })
                    .collect();
                let edges: HalfEdges = (0..ne)
                    .map(|_| {
                        let l: Vec<u32> = lines.next().unwrap().split(' ').skip(1).map(|x| x.parse().unwrap()).collect();
                        (l[0], l[1])
                    })
                    .collect();
                (0, triangulate(&points, &edges).expect("triangulate"))
            }
            "polygon" => (1, triangulate_polygon(&parse_polygon(line)).expect("triangulate polygon")),
            "polygons" => {
                let k: usize = t[1].parse().unwrap();
                let ps: Vec<Polygon> = (0..k).map(|_| parse_polygon(lines.next().unwrap())).collect();
                (2, triangulate_polygons(&ps).expect("triangulate polygons"))
            }
            "expolygon" | "expolygons" => {
                let k: usize = t[1].parse().unwrap();
                let mut ex = Vec::with_capacity(k);
                for _ in 0..k {
                    let h: usize = lines.next().unwrap().split(' ').nth(1).unwrap().parse().unwrap();
                    let contour = parse_polygon(lines.next().unwrap());
                    let holes = (0..h).map(|_| parse_polygon(lines.next().unwrap())).collect();
                    ex.push(ExPolygon { contour, holes });
                }
                if t[0] == "expolygon" {
                    (3, triangulate_expolygon(&ex[0]).expect("triangulate expolygon"))
                } else {
                    (4, triangulate_expolygons(&ex).expect("triangulate expolygons"))
                }
            }
            other => panic!("unexpected line {other}"),
        };
        let want = parse_indices(&mut lines);
        assert_eq!(got, want, "case {case} ({line:.40}): triangles");
        counts[kind] += 1;
        triangles += want.len();
        case += 1;
    }
    eprintln!("Triangulation::triangulate: {} points+edges, {} polygon, {} polygons, {} expolygon, {} expolygons; {triangles} triangles equal", counts[0], counts[1], counts[2], counts[3], counts[4]);
    assert!(counts.iter().all(|&c| c > 0));
}

/// TRIANGULATION_CGAL_CDT=0: the earlier arm returns no triangles. Run in the same test binary
/// after the comparison above would race on the environment, so this checks the gate through a
/// child process of this test binary.
#[test]
fn triangulation_gate_off_returns_no_triangles() {
    if std::env::var("TRIANGULATION_GATE_CHILD").is_ok() {
        let square = Polygon::from_points(vec![Point::new(0, 0), Point::new(10, 0), Point::new(10, 10), Point::new(0, 10)]);
        let got = triangulate_polygon(&square).expect("triangulate");
        if std::env::var("TRIANGULATION_CGAL_CDT").as_deref() == Ok("0") {
            assert!(got.is_empty());
        } else {
            assert_eq!(got.len(), 2);
        }
        return;
    }
    for arm in ["0", "1"] {
        let exe = std::env::current_exe().expect("test binary");
        let status = std::process::Command::new(exe)
            .args(["--exact", "triangulation_gate_off_returns_no_triangles", "--test-threads=1"])
            .env("TRIANGULATION_GATE_CHILD", "1")
            .env("TRIANGULATION_CGAL_CDT", arm)
            .status()
            .expect("child test");
        assert!(status.success(), "TRIANGULATION_CGAL_CDT={arm}");
    }
}
