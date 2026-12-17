//! Native parity of Surface.cpp get_extents (7-32) and Surface.hpp to_polygons (121-156),
//! to_expolygons (158-186), number_polygons (188-201) and polygons_append (204-244), every overload
//! under its C++ name, against vectors the pin's code wrote (tests/data/surface/gen.cpp).
use libslic3r::geometry::{BoundingBox, ExPolygon, Point, Polygon};
use libslic3r::surface::{get_extents, number_polygons, polygons_append, to_expolygons, to_polygons, Surface, SurfaceType};
use std::io::Read;

struct Toks<'a> {
    it: std::str::SplitAsciiWhitespace<'a>,
}
impl<'a> Toks<'a> {
    fn n(&mut self) -> usize {
        self.it.next().unwrap().parse().unwrap()
    }
    fn i(&mut self) -> i64 {
        self.it.next().unwrap().parse().unwrap()
    }
    fn poly(&mut self) -> Polygon {
        let n = self.n();
        Polygon::from_points((0..n).map(|_| Point::new(self.i(), self.i())).collect())
    }
    fn expoly(&mut self) -> ExPolygon {
        let h = self.n();
        let contour = self.poly();
        let holes = (0..h).map(|_| self.poly()).collect();
        ExPolygon::with_holes(contour, holes)
    }
}

fn poly(v: &mut Vec<i64>, p: &Polygon) {
    v.push(p.points.len() as i64);
    for q in &p.points {
        v.extend([q.x, q.y]);
    }
}
fn polys(v: &mut Vec<i64>, pp: &[Polygon]) {
    v.push(pp.len() as i64);
    for p in pp {
        poly(v, p);
    }
}
fn expolys(v: &mut Vec<i64>, ee: &[ExPolygon]) {
    v.push(ee.len() as i64);
    for e in ee {
        v.push(e.holes.len() as i64);
        poly(v, &e.contour);
        for h in &e.holes {
            poly(v, h);
        }
    }
}
fn bbox(v: &mut Vec<i64>, b: &BoundingBox) {
    v.extend([b.is_defined() as i64, b.min.x, b.min.y, b.max.x, b.max.y]);
}

#[test]
fn surface_helpers_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/surface/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut mismatches) = (0usize, 0usize);
    let mut first = Vec::new();
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let mut t = Toks { it: lhs.split_ascii_whitespace() };
        let m = t.n();
        let surfaces: Vec<Surface> = (0..m).map(|_| Surface::new(SurfaceType::Internal, t.expoly())).collect();
        let q = t.n();
        let ptrs: Vec<&Surface> = (0..q).map(|_| &surfaces[t.n()]).collect();
        let mut got = Vec::new();
        if m > 0 {
            bbox(&mut got, &get_extents(&surfaces[0]));
        } else {
            got.extend([0, 0, 0, 0, 0]);
        }
        bbox(&mut got, &get_extents(&surfaces));
        bbox(&mut got, &get_extents(&ptrs));
        if m > 0 {
            polys(&mut got, &to_polygons(&surfaces[0]));
        } else {
            got.push(0);
        }
        polys(&mut got, &to_polygons(&surfaces));
        polys(&mut got, &to_polygons(&ptrs));
        if m > 0 {
            polys(&mut got, &to_polygons(&surfaces[0].clone()));
        } else {
            got.push(0);
        }
        expolys(&mut got, &to_expolygons(&surfaces));
        expolys(&mut got, &to_expolygons(surfaces.clone()));
        expolys(&mut got, &to_expolygons(&ptrs));
        got.extend([number_polygons(&surfaces) as i64, number_polygons(&ptrs) as i64]);
        let mut d = Vec::new();
        polygons_append(&mut d, &surfaces);
        polys(&mut got, &d);
        let mut d = Vec::new();
        polygons_append(&mut d, surfaces.clone());
        polys(&mut got, &d);
        let mut d = Vec::new();
        polygons_append(&mut d, &ptrs);
        polys(&mut got, &d);
        let want: Vec<i64> = rhs
            .split_ascii_whitespace()
            .filter(|tok| !matches!(*tok, "E" | "P" | "X" | "N" | "A"))
            .map(|tok| tok.parse().unwrap())
            .collect();
        cases += 1;
        if got != want {
            mismatches += 1;
            if first.len() < 3 {
                first.push(line.chars().take(200).collect::<String>());
            }
        }
    }
    eprintln!("Surface helpers: {cases} cases, {mismatches} mismatches");
    assert_eq!(cases, 2000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
