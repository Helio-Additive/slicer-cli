//! TreeSupport.cpp's geometry helpers against the C++ at the pin: `dot_with_unscale`, `vsize2_with_unscale`, `normal`
//! (56-71), `move_inside_expoly` (275-399), `move_inside_expolys` (401-433), `find_closest_ex` (526-548),
//! `move_outside_expolys` (545-548), `is_inside_ex` over ExPolygons (550-566), `move_out_expolys` (569-597),
//! `bounding_box_middle` (599-602), `is_stable` (785-793) and `avoid_object_remove_extra_small_parts`, on random points, quadrilateral ExPolygons (some with
//! a hole), move distances and limits in millimetres (-1 to 5 mm, limits up to 20 mm or none).
//!
//! `tests/data/tree_support_helpers/vectors.txt.gz` is the output of `gen.cpp` beside it; the header of gen.cpp
//! describes the lines. Integers equal, doubles bit-equal.

use libslic3r::geometry::{BoundingBox, ExPolygon, Point, Polygon};
use libslic3r::support::tree_support::{
    avoid_object_remove_extra_small_parts, bounding_box_middle, dot_with_unscale, find_closest_ex, is_inside_ex, is_stable, move_inside_expoly, move_inside_expolys,
    move_out_expolys, move_outside_expolys, normal, vsize2_with_unscale,
};
use std::io::Read;

struct Tok<'a> {
    t: Vec<&'a str>,
    k: usize,
}
impl<'a> Tok<'a> {
    fn s(&mut self) -> &'a str {
        self.k += 1;
        self.t[self.k - 1]
    }
    fn i(&mut self) -> i64 {
        self.s().parse().expect("integer")
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).expect("double"))
    }
    fn pt(&mut self) -> Point {
        let x = self.i();
        let y = self.i();
        Point::new(x, y)
    }
    fn pts(&mut self) -> Vec<Point> {
        let n = self.i() as usize;
        (0..n).map(|_| self.pt()).collect()
    }
    fn expolygon(&mut self) -> ExPolygon {
        let contour = Polygon::from_points(self.pts());
        let holes = self.i() as usize;
        let holes = (0..holes).map(|_| Polygon::from_points(self.pts())).collect();
        ExPolygon::with_holes(contour, holes)
    }
    fn bar(&mut self) {
        assert_eq!(self.s(), "|");
    }
}

#[test]
fn tree_support_helpers_native_parity() {
    let path = format!("{}/tests/data/tree_support_helpers/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(&path).expect("vectors")).read_to_string(&mut text).expect("gzip");
    let (mut dots, mut moves, mut boxes, mut moved, mut stables, mut pieces) = (0, 0, 0, 0, 0, 0);
    for (n, line) in text.lines().enumerate() {
        let mut t = Tok { t: line.split_ascii_whitespace().collect(), k: 0 };
        match t.s() {
            "D" => {
                let a = t.pt();
                let b = t.pt();
                let scale = t.d();
                t.bar();
                assert_eq!(dot_with_unscale(a, b).to_bits(), t.d().to_bits(), "line {n}: dot_with_unscale");
                assert_eq!(vsize2_with_unscale(a).to_bits(), t.d().to_bits(), "line {n}: vsize2_with_unscale");
                assert_eq!(normal(a, scale), t.pt(), "line {n}: normal");
                dots += 1;
            }
            "E" => {
                let count = t.i() as usize;
                let mut polys: Vec<ExPolygon> = Vec::with_capacity(count);
                for _ in 0..count {
                    let contour = Polygon::from_points(t.pts());
                    let holes = t.i() as usize;
                    let holes = (0..holes).map(|_| Polygon::from_points(t.pts())).collect();
                    polys.push(ExPolygon::with_holes(contour, holes));
                }
                let p = t.pt();
                let distance = t.d();
                let max_move = t.d();
                t.bar();
                let mut q = p;
                let ok = move_inside_expoly(&polys[0], &mut q, distance, max_move);
                assert_eq!((ok as i64, q), (t.i(), t.pt()), "line {n}: move_inside_expoly");
                moved += (q != p) as usize;
                let mut q = p;
                let ok = move_inside_expolys(&polys, &mut q, distance, max_move);
                assert_eq!((ok as i64, q), (t.i(), t.pt()), "line {n}: move_inside_expolys");
                assert_eq!(find_closest_ex(p, &polys), t.pt(), "line {n}: find_closest_ex");
                assert_eq!(is_inside_ex(&polys, &p) as i64, t.i(), "line {n}: is_inside_ex");
                let mut q = p;
                let ok = move_outside_expolys(&polys, &mut q, distance, max_move);
                assert_eq!((ok as i64, q), (t.i(), t.pt()), "line {n}: move_outside_expolys");
                let (d, m) = (distance.abs(), if max_move == f64::MAX { 30.0 } else { max_move });
                let mut q = p;
                let ok = move_out_expolys(&polys, &mut q, d, m);
                assert_eq!((ok as i64, q), (t.i(), t.pt()), "line {n}: move_out_expolys");
                let avoid_count = t.i() as usize;
                let avoid: Vec<ExPolygon> = (0..avoid_count).map(|_| t.expolygon()).collect();
                let out_count = t.i() as usize;
                let want: Vec<ExPolygon> = (0..out_count).map(|_| t.expolygon()).collect();
                let got = avoid_object_remove_extra_small_parts(&polys[0], &avoid);
                assert_eq!(got, want, "line {n}: avoid_object_remove_extra_small_parts");
                pieces += got.len();
                let height = f32::from_bits(u32::from_str_radix(t.s(), 16).expect("float"));
                let stable = is_stable(height, &polys[0], 1.0);
                assert_eq!(stable as i64, t.i(), "line {n}: is_stable");
                stables += stable as usize;
                moves += 1;
            }
            "B" => {
                let mn = t.pt();
                let mx = t.pt();
                t.bar();
                let bb = BoundingBox::from_points_minmax(mn, mx);
                assert_eq!(bounding_box_middle(&bb), t.pt(), "line {n}: bounding_box_middle");
                boxes += 1;
            }
            other => panic!("line {n}: unknown tag {other}"),
        }
        assert_eq!(t.k, t.t.len(), "line {n}: tokens left");
    }
    assert_eq!((dots, moves, boxes), (1000, 1500, 500));
    assert!(moved > 300, "too few moved points: {moved}");
    assert!(pieces > 1000, "too few pieces kept: {pieces}");
    assert!(stables > 50 && stables < 1450, "is_stable answers too one-sided: {stables} of {moves}");
}
