//! geometry/point.rs `get_extents` overloads (PointsGetExtents implementations; Point.cpp 251-280) against the
//! engine's compiled get_extents<false / true>(Points), get_extents<false / true>(VecOfPoints) and
//! get_extents(std::vector<Vec2d>) (tests/data/point_get_extents/gen.cpp): 4,000 random point sets with empty,
//! single, duplicate and collinear points; defined, min and max equal.
use libslic3r::geometry::PointsGetExtents;
use libslic3r::geometry::{Point, PointF};
use std::io::Read;

struct Tok<'a> {
    t: Vec<&'a str>,
    at: usize,
}
impl<'a> Tok<'a> {
    fn s(&mut self) -> &'a str {
        let v = self.t[self.at];
        self.at += 1;
        v
    }
    fn i(&mut self) -> i64 {
        self.s().parse().unwrap()
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).unwrap())
    }
    fn pts(&mut self) -> Vec<Point> {
        let n = self.i() as usize;
        (0..n).map(|_| { let x = self.i(); let y = self.i(); Point::new(x, y) }).collect()
    }
    fn bb(&mut self) -> (bool, i64, i64, i64, i64) {
        (self.s() == "1", self.i(), self.i(), self.i(), self.i())
    }
}

#[test]
fn point_get_extents_match_the_engine() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/point_get_extents/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let bbt = |b: &libslic3r::geometry::BoundingBox| (b.is_defined(), b.min.x, b.min.y, b.max.x, b.max.y);
    for row in text.lines() {
        let mut t = Tok { t: row.split_ascii_whitespace().collect(), at: 1 };
        cases += 1;
        match t.t[0] {
            "A" => {
                let p = t.pts();
                assert_eq!(t.s(), "->");
                let (w0, w1) = (t.bb(), t.bb());
                if bbt(&PointsGetExtents::get_extents(&p, false)) != w0 || bbt(&PointsGetExtents::get_extents(p.as_slice(), true)) != w1 {
                    bad += 1;
                }
            }
            "B" => {
                let n = t.i() as usize;
                let v: Vec<Vec<Point>> = (0..n).map(|_| t.pts()).collect();
                assert_eq!(t.s(), "->");
                let (w0, w1) = (t.bb(), t.bb());
                if bbt(&PointsGetExtents::get_extents(&v, false)) != w0 || bbt(&PointsGetExtents::get_extents(v.as_slice(), true)) != w1 {
                    bad += 1;
                }
            }
            "D" => {
                let n = t.i() as usize;
                let v: Vec<PointF> = (0..n).map(|_| { let x = t.d(); let y = t.d(); PointF::new(x, y) }).collect();
                assert_eq!(t.s(), "->");
                let def = t.s() == "1";
                let want = [t.d().to_bits(), t.d().to_bits(), t.d().to_bits(), t.d().to_bits()];
                let b = PointsGetExtents::get_extents(&v, false);
                let got = [b.min.x.to_bits(), b.min.y.to_bits(), b.max.x.to_bits(), b.max.y.to_bits()];
                if b.is_defined() != def || (def && got != want) {
                    bad += 1;
                }
            }
            other => panic!("unexpected row {other}"),
        }
    }
    eprintln!("get_extents: {} of {cases} equal", cases - bad);
    assert_eq!(cases, 4000);
    assert_eq!(bad, 0);
}
