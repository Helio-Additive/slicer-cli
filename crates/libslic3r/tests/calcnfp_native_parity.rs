//! Native parity of the placer's CONVEX_ONLY calcnfp (nfpplacer.hpp:613-702; arrange::nfpplacer::calcnfp,
//! with nfp::subtract = diff_ex) against vectors the pin's private _NofitPolyPlacer::calcnfp wrote
//! (tests/data/calcnfp/gen.cpp): 0 to 5 placed items (translated, rotated, inflated, bed-flush with the
//! expected inflation cached), box beds of random size, of the item's size in one or both axes and smaller
//! than the item; every NFP's contour and holes equal.
use libslic3r::arrange::libnest2d::{_Box, _Item};
use libslic3r::arrange::nfpplacer::calcnfp;
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use std::io::Read;

struct Rd<'a> {
    t: Vec<&'a str>,
    at: usize,
}

impl<'a> Rd<'a> {
    fn i(&mut self) -> i64 {
        let v = self.t[self.at].parse().unwrap();
        self.at += 1;
        v
    }
    fn d(&mut self) -> f64 {
        let v = f64::from_bits(u64::from_str_radix(self.t[self.at], 16).unwrap());
        self.at += 1;
        v
    }
    fn pts(&mut self) -> Vec<Point> {
        let n = self.i() as usize;
        (0..n).map(|_| {
            let x = self.i();
            let y = self.i();
            Point::new(x, y)
        })
        .collect()
    }
    fn item(&mut self) -> _Item {
        let p = self.pts();
        let tr = Point::new(self.i(), self.i());
        let rot = self.d();
        let infl = self.i();
        let raw = self.i() != 0;
        let expected = self.i();
        let mut it = _Item::new(ExPolygon::new(Polygon::from_points(p)));
        it.set_inflation(infl as _);
        it.set_translation(tr);
        it.set_rotation(rot);
        it.set_use_raw_shape(raw);
        if raw {
            it.cache_expected_infl_trans_shape(expected as _);
        }
        it
    }
}

#[test]
fn calcnfp_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/calcnfp/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let mut r = Rd { t: lhs.split_ascii_whitespace().collect(), at: 1 };
        let (bx0, by0, bx1, by1) = (r.i(), r.i(), r.i(), r.i());
        let k = r.i() as usize;
        let items: Vec<_Item> = (0..k).map(|_| r.item()).collect();
        let trsh = r.item();
        let bed = _Box::new(Point::new(bx0, by0), Point::new(bx1, by1));
        let refs: Vec<&_Item> = items.iter().collect();
        let nfps = calcnfp(&refs, &trsh, &bed);
        let mut got: Vec<i64> = vec![nfps.len() as i64];
        for e in &nfps {
            got.push(e.contour.points.len() as i64);
            for q in &e.contour.points {
                got.extend([q.x, q.y]);
            }
            got.push(e.holes.len() as i64);
            for h in &e.holes {
                got.push(h.points.len() as i64);
                for q in &h.points {
                    got.extend([q.x, q.y]);
                }
            }
        }
        let want: Vec<i64> = rhs.split_ascii_whitespace().map(|s| s.parse().unwrap()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("{} | want {:?} | got {:?}", row.chars().take(160).collect::<String>(), &want[..want.len().min(14)], &got[..got.len().min(14)]));
            }
        }
    }
    eprintln!("calcnfp: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 2000);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
