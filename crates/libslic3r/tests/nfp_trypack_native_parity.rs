//! Native parity of the arrangement placer's trypack / accept (nfpplacer.hpp:564-585, 793-1061;
//! arrange::nfpplacer::NofitPolyPlacer) against vectors the pin's _NofitPolyPlacer<ExPolygon, Box> wrote
//! (tests/data/nfp_trypack/gen.cpp): a box bed, 0 to 3 preloaded items, 1 to 3 items packed in turn with
//! their allowed rotations and inflations, the default object function with the CENTER, BOTTOM_LEFT and
//! DONT_ALIGN alignments and accuracies 0.65, 1 and 0.3: the norm, and per item whether it fits, its
//! translation, rotation, inflation, raw-shape flag and score, bit for bit.
use libslic3r::arrange::libnest2d::{NfpPConfig, NfpPConfigAlignment, _Box, _Item};
use libslic3r::arrange::nfpplacer::NofitPolyPlacer;
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use std::io::Read;

struct Rd<'a> {
    t: Vec<&'a str>,
    at: usize,
}

impl<'a> Rd<'a> {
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
    fn item(&mut self) -> _Item {
        let n = self.i() as usize;
        let pts: Vec<Point> = (0..n).map(|_| Point::new(self.i(), self.i())).collect();
        let tr = Point::new(self.i(), self.i());
        let rot = self.d();
        let infl = self.i();
        let raw = self.i() != 0;
        let expected = self.i();
        let mut it = _Item::new(ExPolygon::new(Polygon::from_points(pts)));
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
fn trypack_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/nfp_trypack/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut packs, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let mut r = Rd { t: lhs.split_ascii_whitespace().collect(), at: 1 };
        let (bx0, by0, bx1, by1) = (r.i(), r.i(), r.i(), r.i());
        let al = r.i();
        let acc = r.d();
        let norm_want = r.s().to_string();
        let k = r.i() as usize;
        let fixed: Vec<_Item> = (0..k).map(|_| r.item()).collect();
        let m = r.i() as usize;
        let mut items: Vec<_Item> = Vec::new();
        for _ in 0..m {
            let mut it = r.item();
            let nr = r.i() as usize;
            it.allowed_rotations = (0..nr).map(|_| (r.d(), r.i() as _)).collect();
            items.push(it);
        }
        let mut placer = NofitPolyPlacer::new(_Box::new(Point::new(bx0, by0), Point::new(bx1, by1)));
        let mut cfg = NfpPConfig::default();
        cfg.alignment = match al {
            0 => NfpPConfigAlignment::Center,
            1 => NfpPConfigAlignment::BottomLeft,
            _ => NfpPConfigAlignment::DontAlign,
        };
        cfg.accuracy = acc as f32;
        cfg.parallel = false;
        placer.configure(cfg);
        placer.preload(&fixed);
        let mut got: Vec<String> = Vec::new();
        for it in items.iter_mut() {
            let res = placer._trypack(it, &[]);
            packs += 1;
            got.push((res.ok() as i32).to_string());
            got.push(it.translation().x.to_string());
            got.push(it.translation().y.to_string());
            got.push(format!("{:016x}", it.rotation().to_bits()));
            got.push(format!("{:016x}", res.score_.to_bits()));
            got.push(it.inflation().to_string());
            got.push((it.use_raw_shape() as i32).to_string());
            if res.ok() {
                placer.accept(&res);
            }
        }
        let want: Vec<String> = rhs.split_ascii_whitespace().map(|s| s.to_string()).collect();
        cases += 1;
        let norm_got = format!("{:016x}", placer.norm_.to_bits());
        if got != want || norm_got != norm_want {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {} (al {al}, acc {acc}, k {k}, m {m}): want {:?} got {:?}; norm {norm_want} / {norm_got}", cases - 1, want, got));
            }
        }
    }
    eprintln!("trypack: {cases} cases, {packs} packed items, {bad} mismatching cases");
    assert_eq!(cases, 400);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
