//! Native parity of the arrangement's object function on a box bed (Arrange.cpp 286-823,
//! arrange::auto_arranger: AutoArranger::objfunc, norm, dist_for_BOTTOM_LEFT, dist_to_bin, get_objfn and the
//! before_packing / on_preload hooks), driven through the placer as the arrangement drives it, against
//! vectors the pin wrote (tests/data/auto_arranger_objfunc/gen.cpp): per packed item whether it fits, its
//! translation, rotation and score, bit for bit.
use libslic3r::arrange::auto_arranger::auto_arranger_config;
use libslic3r::arrange::libnest2d::{_Box, _Item};
use libslic3r::arrange::nfpplacer::NofitPolyPlacer;
use libslic3r::arrange::ArrangeParams;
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
        let height = self.d();
        let temp = self.i() as i32;
        let prio = self.i() as i32;
        let ne = self.i() as usize;
        let mut it = _Item::new(ExPolygon::new(Polygon::from_points(pts)));
        it.set_translation(tr);
        it.set_rotation(rot);
        it.height = height;
        it.filament_temp_type = temp;
        it.set_priority(prio);
        for _ in 0..ne {
            let id = self.i() as i32;
            let ty = self.s().to_string();
            it.extrude_id_filament_types.insert(id, ty);
        }
        it
    }
}

#[test]
fn auto_arranger_objfunc_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/auto_arranger_objfunc/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut packs, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let mut r = Rd { t: lhs.split_ascii_whitespace().collect(), at: 1 };
        let (bw, bh) = (r.i(), r.i());
        let mut params = ArrangeParams::default();
        params.is_seq_print = r.i() != 0;
        params.allow_multi_materials_on_same_plate = r.i() != 0;
        params.accuracy = r.d() as f32;
        params.align_center.x = r.d();
        params.align_center.y = r.d();
        params.printable_height = r.d() as f32;
        params.clearance_height_to_rod = r.d() as f32;
        params.clearance_height_to_lid = r.d() as f32;
        params.allow_rotations = r.i() != 0;
        params.parallel = false;
        let count = r.i() as usize;
        let k = r.i() as usize;
        let fixed: Vec<_Item> = (0..k).map(|_| r.item()).collect();
        let m = r.i() as usize;
        let mut items: Vec<_Item> = (0..m).map(|_| r.item()).collect();
        if params.allow_rotations {
            for it in items.iter_mut() {
                it.allowed_rotations = vec![(0.0, 0), (std::f64::consts::PI / 2.0, 0)];
            }
        }
        let bed = _Box::new(Point::new(0, 0), Point::new(bw, bh));
        let (state, pconf) = auto_arranger_config(bed, &params);
        // AutoArranger::preload counts the items (the generator preloads k + m dummy items for m_item_count)
        let mut dummies: Vec<_Item> = (0..count).map(|_| _Item::new(ExPolygon::new(Polygon::from_points(vec![Point::new(0, 0), Point::new(1, 0), Point::new(0, 1)])))).collect();
        state.borrow_mut().preload(&mut dummies);
        assert_eq!(state.borrow().m_item_count, count);
        let mut placer = NofitPolyPlacer::new(bed);
        placer.configure(pconf);
        placer.preload(&fixed);
        let mut got: Vec<String> = Vec::new();
        for i in 0..m {
            let rest: Vec<_Item> = items[i + 1..].to_vec();
            let res = placer._trypack(&mut items[i], &rest);
            packs += 1;
            got.push((res.ok() as i32).to_string());
            got.push(items[i].translation().x.to_string());
            got.push(items[i].translation().y.to_string());
            got.push(format!("{:016x}", items[i].rotation().to_bits()));
            got.push(format!("{:016x}", res.score_.to_bits()));
            if res.ok() {
                placer.accept(&res);
            }
        }
        let want: Vec<String> = rhs.split_ascii_whitespace().map(|s| s.to_string()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {} (seq {}, k {k}, m {m}): want {:?} got {:?}", cases - 1, params.is_seq_print, want, got));
            }
        }
    }
    eprintln!("AutoArranger objfunc: {cases} cases, {packs} packed items, {bad} mismatching cases");
    assert_eq!(cases, 300);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
