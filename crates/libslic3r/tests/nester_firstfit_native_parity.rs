//! Native parity of the arrangement's nester end to end on a box bed: AutoArranger::operator() (Arrange.cpp
//! 762-767; arrange::auto_arranger::AutoArranger::call), _Nester::execute (nester.hpp 911-926;
//! arrange::nester::execute), first-fit packItems (firstfit.hpp; arrange::firstfit::pack_items: the BBS sort,
//! the plates, fixed items, unfit items) and the placers' finalAlign(Box) (nfpplacer.hpp 1215-1363;
//! NofitPolyPlacer::final_align) written back into the caller's items, against vectors the pin wrote
//! (tests/data/nester_firstfit/gen.cpp): every item's translation, rotation, plate and inflation.
use libslic3r::arrange::auto_arranger::{auto_arranger_config, AutoArranger};
use libslic3r::arrange::libnest2d::{_Box, _Item};
use libslic3r::Coord;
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
fn nester_firstfit_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/nester_firstfit/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut nitems, mut bad) = (0usize, 0usize, 0usize);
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
        params.do_final_align = r.i() != 0;
        params.allow_rotations = r.i() != 0;
        params.min_obj_distance = r.i() as Coord;
        params.printable_height = 250.0;
        params.clearance_height_to_rod = 36.0;
        params.clearance_height_to_lid = 140.0;
        params.parallel = false;
        let k = r.i() as usize;
        let m = r.i() as usize;
        let mut all: Vec<_Item> = (0..m).map(|_| r.item()).collect();
        if params.allow_rotations {
            for it in all.iter_mut() {
                it.allowed_rotations = vec![(0.0, 0), (std::f64::consts::PI / 2.0, 0)];
            }
        }
        let mut excludes: Vec<_Item> = (0..k).map(|_| r.item()).collect();
        for it in excludes.iter_mut() {
            it.mark_as_fixed_in_bin(0);
        }
        let bed = _Box::new(Point::new(0, 0), Point::new(bw, bh));
        let (state, pconf) = auto_arranger_config(bed, &params);
        if !excludes.is_empty() {
            state.borrow_mut().preload(&mut excludes);
        }
        all.extend(excludes);
        AutoArranger::call(&state, &pconf, &mut all);
        let mut got: Vec<String> = Vec::new();
        for it in &all {
            got.push(it.translation().x.to_string());
            got.push(it.translation().y.to_string());
            got.push(format!("{:016x}", it.rotation().to_bits()));
            got.push(it.bin_id().to_string());
            got.push(it.inflation().to_string());
            nitems += 1;
        }
        let want: Vec<String> = rhs.split_ascii_whitespace().map(|s| s.to_string()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {} (k {k}, m {m}, seq {}, final {}, rot {}, dist {}): want {:?}\n got {:?}", cases - 1, params.is_seq_print, params.do_final_align, params.allow_rotations, params.min_obj_distance, want, got));
            }
        }
    }
    eprintln!("nester / first-fit: {cases} beds, {nitems} items, {bad} mismatching beds");
    assert_eq!(cases, 200);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
