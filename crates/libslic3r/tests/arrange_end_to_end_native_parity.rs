//! Native parity of arrangement::arrange end to end on rectangular and circular beds (Arrange.cpp 1195-1236 `arrange` with
//! process_arrangeable, 915-1099 `_arrange`, the AutoArranger, the nester, first-fit and finalAlign;
//! arrange::arrange) against vectors the pin's arrange wrote (tests/data/arrange_end_to_end/gen.cpp): 2 to 8
//! convex and concave items, 0 to 2 unselected (fixed) items, min_obj_distance, inflation, bed shrink,
//! allow_rotations, align_to_y_axis and sequential printing: every arrangeable's translation, rotation, plate
//! and order, bit for bit.
use libslic3r::arrange::{arrange_bambu, ArrangeParams, ArrangePolygon};
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use libslic3r::Coord;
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
    fn ap(&mut self) -> ArrangePolygon {
        let n = self.i() as usize;
        let pts: Vec<Point> = (0..n).map(|_| Point::new(self.i(), self.i())).collect();
        let mut ap = ArrangePolygon::default();
        ap.poly = ExPolygon::new(Polygon::from_points(pts));
        ap.translation = Point::new(self.i(), self.i());
        ap.rotation = self.d();
        ap.inflation = self.i() as Coord;
        ap.bed_idx = self.i() as i32;
        ap.priority = self.i() as i32;
        ap.height = self.d();
        ap.first_bed_temp = self.i() as i32;
        let ne = self.i() as usize;
        for _ in 0..ne {
            let id = self.i() as i32;
            let ty = self.s().to_string();
            ap.extrude_id_filament_types.insert(id, ty);
        }
        ap
    }
}

#[test]
fn arrange_end_to_end_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/arrange_end_to_end/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut nitems, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let mut r = Rd { t: lhs.split_ascii_whitespace().collect(), at: 1 };
        let nb = r.i() as usize;
        let bed: Vec<Point> = (0..nb).map(|_| Point::new(r.i(), r.i())).collect();
        let mut params = ArrangeParams::default();
        params.is_seq_print = r.i() != 0;
        params.allow_rotations = r.i() != 0;
        params.align_to_y_axis = r.i() != 0;
        params.do_final_align = r.i() != 0;
        params.min_obj_distance = r.i() as Coord;
        let shrink = r.d() as f32;
        params.bed_shrink_x = shrink;
        params.bed_shrink_y = shrink;
        params.accuracy = r.d() as f32;
        params.printable_height = r.d() as f32;
        params.clearance_height_to_rod = 36.0;
        params.clearance_height_to_lid = 140.0;
        params.parallel = false;
        let m = r.i() as usize;
        let mut selected: Vec<ArrangePolygon> = (0..m).map(|_| r.ap()).collect();
        let k = r.i() as usize;
        let unselected: Vec<ArrangePolygon> = (0..k).map(|_| r.ap()).collect();
        assert!(arrange_bambu(&mut selected, &unselected, &bed, &params), "a rectangular or circular bed");
        let mut got: Vec<String> = Vec::new();
        for ap in &selected {
            got.push(ap.translation.x.to_string());
            got.push(ap.translation.y.to_string());
            got.push(format!("{:016x}", ap.rotation.to_bits()));
            got.push(ap.bed_idx.to_string());
            got.push(ap.itemid.to_string());
            nitems += 1;
        }
        let want: Vec<String> = rhs.split_ascii_whitespace().map(|s| s.to_string()).collect();
        cases += 1;
        if got != want {
            if std::env::var("ARRANGE_E2E_LIST").is_ok() {
                let kind = if nb == 4 { "box" } else if nb > 40 { "circle" } else { "polygon" };
                let diff = got.iter().zip(want.iter()).position(|(a, b)| a != b).unwrap_or(0);
                eprintln!("MISMATCH case {} {kind} seq {} items {m}: first diff field {diff}: got {} want {}", cases - 1, params.is_seq_print, got[diff], want[diff]);
            }
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {} (m {m}, k {k}, seq {}, rot {}, yaxis {}, dist {}): want {:?}\n got {:?}", cases - 1, params.is_seq_print, params.allow_rotations, params.align_to_y_axis, params.min_obj_distance, want, got));
            }
        }
    }
    eprintln!("arrange end to end: {cases} beds, {nitems} items, {bad} mismatching beds");
    assert_eq!(cases, 280);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
