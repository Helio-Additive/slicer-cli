//! Native parity of LinesBucketQueue (GCode/ConflictChecker.cpp 93-131, ConflictChecker.hpp 54-122, R1048
//! CONFLICT_QUEUE_LIBCXX_HEAP): after every `emplace_back_bucket` and every `getCurrBottomZ`, the order of the
//! std::priority_queue's underlying vector (each bucket pointer as its index into `line_buckets`) and the bottom z each
//! step returns, against tests/data/conflict_checker_queue/vectors.txt.gz, written by gen.cpp in that directory (the
//! pin's own code; see its header for the build): 1,500 queues of 1 to 17 buckets of 0 to 6 layers on shared grids.
use libslic3r::gcode::conflict_checker::{ExtrusionLayer, ExtrusionLayers, ExtrusionLayersType, LinesBucketQueue};
use libslic3r::geometry::Point;
use std::io::Read;

struct Tokens<'a> {
    it: std::str::SplitWhitespace<'a>,
}

impl<'a> Tokens<'a> {
    fn s(&mut self) -> &'a str {
        self.it.next().expect("token")
    }
    fn i(&mut self) -> i64 {
        self.s().parse().expect("integer")
    }
    fn f(&mut self) -> f32 {
        hexf(self.s())
    }
    fn heap(&mut self, tag: &str) -> Vec<usize> {
        assert_eq!(self.s(), tag);
        let n = self.i();
        (0..n).map(|_| self.i() as usize).collect()
    }
}

/// `%a` of a float printed through printf (a double): `0x1.99999ap-4`, `0x0p+0`, with a sign.
fn hexf(t: &str) -> f32 {
    let (neg, t) = match t.strip_prefix('-') {
        Some(r) => (true, r),
        None => (false, t),
    };
    let t = t.strip_prefix("0x").expect("hex float");
    let (mant, exp) = t.split_once('p').expect("exponent");
    let exp: i32 = exp.parse().expect("exponent");
    let (int_part, frac) = mant.split_once('.').unwrap_or((mant, ""));
    let mut v = u64::from_str_radix(int_part, 16).expect("mantissa") as f64;
    let mut scale = 1.0 / 16.0;
    for c in frac.chars() {
        v += c.to_digit(16).expect("digit") as f64 * scale;
        scale /= 16.0;
    }
    let v = v * 2f64.powi(exp);
    (if neg { -v } else { v }) as f32
}

#[test]
fn lines_bucket_queue_heap_as_the_pin() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/conflict_checker_queue/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gzip");
    let (mut queues, mut pushes, mut steps, mut rebuilds_seen) = (0usize, 0usize, 0usize, 0usize);
    for (row, line) in text.lines().enumerate() {
        let mut t = Tokens { it: line.split_whitespace() };
        assert_eq!(t.s(), "Q");
        let nb = t.i();
        let mut q = LinesBucketQueue::new();
        for b in 0..nb {
            assert_eq!(t.s(), "B");
            let nl = t.i();
            let mut els = ExtrusionLayers { layers: Vec::new(), type_: ExtrusionLayersType::Perimeters };
            for _ in 0..nl {
                let mut el = ExtrusionLayer::default();
                el.bottom_z = t.f();
                els.layers.push(el);
            }
            q.emplace_back_bucket(els, (b as usize + 1) as *const (), Point::new(0, 0));
            let want = t.heap("e");
            assert_eq!(q.line_bucket_ptr_queue, want, "queue after emplace_back_bucket {} of row {}", b + 1, row + 1);
            // libc++ grows the vector to 1, 2, 4, 8, 16: the queue is rebuilt after buckets 2, 3, 5, 9, 17.
            if [2, 3, 5, 9, 17].contains(&(b + 1)) {
                rebuilds_seen += 1;
            }
            pushes += 1;
        }
        loop {
            match t.s() {
                "g" => {
                    let want_z = t.f();
                    let z = q.get_curr_bottom_z();
                    assert_eq!(z.to_bits(), want_z.to_bits(), "getCurrBottomZ step {} of row {}", steps, row + 1);
                    let want = t.heap("h");
                    assert_eq!(q.line_bucket_ptr_queue, want, "queue after getCurrBottomZ of row {}", row + 1);
                    steps += 1;
                }
                "E" => break,
                other => panic!("row {}: unexpected token {other}", row + 1),
            }
        }
        assert!(!q.valid(), "row {}: the pin's queue ran empty", row + 1);
        queues += 1;
    }
    assert_eq!(queues, 1500);
    assert!(pushes > 10000 && steps > 5000 && rebuilds_seen > 2000, "{pushes} pushes, {steps} steps, {rebuilds_seen} rebuilds");
}
