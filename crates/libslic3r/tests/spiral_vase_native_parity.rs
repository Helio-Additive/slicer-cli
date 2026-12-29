//! Native parity of GCode/SpiralVase.cpp's SpiralVaseHelpers (distance, subtract, add, scale, dot,
//! nearest_point_on_line, nearest_point_on_lines; SpiralVase.cpp:12-71) against vectors the pin's
//! code wrote (tests/data/spiral_vase/gen.cpp): every float bit-equal.
use libslic3r::gcode::spiral_vase::spiral_vase_helpers::{add, distance, dot, nearest_point_on_line, nearest_point_on_lines, scale, subtract};
use libslic3r::gcode::spiral_vase::SpiralPoint;
use std::io::Read;

struct Toks<'a> {
    it: std::str::SplitAsciiWhitespace<'a>,
}

impl<'a> Toks<'a> {
    fn s(&mut self) -> &'a str {
        self.it.next().expect("token")
    }
    fn n(&mut self) -> usize {
        self.s().parse().expect("count")
    }
    fn f(&mut self) -> f32 {
        f32::from_bits(u32::from_str_radix(self.s(), 16).expect("float"))
    }
    fn p(&mut self) -> SpiralPoint {
        SpiralPoint::new(self.f(), self.f())
    }
}

fn pb(p: SpiralPoint) -> [u32; 2] {
    [p.x.to_bits(), p.y.to_bits()]
}

#[test]
fn spiral_vase_helpers_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/spiral_vase/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let names = ["distance", "subtract", "add", "scale", "dot", "nearest_point_on_line", "nearest_point_on_lines"];
    let mut mismatches = [0usize; 7];
    let (mut h_cases, mut l_cases) = (0usize, 0usize);
    let mut first = Vec::new();
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let mut t = Toks { it: lhs.split_ascii_whitespace() };
        let mut r = Toks { it: rhs.split_ascii_whitespace() };
        match t.s() {
            "h" => {
                h_cases += 1;
                let (a, b, c, factor) = (t.p(), t.p(), t.p(), t.f());
                let mut bad = [false; 6];
                bad[0] = distance(a, b).to_bits() != r.f().to_bits();
                bad[1] = pb(subtract(a, b)) != pb(r.p());
                bad[2] = pb(add(a, b)) != pb(r.p());
                bad[3] = pb(scale(a, factor)) != pb(r.p());
                bad[4] = dot(a, b).to_bits() != r.f().to_bits();
                let mut dist = -1.0f32;
                let np = nearest_point_on_line(c, a, b, &mut dist);
                let (want_np, want_dist) = (r.p(), r.f());
                bad[5] = pb(np) != pb(want_np) || dist.to_bits() != want_dist.to_bits();
                for (k, &is_bad) in bad.iter().enumerate() {
                    if is_bad {
                        mismatches[k] += 1;
                        if first.len() < 4 {
                            first.push(format!("{}: {line}", names[k]));
                        }
                    }
                }
            }
            "l" => {
                l_cases += 1;
                let p = t.p();
                let n = t.n();
                let points: Vec<SpiralPoint> = (0..n).map(|_| t.p()).collect();
                let mut found = false;
                let mut dist = -1.0f32;
                let got = nearest_point_on_lines(p, &points, &mut found, &mut dist);
                let (want_found, want_p, want_dist) = (r.n() != 0, r.p(), r.f());
                if found != want_found || pb(got) != pb(want_p) || dist.to_bits() != want_dist.to_bits() {
                    mismatches[6] += 1;
                    if first.len() < 4 {
                        first.push(format!("nearest_point_on_lines: {line}"));
                    }
                }
            }
            other => panic!("kind {other}"),
        }
    }
    eprintln!("cases: h {h_cases}, l {l_cases}; mismatches: {:?}", names.iter().zip(mismatches).collect::<Vec<_>>());
    assert_eq!((h_cases, l_cases), (6000, 2000));
    assert!(first.is_empty(), "{}", first.join("\n"));
}
