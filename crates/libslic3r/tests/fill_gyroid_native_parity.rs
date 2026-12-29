//! Native parity of Fill/FillGyroid.cpp's static helpers make_one_period (65-103), make_wave
//! (32-63) and make_gyroid_waves (105-146) against vectors the pin's code wrote
//! (tests/data/fill_gyroid/gen.cpp): every point bit-equal.
use libslic3r::fill::fill_gyroid::{make_gyroid_waves, make_one_period, make_wave};
use libslic3r::geometry::Polyline;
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
    fn i(&mut self) -> i64 {
        self.s().parse().expect("integer")
    }
    fn b(&mut self) -> bool {
        self.n() != 0
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).expect("double"))
    }
}

fn polyline_bits(pl: &Polyline) -> Vec<i64> {
    pl.points.iter().flat_map(|p| [p.x, p.y]).collect()
}

#[test]
fn gyroid_helpers_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/fill_gyroid/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<&str, (usize, usize)>::new();
    let mut failures = Vec::new();
    let mut last_period: Vec<[f64; 2]> = Vec::new();
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let mut t = Toks { it: lhs.split_ascii_whitespace() };
        let mut r = Toks { it: rhs.split_ascii_whitespace() };
        let kind = t.s();
        let ok = match kind {
            "o" => {
                let (width, scale_factor, z_cos, z_sin) = (t.d(), t.d(), t.d(), t.d());
                let (vertical, flip, tolerance) = (t.b(), t.b(), t.d());
                let got = make_one_period(width, scale_factor, z_cos, z_sin, vertical, flip, tolerance);
                let n = r.n();
                let want: Vec<[f64; 2]> = (0..n).map(|_| [r.d(), r.d()]).collect();
                let ok = got.len() == want.len()
                    && got.iter().zip(&want).all(|(a, b)| a[0].to_bits() == b[0].to_bits() && a[1].to_bits() == b[1].to_bits());
                // make_wave of the next line takes the pin's period, so a difference here stays here.
                last_period = want;
                ok
            }
            "w" => {
                let (width, height, offset, scale_factor, z_cos, z_sin) = (t.d(), t.d(), t.d(), t.d(), t.d(), t.d());
                let (vertical, flip) = (t.b(), t.b());
                let got = make_wave(&last_period, width, height, offset, scale_factor, z_cos, z_sin, vertical, flip);
                let n = r.n();
                let want: Vec<i64> = (0..2 * n).map(|_| r.i()).collect();
                polyline_bits(&got) == want
            }
            "g" => {
                let (grid_z, density_adjusted, line_spacing, width, height) = (t.d(), t.d(), t.d(), t.d(), t.d());
                let got = make_gyroid_waves(grid_z, density_adjusted, line_spacing, width, height);
                let k = r.n();
                let want: Vec<Vec<i64>> = (0..k)
                    .map(|_| {
                        let n = r.n();
                        (0..2 * n).map(|_| r.i()).collect()
                    })
                    .collect();
                got.len() == want.len() && got.iter().zip(&want).all(|(a, b)| polyline_bits(a) == *b)
            }
            other => panic!("kind {other}"),
        };
        let entry = counts.entry(kind).or_default();
        entry.0 += 1;
        if !ok {
            entry.1 += 1;
            if failures.len() < 3 {
                failures.push(line.chars().take(300).collect::<String>());
            }
        }
    }
    eprintln!("cases (total, mismatches) per kind: {counts:?}");
    assert_eq!(counts.values().map(|c| c.0).sum::<usize>(), 950);
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}
