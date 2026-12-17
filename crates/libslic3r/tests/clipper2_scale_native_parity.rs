//! clipper2/clipper_core.rs ScaleRect / ScalePath / ScalePaths / TransformPath / TransformPaths (clipper.core.h
//! 394-415, 512-597) against the pin's templates compiled with the engine's flags (tests/data/clipper2_scale/gen.cpp):
//! the C++-named entry points (`scale_rect`, `scale_path`, `scale_paths`, `transform_path`, `transform_paths`, the
//! instantiations clipper.h uses) and every other instantiation, results, error codes and throws (a zero scale or a
//! scale out of range: the engine's Clipper2 throws, the port returns the error) bit for bit.
use libslic3r::clipper2::*;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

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
        self.s().parse().expect("int")
    }
    fn d(&mut self) -> f64 {
        hd(self.s())
    }
    fn path_d(&mut self) -> PathD {
        let n = self.i() as usize;
        (0..n).map(|_| { let x = self.d(); let y = self.d(); PointD::new(x, y) }).collect()
    }
    fn path_64(&mut self) -> Path64 {
        let n = self.i() as usize;
        (0..n).map(|_| { let x = self.i(); let y = self.i(); Point64::new(x, y) }).collect()
    }
    fn arrow(&mut self) {
        assert_eq!(self.s(), "->");
    }
    /// `K` (a result follows) or `T` (the pin threw).
    fn thrown(&mut self) -> bool {
        match self.s() {
            "K" => false,
            "T" => true,
            other => panic!("expected K or T, got {other}"),
        }
    }
}

fn bits_d(p: &PathD) -> Vec<(u64, u64)> {
    p.iter().map(|q| (q.x.to_bits(), q.y.to_bits())).collect()
}
fn ints(p: &Path64) -> Vec<(i64, i64)> {
    p.iter().map(|q| (q.x, q.y)).collect()
}

#[test]
fn clipper2_scale_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/clipper2_scale/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut rects, mut paths, mut pathss, mut throws) = (0usize, 0usize, 0usize, 0usize);
    let mut bad: Vec<String> = Vec::new();
    for (ln, row) in text.lines().enumerate() {
        let mut t = Tok { t: row.split_ascii_whitespace().collect(), at: 1 };
        match t.t[0] {
            "R" => {
                rects += 1;
                let rd = RectD::new(t.d(), t.d(), t.d(), t.d());
                let r64 = Rect64::new(t.i(), t.i(), t.i(), t.i());
                let s = t.d();
                t.arrow();
                let a = scale_rect(&rd, s);
                let b = scale_rectd_from_64(&r64, s);
                let e = scale_rect64_from_64(&r64, s);
                let f = scale_rectd_from_d(&rd, s);
                let want_a = (t.i(), t.i(), t.i(), t.i());
                let want_b = (t.d().to_bits(), t.d().to_bits(), t.d().to_bits(), t.d().to_bits());
                let want_e = (t.i(), t.i(), t.i(), t.i());
                let want_f = (t.d().to_bits(), t.d().to_bits(), t.d().to_bits(), t.d().to_bits());
                if (a.left, a.top, a.right, a.bottom) != want_a
                    || (b.left.to_bits(), b.top.to_bits(), b.right.to_bits(), b.bottom.to_bits()) != want_b
                    || (e.left, e.top, e.right, e.bottom) != want_e
                    || (f.left.to_bits(), f.top.to_bits(), f.right.to_bits(), f.bottom.to_bits()) != want_f
                {
                    bad.push(format!("ScaleRect line {}", ln + 1));
                }
            }
            "P" => {
                paths += 1;
                let p = t.path_d();
                let q = t.path_64();
                let (sx, sy) = (t.d(), t.d());
                t.arrow();
                let mut ok = true;
                let mut e1 = 0i32;
                let a = scale_path(&p, sx, sy, &mut e1);
                if t.thrown() {
                    throws += 1;
                    ok &= a.is_err();
                } else {
                    let want_a = t.path_64();
                    let want_e1 = t.i() as i32;
                    ok &= a.map(|a| ints(&a) == ints(&want_a)).unwrap_or(false) && e1 == want_e1;
                }
                let mut e2 = 0i32;
                let b = scale_pathd_from_64_uniform(&q, sx, &mut e2);
                if t.thrown() {
                    throws += 1;
                    ok &= b.is_err();
                } else {
                    let want_b = t.path_d();
                    let want_e2 = t.i() as i32;
                    ok &= b.map(|b| bits_d(&b) == bits_d(&want_b)).unwrap_or(false) && e2 == want_e2;
                }
                let want_t = t.path_64();
                let want_u = t.path_d();
                ok &= ints(&transform_path(&p)) == ints(&want_t) && bits_d(&transform_pathd_from_64(&q)) == bits_d(&want_u);
                if !ok {
                    bad.push(format!("ScalePath / TransformPath line {}", ln + 1));
                }
            }
            "Q" => {
                pathss += 1;
                let n = t.i() as usize;
                let ps: PathsD = (0..n).map(|_| t.path_d()).collect();
                let m = t.i() as usize;
                let qs: Paths64 = (0..m).map(|_| t.path_64()).collect();
                let (sx, sy) = (t.d(), t.d());
                t.arrow();
                let mut ok = true;
                let mut e1 = 0i32;
                let a = scale_paths(&ps, sx, sy, &mut e1);
                if t.thrown() {
                    throws += 1;
                    ok &= a.is_err();
                } else {
                    let na = t.i() as usize;
                    let want_a: Paths64 = (0..na).map(|_| t.path_64()).collect();
                    let want_e1 = t.i() as i32;
                    ok &= a
                        .map(|a| a.len() == want_a.len() && a.iter().zip(&want_a).all(|(x, y)| ints(x) == ints(y)))
                        .unwrap_or(false)
                        && e1 == want_e1;
                }
                let mut e2 = 0i32;
                let b = scale_pathsd_from_64_uniform(&qs, sx, &mut e2);
                if t.thrown() {
                    throws += 1;
                    ok &= b.is_err();
                } else {
                    let nb = t.i() as usize;
                    let want_b: PathsD = (0..nb).map(|_| t.path_d()).collect();
                    let want_e2 = t.i() as i32;
                    ok &= b
                        .map(|b| b.len() == want_b.len() && b.iter().zip(&want_b).all(|(x, y)| bits_d(x) == bits_d(y)))
                        .unwrap_or(false)
                        && e2 == want_e2;
                }
                let nt = t.i() as usize;
                let want_t: Paths64 = (0..nt).map(|_| t.path_64()).collect();
                ok &= transform_paths(&ps).iter().map(ints).collect::<Vec<_>>() == want_t.iter().map(ints).collect::<Vec<_>>();
                if !ok {
                    bad.push(format!("ScalePaths / TransformPaths line {}", ln + 1));
                }
            }
            other => panic!("unexpected row {other}"),
        }
    }
    eprintln!(
        "ScaleRect {rects}, ScalePath / TransformPath {paths}, ScalePaths / TransformPaths {pathss} ({throws} throws); {} differences {:?}",
        bad.len(),
        &bad[..bad.len().min(5)]
    );
    assert_eq!((rects, paths, pathss), (2000, 1500, 500));
    assert!(throws > 0);
    assert!(bad.is_empty());
}
