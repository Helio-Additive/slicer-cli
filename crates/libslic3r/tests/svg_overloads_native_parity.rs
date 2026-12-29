//! svg.rs SVG overloads under the C++ names against the text the pin's SVG writes (tests/data/svg_overloads/gen.cpp):
//! `open` (SvgOpen: `const char*` / `std::string`, with and without a bounding box) on a default SVG then add_comment,
//! draw, Close; the static `export_expolygons` with a `std::string` path and with ExPolygonAttributes
//! (SvgExportExpolygons). 72 files, line for line. The geometry is regenerated from the generator's xorshift stream.
use libslic3r::geometry::{BoundingBox, ExPolygon, Point, Polygon};
use libslic3r::svg::{ExPolygonAttributes, SvgExportExpolygons, SvgOpen, SVG};
use std::io::Read;

struct Rng(u64);
impl Rng {
    fn xs(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn rc(&mut self, s: i64) -> i64 {
        (self.xs() % (2 * s + 1) as u64) as i64 - s
    }
    fn rp(&mut self) -> Point {
        let x = self.rc(50000000);
        let y = self.rc(50000000);
        Point::new(x, y)
    }
    fn rpoly(&mut self, ccw: bool) -> Polygon {
        let n = 3 + (self.xs() % 6) as usize;
        let mut p = Polygon::from_points((0..n).map(|_| self.rp()).collect());
        if ccw != p.is_counter_clockwise() {
            p.reverse();
        }
        p
    }
    fn rex(&mut self) -> ExPolygon {
        let contour = self.rpoly(true);
        let mut holes = Vec::new();
        if self.xs() % 2 == 1 {
            holes.push(self.rpoly(false));
        }
        ExPolygon { contour, holes }
    }
    fn rw(&mut self) -> f64 {
        if self.xs() % 3 == 0 {
            0.0
        } else {
            (self.xs() % 400000) as f64
        }
    }
}

const COLORS: [&str; 6] = ["red", "green", "blue", "gray", "black", ""];

fn write_case(r: &mut Rng, c: usize, path: &str) {
    let kind = c % 6;
    let path_s = path.to_string();
    if kind <= 3 {
        let mut svg = SVG::default();
        svg.arrows = false;
        if kind == 0 {
            svg.open(path);
        } else if kind == 1 {
            SvgOpen::open((&path_s,), &mut svg);
        } else {
            let mn = r.rp();
            let dx = (1000000 + r.xs() % 90000000) as i64;
            let dy = (1000000 + r.xs() % 90000000) as i64;
            let mx = Point::new(mn.x + dx, mn.y + dy);
            let off = (r.xs() % 3000000) as i64;
            let flip = r.xs() % 2 == 1;
            let bb = BoundingBox::from_points_minmax(mn, mx);
            if kind == 2 {
                SvgOpen::open((path, &bb, off, flip), &mut svg);
            } else {
                SvgOpen::open((&path_s, &bb, off, flip), &mut svg);
            }
            let e = r.rex();
            svg.draw((&e, "grey", 0.5f32));
            let w = r.rw();
            svg.draw_outline((&e, "black", "blue", w));
        }
        svg.add_comment(&format!("case {c}"));
        svg.close();
    } else if kind == 4 {
        let ex = vec![r.rex(), r.rex()];
        let bb = BoundingBox::from_points_minmax(Point::new(-60000000, -60000000), Point::new(60000000, 60000000));
        let w = r.rw();
        if c % 12 == 4 {
            SvgExportExpolygons::export_expolygons((&path_s, &bb, ex.as_slice(), "red", "green", w));
        } else {
            SvgExportExpolygons::export_expolygons((&path_s, ex.as_slice(), "black", "blue", w));
        }
    } else {
        let mut v: Vec<(Vec<ExPolygon>, ExPolygonAttributes)> = Vec::new();
        let n = 1 + (r.xs() % 4) as usize;
        for k in 0..n {
            let mut ex = vec![r.rex()];
            if r.xs() % 2 == 1 {
                ex.push(r.rex());
            }
            let a = r.xs() % 4;
            let at = if a == 0 {
                ExPolygonAttributes::new()
            } else if a == 1 {
                ExPolygonAttributes::with_color(COLORS[(r.xs() % 5) as usize])
            } else if a == 2 {
                let (c1, c2, c3) = (COLORS[(r.xs() % 6) as usize], COLORS[(r.xs() % 6) as usize], COLORS[(r.xs() % 6) as usize]);
                let ow = (r.xs() % 200000) as i64;
                let op = (r.xs() % 5) as f32 / 4.0;
                let cp = COLORS[(r.xs() % 5) as usize];
                let rpts = if r.xs() % 3 == 0 { 0 } else { (r.xs() % 500000) as i64 };
                ExPolygonAttributes::with_3colors_full(c1, c2, c3, ow, op, cp, rpts)
            } else {
                let legend = format!("legend {k}");
                let (c1, c2, c3) = (COLORS[(r.xs() % 5) as usize], COLORS[(r.xs() % 6) as usize], COLORS[(r.xs() % 6) as usize]);
                let ow = (r.xs() % 200000) as i64;
                let op = (r.xs() % 5) as f32 / 4.0;
                let cp = COLORS[(r.xs() % 5) as usize];
                let rpts = if r.xs() % 2 == 0 { 0 } else { (r.xs() % 500000) as i64 };
                ExPolygonAttributes::with_legend_full(&legend, c1, c2, c3, ow, op, cp, rpts)
            };
            v.push((ex, at));
        }
        if c % 12 == 5 {
            SvgExportExpolygons::export_expolygons((path, v.as_slice()));
        } else {
            SvgExportExpolygons::export_expolygons((&path_s, v.as_slice()));
        }
    }
}

#[test]
fn svg_overloads_match_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/svg_overloads/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut want: Vec<Vec<String>> = Vec::new();
    for line in text.lines() {
        if let Some(rest) = line.strip_prefix("C ") {
            assert_eq!(rest.parse::<usize>().unwrap(), want.len());
            want.push(Vec::new());
        } else if let Some(rest) = line.strip_prefix("S ") {
            want.last_mut().unwrap().push(rest.to_string());
        } else if line == "S" {
            want.last_mut().unwrap().push(String::new());
        }
    }
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("svg_overloads_native_parity");
    std::fs::create_dir_all(&dir).unwrap();
    let mut r = Rng(0x89ABCDEF01234567);
    let mut bad = Vec::new();
    for (c, w) in want.iter().enumerate() {
        let path = dir.join(format!("svgo_{c}.svg"));
        let path = path.to_str().unwrap();
        write_case(&mut r, c, path);
        let got: Vec<String> = std::fs::read_to_string(path).unwrap_or_default().lines().map(|s| s.to_string()).collect();
        if &got != w {
            let k = got.iter().zip(w).position(|(a, b)| a != b);
            bad.push((c, got.len(), w.len(), k));
        }
    }
    eprintln!("svg overloads: {} of {} files equal; first differences {:?}", want.len() - bad.len(), want.len(), &bad[..bad.len().min(5)]);
    assert_eq!(want.len(), 72);
    assert!(bad.is_empty());
}
