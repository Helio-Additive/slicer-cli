//! svg.rs SVG against the text the pin's SVG writes (SVG.cpp; tests/data/svg_draw/gen.cpp): every `draw` and
//! `draw_outline` overload under the C++ names (SVG.hpp 45-75), draw_text, draw_legend, draw_grid, add_comment,
//! open with a bounding box (default and given offset, flipped or not, arrows on or off), Close and the static
//! export_expolygons overloads, over 60 files. The geometry is regenerated from the generator's xorshift stream.
use libslic3r::geometry::{BoundingBox, ExPolygon, Line, Point, Polygon, Polyline, ThickLine, ThickPolyline};
use libslic3r::surface::{Surface, SurfaceType};
use libslic3r::svg::SVG;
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
    fn rpl(&mut self) -> Polyline {
        let n = 2 + (self.xs() % 5) as usize;
        Polyline::from_points((0..n).map(|_| self.rp()).collect())
    }
    fn rw(&mut self) -> f64 {
        if self.xs() % 3 == 0 {
            0.0
        } else {
            (self.xs() % 400000) as f64
        }
    }
}

fn write_case(r: &mut Rng, c: usize, path: &str) {
    let kind = c % 4;
    if kind == 3 {
        let ex = vec![r.rex(), r.rex()];
        let bb = BoundingBox::from_points_minmax(Point::new(-60000000, -60000000), Point::new(60000000, 60000000));
        let w = r.rw();
        if c % 8 == 3 {
            SVG::export_expolygons_bbox(path, &bb, &ex, "red", "green", w);
        } else if c % 8 == 7 {
            SVG::export_expolygons(path, &ex, "black", "blue", w);
        }
        return;
    }
    let mn = r.rp();
    let dx = (1000000 + r.xs() % 90000000) as i64;
    let dy = (1000000 + r.xs() % 90000000) as i64;
    let mx = Point::new(mn.x + dx, mn.y + dy);
    let off = (r.xs() % 3000000) as i64;
    let flip = r.xs() % 2 == 1;
    let bb = BoundingBox::from_points_minmax(mn, mx);
    let mut svg = if kind == 0 { SVG::new_bbox_default(path, &bb) } else { SVG::new_bbox(path, &bb, off, flip) };
    svg.arrows = kind == 2;
    let l = Line::new(r.rp(), r.rp());
    let w = r.rw();
    svg.draw((&l, "black", w));
    let (a, b) = (r.rp(), r.rp());
    let (wa, wb) = ((r.xs() % 500000) as f64, (r.xs() % 500000) as f64);
    let tl = ThickLine::new(a, b, wa, wb);
    let w = r.rw();
    svg.draw((&tl, "lime", "black", w));
    let ls = vec![Line::new(r.rp(), r.rp()), Line::new(r.rp(), r.rp())];
    let w = r.rw();
    svg.draw((&ls, "red", w));
    let e = r.rex();
    let op = (r.xs() % 5) as f32 / 4.0;
    svg.draw((&e, "grey", op));
    let w = r.rw();
    svg.draw_outline((&e, "black", "blue", w));
    let es = vec![r.rex(), r.rex()];
    svg.draw((es.as_slice(), "yellow", op));
    let w = r.rw();
    svg.draw_outline((es.as_slice(), "black", "blue", w));
    let s = Surface::new(SurfaceType::Internal, r.rex());
    svg.draw((&s, "cyan", op));
    let w = r.rw();
    svg.draw_outline((&s, "black", "blue", w));
    let ss = vec![Surface::new(SurfaceType::Top, r.rex()), Surface::new(SurfaceType::Bottom, r.rex())];
    svg.draw((&ss, "magenta", op));
    let w = r.rw();
    svg.draw_outline((&ss, "black", "blue", w));
    let sp: Vec<&Surface> = vec![&ss[1], &ss[0]];
    svg.draw((&sp, "orange", op));
    let w = r.rw();
    svg.draw_outline((&sp, "black", "blue", w));
    let pg = r.rpoly(true);
    svg.draw((&pg, "grey"));
    let w = r.rw();
    svg.draw_outline((&pg, "black", w));
    let pgs = vec![r.rpoly(true), r.rpoly(false)];
    svg.draw((&pgs, "grey"));
    let w = r.rw();
    svg.draw_outline((&pgs, "green", w));
    let pl = r.rpl();
    let w = r.rw();
    svg.draw((&pl, "black", w));
    let pls = vec![r.rpl(), r.rpl()];
    let w = r.rw();
    svg.draw((&pls, "blue", w));
    let tls = vec![ThickLine::new(r.rp(), r.rp(), 100000.0, 200000.0), ThickLine::new(r.rp(), r.rp(), 0.0, 300000.0)];
    let w = r.rw();
    svg.draw((&tls, "lime", "black", w));
    let mut tps: Vec<ThickPolyline> = vec![ThickPolyline::default(), ThickPolyline::default()];
    for tp in tps.iter_mut() {
        tp.points = r.rpl().points;
        for _ in 0..tp.points.len() - 1 {
            let w1 = (r.xs() % 400000) as f64;
            let w2 = (r.xs() % 400000) as f64;
            tp.widths.push(w1);
            tp.widths.push(w2);
        }
    }
    let w = r.rw();
    svg.draw((&tps, "black", w));
    let w = r.rw();
    svg.draw((&tps, "lime", "black", w));
    let p = r.rp();
    let rad = if r.xs() % 2 == 1 { 0 } else { (r.xs() % 3000000) as i64 };
    svg.draw((&p, "black", rad));
    let ps = vec![r.rp(), r.rp(), r.rp()];
    let rad = (r.xs() % 3000000) as i64;
    svg.draw((ps.as_slice(), "red", rad));
    let cp: Vec<Point> = (0..4).map(|_| r.rp()).collect();
    let sc = (1 + r.xs() % 4) as f64 / 2.0;
    let w = r.rw();
    svg.draw((cp.as_slice(), sc, "grey", w));
    let cps = vec![cp.clone(), cp.clone()];
    let w = r.rw();
    svg.draw((cps.as_slice(), sc, "black", w));
    let tp = r.rp();
    let fs = (10 + r.xs() % 20) as i32;
    svg.draw_text(&tp, "text <&>", "red", fs);
    let lp = r.rp();
    svg.draw_legend(&lp, "legend", "blue");
    if kind != 0 {
        let sw = (10000 + r.xs() % 100000) as f64;
        let st = (2000000 + r.xs() % 8000000) as f64;
        svg.draw_grid(&bb, "gray", sw, st);
    }
    svg.add_comment("comment");
    svg.close();
}

#[test]
fn svg_draw_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/svg_draw/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    // the pin's files, by case
    let mut want: Vec<Vec<String>> = Vec::new();
    for row in text.lines() {
        if row.starts_with("C ") {
            want.push(Vec::new());
        } else if let Some(l) = row.strip_prefix("S ") {
            want.last_mut().unwrap().push(l.to_string());
        }
    }
    let dir = std::env::temp_dir().join(format!("svg_draw_native_parity_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut r = Rng(0x0123456789ABCDEF);
    let (mut bad, mut lines) = (0usize, 0usize);
    let mut first = Vec::new();
    for c in 0..60 {
        let path = dir.join(format!("svg_{c}.svg"));
        let path_s = path.to_str().unwrap().to_string();
        write_case(&mut r, c, &path_s);
        let got: Vec<String> = std::fs::read_to_string(&path).map(|t| t.lines().map(|l| l.to_string()).collect()).unwrap_or_default();
        lines += want[c].len();
        if got != want[c] {
            bad += 1;
            if first.len() < 3 {
                let k = got.iter().zip(want[c].iter()).position(|(a, b)| a != b).unwrap_or(got.len().min(want[c].len()));
                first.push(format!("file {c}: line {k} of {}/{}:\n want {:?}\n got  {:?}", want[c].len(), got.len(), want[c].get(k), got.get(k)));
            }
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
    eprintln!("SVG: 60 files, {lines} lines, {bad} differing files");
    assert_eq!(want.len(), 60);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
