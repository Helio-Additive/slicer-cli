//! Native parity of surfaces_append (Surface.hpp:247-285, all six overloads) and SurfaceCollection's
//! set / append (SurfaceCollection.hpp:57-73, eight overloads each) against vectors the pin's code wrote
//! (tests/data/surface_collection/gen.cpp): every resulting surface's type, thickness,
//! thickness_layers, bridge angle, extra perimeters and expolygon equal.
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use libslic3r::surface::{surfaces_append, surfaces_append_surfaces, Surface, SurfaceType};
use libslic3r::surface_collection::SurfaceCollection;
use std::io::Read;

const TYPES: [SurfaceType; 4] = [SurfaceType::Top, SurfaceType::Bottom, SurfaceType::Internal, SurfaceType::InternalSolid];

/// A C `%a` hex float.
fn hexf(s: &str) -> f64 {
    let (neg, body) = match s.strip_prefix('-') {
        Some(b) => (true, b),
        None => (false, s),
    };
    let body = body.strip_prefix("0x").expect("hex float");
    let (mant, exp) = body.split_once('p').expect("exponent");
    let (int_part, frac_part) = mant.split_once('.').unwrap_or((mant, ""));
    let mut v = u64::from_str_radix(int_part, 16).unwrap() as f64;
    let mut scale = 1.0 / 16.0;
    for c in frac_part.chars() {
        v += c.to_digit(16).unwrap() as f64 * scale;
        scale /= 16.0;
    }
    let v = v * 2f64.powi(exp.parse::<i32>().unwrap());
    if neg {
        -v
    } else {
        v
    }
}

struct Toks<'a> {
    it: std::str::SplitAsciiWhitespace<'a>,
}
impl<'a> Toks<'a> {
    fn s(&mut self) -> &'a str {
        self.it.next().unwrap()
    }
    fn n(&mut self) -> usize {
        self.s().parse().unwrap()
    }
    fn poly(&mut self) -> Polygon {
        let n = self.n();
        Polygon::from_points((0..n).map(|_| Point::new(self.s().parse().unwrap(), self.s().parse().unwrap())).collect())
    }
    fn expoly(&mut self) -> ExPolygon {
        let h = self.n();
        let c = self.poly();
        let holes = (0..h).map(|_| self.poly()).collect();
        ExPolygon::with_holes(c, holes)
    }
    fn surface(&mut self) -> Surface {
        let t = TYPES[self.n()];
        let thickness = hexf(self.s());
        let layers = self.n();
        let bridge = hexf(self.s());
        let extra = self.n();
        let mut s = Surface::new(t, self.expoly());
        s.thickness = thickness;
        s.thickness_layers = layers;
        s.bridge_angle = if bridge < 0.0 { None } else { Some(bridge) };
        s.extra_perimeters = extra;
        s
    }
    fn surfaces(&mut self) -> Vec<Surface> {
        let n = self.n();
        (0..n).map(|_| self.surface()).collect()
    }
}

fn key(ss: &[Surface]) -> Vec<String> {
    let mut v = vec![ss.len().to_string()];
    for s in ss {
        v.push(TYPES.iter().position(|t| *t == s.surface_type).unwrap().to_string());
        v.push(format!("{:016x}", s.thickness.to_bits()));
        v.push(s.thickness_layers.to_string());
        v.push(format!("{:016x}", s.bridge_angle.unwrap_or(-1.0).to_bits()));
        v.push(s.extra_perimeters.to_string());
        let e = &s.expolygon;
        v.push(e.holes.len().to_string());
        for p in std::iter::once(&e.contour).chain(e.holes.iter()) {
            v.push(p.points.len().to_string());
            for q in &p.points {
                v.push(q.x.to_string());
                v.push(q.y.to_string());
            }
        }
    }
    v
}

#[test]
fn surfaces_append_and_collection_set_append_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/surface_collection/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let mut t = Toks { it: lhs.split_ascii_whitespace() };
        let op = t.n();
        let start = t.surfaces();
        let nex = t.n();
        let ex: Vec<ExPolygon> = (0..nex).map(|_| t.expoly()).collect();
        let templ = t.surface();
        let other = t.surfaces();
        let ty = templ.surface_type;
        let result: Vec<Surface> = if op < 6 {
            let mut dst = start.clone();
            match op {
                0 => surfaces_append(&mut dst, &ex, ty),
                1 => surfaces_append(&mut dst, &ex, &templ),
                2 => surfaces_append_surfaces(&mut dst, other.clone()),
                3 => surfaces_append(&mut dst, ex.clone(), ty),
                4 => surfaces_append(&mut dst, ex.clone(), &templ),
                _ => surfaces_append_surfaces(&mut dst, other.clone()),
            }
            dst
        } else {
            let mut coll = SurfaceCollection::from_surfaces(start.clone());
            let oc = SurfaceCollection::from_surfaces(other.clone());
            let k = (op - 6) % 8;
            let set = op < 14;
            match (set, k) {
                (true, 0) => coll.set_from_collection(&oc),
                (true, 1) => coll.set_from_collection_owned(oc),
                (true, 2) => coll.set(&ex, ty),
                (true, 3) => coll.set(&ex, &templ),
                (true, 4) | (true, 7) => coll.set_surfaces(other.clone()),
                (true, 5) => coll.set(ex.clone(), ty),
                (true, 6) => coll.set(ex.clone(), &templ),
                (false, 0) | (false, 1) => coll.append_collection(&oc),
                (false, 2) => coll.append(&ex, ty),
                (false, 3) => coll.append(&ex, &templ),
                (false, 5) => coll.append(ex.clone(), ty),
                (false, 6) => coll.append(ex.clone(), &templ),
                _ => coll.append_surfaces(other.clone()),
            }
            coll.surfaces
        };
        let want: Vec<String> = {
            let mut r = Toks { it: rhs.split_ascii_whitespace() };
            key(&r.surfaces())
        };
        cases += 1;
        if key(&result) != want {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("op {op}: {}", line.chars().take(160).collect::<String>()));
            }
        }
    }
    eprintln!("surfaces_append / SurfaceCollection::set / append: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 2200);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
