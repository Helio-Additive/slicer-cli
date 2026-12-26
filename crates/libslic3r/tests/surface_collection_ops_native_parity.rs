//! R1036: the Surface predicates, surfaces_could_merge and the SurfaceCollection queries and filters against the
//! pinned engine. tests/data/surface_collection_ops/gen.cpp, linked against the pin, printed 3,000 random
//! collections (zero to six surfaces of every SurfaceType, thickness / thickness_layers / bridge_angle from small
//! sets so that surfaces merge, expolygons with up to two holes; each surface's index is its extra_perimeters, which
//! none of these functions reads), two types, a type list and a point (a contour or hole vertex in a quarter of
//! the cases), and what the pin gives for them: Surface::area and the predicates (Surface.hpp 102-115),
//! surfaces_could_merge of every pair (291-298), SurfaceCollection::group, filter_by_type (both overloads),
//! filter_by_types, has, empty, size, any_internal_contains, any_bottom_contains, keep_type (both overloads),
//! keep_types, remove_type, remove_types, set_type, change_to_new_type and clear (SurfaceCollection.hpp 21-55,
//! SurfaceCollection.cpp 25-136). The port's functions on the same input print the same tokens.
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use libslic3r::surface::{surfaces_could_merge, Surface, SurfaceType};
use libslic3r::surface_collection::SurfaceCollection;
use std::io::Read;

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
    fn i(&mut self) -> i64 {
        self.s().parse().unwrap()
    }
    fn bits(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).unwrap())
    }
    fn poly(&mut self) -> Polygon {
        let n = self.n();
        Polygon::from_points((0..n).map(|_| Point::new(self.i(), self.i())).collect())
    }
    fn expoly(&mut self) -> ExPolygon {
        let h = self.n();
        let c = self.poly();
        let holes = (0..h).map(|_| self.poly()).collect();
        ExPolygon::with_holes(c, holes)
    }
}

fn poly(out: &mut Vec<String>, p: &Polygon) {
    out.push(p.points.len().to_string());
    for q in &p.points {
        out.push(q.x.to_string());
        out.push(q.y.to_string());
    }
}
fn expoly(out: &mut Vec<String>, e: &ExPolygon) {
    out.push(e.holes.len().to_string());
    poly(out, &e.contour);
    for h in &e.holes {
        poly(out, h);
    }
}
fn ids(out: &mut Vec<String>, ss: &[Surface]) {
    out.push(ss.len().to_string());
    out.extend(ss.iter().map(|s| s.extra_perimeters.to_string()));
}
fn index_of(coll: &SurfaceCollection, s: &Surface) -> String {
    coll.surfaces.iter().position(|t| std::ptr::eq(t, s)).unwrap().to_string()
}
fn b(v: bool) -> &'static str {
    if v {
        "1"
    } else {
        "0"
    }
}
/// The polygons (or expolygons) the pin's generator put into the output vector before the call: the expected
/// tokens after `tag` hold their count first; `appended` is how many the call adds.
fn prefill<T>(want: &[&str], at: usize, appended: usize, read: impl Fn(&mut Toks) -> T) -> Vec<T> {
    if want.get(at).is_none() {
        return Vec::new();
    }
    let total: usize = want[at + 1].parse().unwrap_or(0);
    let text = want[at + 2..].join(" ");
    let mut t = Toks { it: text.split_ascii_whitespace() };
    (0..total.saturating_sub(appended)).map(|_| read(&mut t)).collect()
}

#[test]
fn surface_collection_queries_and_filters_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/surface_collection_ops/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    let mut contains_bad = 0usize;
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let want: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let mut t = Toks { it: lhs.split_ascii_whitespace() };
        let n = t.n();
        let mut start: Vec<Surface> = Vec::new();
        for i in 0..n {
            let ty = SurfaceType::from_u8(t.n() as u8);
            let thickness = t.bits();
            let layers = t.n();
            let bridge = t.bits();
            let mut s = Surface::new(ty, t.expoly());
            s.thickness = thickness;
            s.thickness_layers = layers;
            s.bridge_angle = if bridge < 0.0 { None } else { Some(bridge) };
            s.extra_perimeters = i;
            start.push(s);
        }
        let t1 = SurfaceType::from_u8(t.n() as u8);
        let t2 = SurfaceType::from_u8(t.n() as u8);
        let ntl = t.n();
        let tl: Vec<SurfaceType> = (0..ntl).map(|_| SurfaceType::from_u8(t.n() as u8)).collect();
        let pt = Point::new(t.i(), t.i());

        let mut got: Vec<String> = Vec::new();
        for s in &start {
            got.push(format!("{:016x}", s.area().to_bits()));
            got.push(
                [
                    s.is_top(),
                    s.is_bottom(),
                    s.is_bridge(),
                    s.is_external(),
                    s.is_internal(),
                    s.is_floating_vertical_shell(),
                    s.surface_type.is_sub_top(),
                    s.is_solid(),
                    s.is_solid_infill(),
                    s.is_empty(),
                ]
                .iter()
                .map(|v| b(*v))
                .collect::<String>(),
            );
        }
        let mut m = String::from("m");
        for i in 0..n {
            for j in 0..n {
                m.push_str(b(surfaces_could_merge(&start[i], &start[j])));
            }
        }
        got.push(m);
        let coll = SurfaceCollection::from_surfaces(start.clone());
        let groups = coll.group();
        got.push("g".into());
        got.push(groups.len().to_string());
        for g in &groups {
            got.push(g.len().to_string());
            got.extend(g.iter().map(|s| index_of(&coll, s)));
        }
        let f = coll.filter_by_type(t1);
        got.push("f".into());
        got.push(f.len().to_string());
        got.extend(f.iter().map(|s| index_of(&coll, s)));
        let fs = coll.filter_by_types(&tl);
        got.push("fs".into());
        got.push(fs.len().to_string());
        got.extend(fs.iter().map(|s| index_of(&coll, s)));
        let appended: usize = start.iter().filter(|s| s.surface_type == t1).map(|s| 1 + s.expolygon.holes.len()).sum();
        let mut polys = prefill(&want, got.len(), appended, |t| t.poly());
        coll.filter_by_type_into(t1, &mut polys);
        got.push("fp".into());
        got.push(polys.len().to_string());
        for p in &polys {
            poly(&mut got, p);
        }
        got.push("h".into());
        got.push(b(coll.has(t1)).into());
        got.push(b(coll.empty()).into());
        got.push(coll.size().to_string());
        got.push("c".into());
        let (aic, abc) = (coll.any_internal_contains(&pt), coll.any_bottom_contains(&pt));
        got.push(b(aic).into());
        got.push(b(abc).into());
        if want.get(got.len() - 2) != Some(&b(aic)) || want.get(got.len() - 1) != Some(&b(abc)) {
            contains_bad += 1;
        }
        {
            let mut k = SurfaceCollection::from_surfaces(start.clone());
            let at = got.len();
            got.push("ke".into());
            let kept = start.iter().filter(|s| s.surface_type == t1).count();
            // The expected tokens after "ke": the kept ids, then the expolygons' count.
            let exps_at = at + 2 + kept;
            let mut exps = prefill(&want, exps_at - 1, n - kept, |t| t.expoly());
            k.keep_type_collect_exps(t1, &mut exps);
            ids(&mut got, &k.surfaces);
            got.push(exps.len().to_string());
            for e in &exps {
                expoly(&mut got, e);
            }
        }
        {
            let mut k = SurfaceCollection::from_surfaces(start.clone());
            k.keep_type(t1);
            got.push("k".into());
            ids(&mut got, &k.surfaces);
        }
        {
            let mut k = SurfaceCollection::from_surfaces(start.clone());
            k.keep_types(&tl);
            got.push("ks".into());
            ids(&mut got, &k.surfaces);
        }
        {
            let mut k = SurfaceCollection::from_surfaces(start.clone());
            k.remove_type(t1);
            got.push("r".into());
            ids(&mut got, &k.surfaces);
        }
        {
            let mut k = SurfaceCollection::from_surfaces(start.clone());
            k.remove_types(&tl);
            got.push("rs".into());
            ids(&mut got, &k.surfaces);
        }
        {
            let mut k = SurfaceCollection::from_surfaces(start.clone());
            k.set_type(t2);
            got.push("st".into());
            got.extend(k.surfaces.iter().map(|s| (s.surface_type as u8).to_string()));
        }
        {
            let mut k = SurfaceCollection::from_surfaces(start.clone());
            k.change_to_new_type(t1, t2);
            got.push("ct".into());
            got.extend(k.surfaces.iter().map(|s| (s.surface_type as u8).to_string()));
        }
        {
            let mut k = SurfaceCollection::from_surfaces(start.clone());
            if let Some(s) = k.surfaces.first_mut() {
                // Surface::clear (Surface.hpp 104) is expolygon.clear(); the port has no Surface::clear.
                s.expolygon.contour.points.clear();
                s.expolygon.holes.clear();
                got.push("cl".into());
                got.push(b(s.is_empty()).into());
                got.push(s.expolygon.holes.len().to_string());
            }
            k.clear();
            got.push("e".into());
            got.push(b(k.empty()).into());
            got.push(k.size().to_string());
        }
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                let at = got.iter().zip(&want).position(|(a, b)| a != b).unwrap_or(got.len().min(want.len()));
                first.push(format!(
                    "case {cases}: first difference at token {at}: got {:?} want {:?}",
                    &got[at.saturating_sub(3)..(at + 4).min(got.len())],
                    &want[at.saturating_sub(3)..(at + 4).min(want.len())]
                ));
            }
        }
    }
    eprintln!("Surface / SurfaceCollection queries: {cases} cases, {bad} mismatches ({contains_bad} in the contains templates)");
    assert_eq!(cases, 3000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}

/// R1036: surface_type_to_color_name of every SurfaceType (Surface.cpp 34-48) and
/// export_surface_type_legend_to_svg_box_size (50-53) against tests/data/surface_type_color/gen.cpp's output from
/// the pin. (SurfaceType(-1), the default arm, has no Rust enum value; the legend uses the port's
/// surface_type_invalid_color_name for it.)
#[test]
fn surface_type_colors_match_the_pin() {
    let text = std::fs::read_to_string(format!("{}/tests/data/surface_type_color/vectors.txt", env!("CARGO_MANIFEST_DIR"))).unwrap();
    let mut checked = 0;
    for line in text.lines() {
        let mut t = line.split_ascii_whitespace();
        match t.next().unwrap() {
            "box" => {
                let p = libslic3r::surface::export_surface_type_legend_to_svg_box_size();
                assert_eq!(format!("{} {}", p.x, p.y), format!("{} {}", t.next().unwrap(), t.next().unwrap()));
                checked += 1;
            }
            "-1" => {}
            n => {
                let ty = SurfaceType::from_u8(n.parse().unwrap());
                assert_eq!(libslic3r::surface::surface_type_to_color_name(ty), t.next().unwrap(), "type {n}");
                checked += 1;
            }
        }
    }
    assert_eq!(checked, 11);
}

/// R1036: SurfaceCollection::simplify (SurfaceCollection.cpp 9-22) against tests/data/surface_collection_simplify/
/// gen.cpp's output from the pin: 600 collections of up to three surfaces (jittered rings of 12 to 80 points with
/// up to two holes) at tolerances 0, 10, 250, 1000, 5000 and 20000; every resulting surface (its fields and
/// expolygon) equal.
#[test]
fn surface_collection_simplify_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/surface_collection_simplify/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    fn surfaces(t: &mut Toks) -> Vec<Surface> {
        let n = t.n();
        (0..n)
            .map(|_| {
                let ty = SurfaceType::from_u8(t.n() as u8);
                let thickness = t.bits();
                let layers = t.n();
                let bridge = t.bits();
                let extra = t.n();
                let mut s = Surface::new(ty, t.expoly());
                s.thickness = thickness;
                s.thickness_layers = layers;
                s.bridge_angle = if bridge < 0.0 { None } else { Some(bridge) };
                s.extra_perimeters = extra;
                s
            })
            .collect()
    }
    fn key(ss: &[Surface]) -> Vec<String> {
        let mut v = vec![ss.len().to_string()];
        for s in ss {
            v.push((s.surface_type as u8).to_string());
            v.push(format!("{:016x}", s.thickness.to_bits()));
            v.push(s.thickness_layers.to_string());
            v.push(format!("{:016x}", s.bridge_angle.unwrap_or(-1.0).to_bits()));
            v.push(s.extra_perimeters.to_string());
            expoly(&mut v, &s.expolygon);
        }
        v
    }
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let mut t = Toks { it: lhs.split_ascii_whitespace() };
        let tol = t.bits();
        let mut coll = SurfaceCollection::from_surfaces(surfaces(&mut t));
        coll.simplify(tol);
        let want = key(&surfaces(&mut Toks { it: rhs.split_ascii_whitespace() }));
        let got = key(&coll.surfaces);
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                let at = got.iter().zip(&want).position(|(a, b)| a != b).unwrap_or(got.len().min(want.len()));
                first.push(format!("case {cases} (tolerance {tol}): first difference at token {at} of {} / {}", got.len(), want.len()));
            }
        }
    }
    eprintln!("SurfaceCollection::simplify: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 600);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
