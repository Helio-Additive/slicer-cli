//! Native parity of ExtrusionEntity.cpp / ExtrusionEntity.hpp: polygons_covered_by_width and
//! polygons_covered_by_spacing (the out-parameter overloads of ExtrusionPath 55-68, ExtrusionMultiPath
//! 97-107 and ExtrusionLoop 432-442, and the returning overloads of hpp 183-186), collect_points (hpp
//! 347, 480-485, 553-558) and as_polylines (hpp 192), against vectors the pin's code wrote
//! (tests/data/extrusion_entity_covered/gen.cpp); and ExtrusionEntityCollection's
//! polygons_covered_by_width / _spacing (ExtrusionEntityCollection.cpp:101-111), collect_points and
//! collect_polylines (hpp 132-140) over nested collections: every polygon and point equal.
use libslic3r::extrusion_entity::{
    ExtrusionEntity, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionMultiPath,
    ExtrusionPath, ExtrusionRole,
};
use libslic3r::geometry::{Point, Polygon, Polyline};
use std::io::Read;

fn f(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("float"))
}

fn flat_polygons(pp: &[Polygon]) -> Vec<i64> {
    let mut v = vec![pp.len() as i64];
    for p in pp {
        v.push(p.points.len() as i64);
        for q in &p.points {
            v.extend([q.x, q.y]);
        }
    }
    v
}

fn flat_points(pts: &[Point]) -> Vec<i64> {
    let mut v = vec![pts.len() as i64];
    for q in pts {
        v.extend([q.x, q.y]);
    }
    v
}

fn emit<E: ExtrusionEntity>(
    e: &E,
    eps: f32,
    width: impl Fn(&mut Vec<Polygon>),
    spacing: impl Fn(&mut Vec<Polygon>),
) -> Vec<i64> {
    let (mut w, mut s) = (Vec::new(), Vec::new());
    width(&mut w);
    spacing(&mut s);
    let mut v = Vec::new();
    v.extend(flat_polygons(&w));
    v.extend(flat_polygons(&s));
    v.extend(flat_polygons(&ExtrusionEntity::polygons_covered_by_width(e, eps)));
    v.extend(flat_polygons(&ExtrusionEntity::polygons_covered_by_spacing(e, eps)));
    let mut c = Vec::new();
    e.collect_points(&mut c);
    v.extend(flat_points(&c));
    let a: Vec<Polyline> = e.as_polylines();
    v.push(a.len() as i64);
    for pl in &a {
        v.extend(flat_points(&pl.points));
    }
    v
}

const ROLES: [ExtrusionRole; 4] =
    [ExtrusionRole::Perimeter, ExtrusionRole::ExternalPerimeter, ExtrusionRole::BridgeInfill, ExtrusionRole::SolidInfill];

fn read_path<'a>(t: &mut dyn Iterator<Item = &'a str>) -> ExtrusionPath {
    let role = ROLES[t.next().unwrap().parse::<usize>().unwrap()];
    let mut path = ExtrusionPath::new(role);
    path.mm3_per_mm = 0.05;
    path.width = f(t.next().unwrap()) as f64;
    path.height = f(t.next().unwrap()) as f64;
    let n: usize = t.next().unwrap().parse().unwrap();
    let pts: Vec<Point> = (0..n).map(|_| Point::new(t.next().unwrap().parse().unwrap(), t.next().unwrap().parse().unwrap())).collect();
    path.polyline = Polyline::from_points(pts);
    path
}

// After its `c` tag: `<m> <tree>*m`.
fn read_collection<'a>(t: &mut dyn Iterator<Item = &'a str>) -> ExtrusionEntityCollection {
    let m: usize = t.next().unwrap().parse().unwrap();
    let mut coll = ExtrusionEntityCollection::new();
    for _ in 0..m {
        let tag = t.next().unwrap();
        if tag == "c" {
            let c = read_collection(t);
            coll.entities.push(ExtrusionEntityType::Collection(Box::new(c)));
            continue;
        }
        let k: usize = t.next().unwrap().parse().unwrap();
        let paths: Vec<ExtrusionPath> = (0..k).map(|_| read_path(t)).collect();
        coll.entities.push(match tag {
            "p" => ExtrusionEntityType::Path(paths.into_iter().next().unwrap()),
            "m" => {
                let mut mp = ExtrusionMultiPath::new();
                mp.paths = paths;
                ExtrusionEntityType::MultiPath(mp)
            }
            _ => ExtrusionEntityType::Loop(ExtrusionLoop::new(paths, ExtrusionLoopRole::default())),
        });
    }
    coll
}

#[test]
fn collection_polygons_covered_and_points_match_the_pin() {
    let file = std::fs::File::open(format!(
        "{}/tests/data/extrusion_entity_covered/vectors.txt.gz",
        env!("CARGO_MANIFEST_DIR")
    ))
    .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut mismatches) = (0usize, 0usize);
    let mut section = [0usize; 3];
    let mut first = Vec::new();
    for line in text.lines().filter(|l| l.starts_with("C ")) {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let mut t = lhs.split_ascii_whitespace().skip(1);
        let eps = f(t.next().unwrap());
        assert_eq!(t.next(), Some("c"));
        let coll = read_collection(&mut t);
        assert!(t.next().is_none());
        let (mut w, mut s) = (Vec::new(), Vec::new());
        coll.polygons_covered_by_width(&mut w, eps);
        coll.polygons_covered_by_spacing(&mut s, eps);
        let mut got = flat_polygons(&w);
        got.extend(flat_polygons(&s));
        let mut c = Vec::new();
        coll.collect_points(&mut c);
        let ws_len = got.len();
        got.extend(flat_points(&c));
        let c_len = got.len();
        let a = coll.collect_polylines();
        got.push(a.len() as i64);
        for pl in &a {
            got.extend(flat_points(&pl.points));
        }
        let want: Vec<i64> =
            rhs.split_ascii_whitespace().filter(|tok| !matches!(*tok, "W" | "S" | "C" | "A")).map(|tok| tok.parse().unwrap()).collect();
        cases += 1;
        if got.get(..ws_len) != want.get(..ws_len) {
            section[0] += 1;
        } else if got.get(ws_len..c_len) != want.get(ws_len..c_len) {
            section[1] += 1;
        } else if got != want {
            section[2] += 1;
        }
        if got != want {
            mismatches += 1;
            if first.len() < 3 {
                first.push(line.chars().take(200).collect::<String>());
            }
        }
    }
    eprintln!(
        "ExtrusionEntityCollection: {cases} cases, {mismatches} mismatches (first differing part: covered {}, collect_points {}, collect_polylines {})",
        section[0], section[1], section[2]
    );
    assert_eq!(cases, 600);
    assert!(first.is_empty(), "{}", first.join("\n"));
}

#[test]
fn polygons_covered_and_points_match_the_pin() {
    let file = std::fs::File::open(format!(
        "{}/tests/data/extrusion_entity_covered/vectors.txt.gz",
        env!("CARGO_MANIFEST_DIR")
    ))
    .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let roles = [ExtrusionRole::Perimeter, ExtrusionRole::ExternalPerimeter, ExtrusionRole::BridgeInfill, ExtrusionRole::SolidInfill];
    let mut counts = std::collections::BTreeMap::<String, (usize, usize)>::new();
    let mut first = Vec::new();
    for line in text.lines().filter(|l| !l.starts_with("C ")) {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let mut t = lhs.split_ascii_whitespace();
        let kind = t.next().unwrap().to_string();
        let eps = f(t.next().unwrap());
        let k: usize = t.next().unwrap().parse().unwrap();
        let mut paths = Vec::new();
        for _ in 0..k {
            let role = roles[t.next().unwrap().parse::<usize>().unwrap()];
            let mut path = ExtrusionPath::new(role);
            path.mm3_per_mm = 0.05;
            path.width = f(t.next().unwrap()) as f64;
            path.height = f(t.next().unwrap()) as f64;
            let n: usize = t.next().unwrap().parse().unwrap();
            let pts: Vec<Point> =
                (0..n).map(|_| Point::new(t.next().unwrap().parse().unwrap(), t.next().unwrap().parse().unwrap())).collect();
            path.polyline = Polyline::from_points(pts);
            paths.push(path);
        }
        let got = match kind.as_str() {
            "P" => {
                let p = &paths[0];
                emit(p, eps, |o| p.polygons_covered_by_width(o, eps), |o| p.polygons_covered_by_spacing(o, eps))
            }
            "M" => {
                let mut m = ExtrusionMultiPath::new();
                m.paths = paths;
                emit(&m, eps, |o| m.polygons_covered_by_width(o, eps), |o| m.polygons_covered_by_spacing(o, eps))
            }
            "L" => {
                let l = ExtrusionLoop::new(paths, ExtrusionLoopRole::default());
                emit(&l, eps, |o| l.polygons_covered_by_width(o, eps), |o| l.polygons_covered_by_spacing(o, eps))
            }
            other => panic!("kind {other}"),
        };
        let want: Vec<i64> =
            rhs.split_ascii_whitespace().filter(|tok| !matches!(*tok, "W" | "S" | "w" | "s" | "C" | "A")).map(|tok| tok.parse().unwrap()).collect();
        let e = counts.entry(kind.clone()).or_default();
        e.0 += 1;
        if got != want {
            e.1 += 1;
            if first.len() < 3 {
                first.push(line.chars().take(200).collect::<String>());
            }
        }
    }
    eprintln!("cases (total, mismatches) per kind: {counts:?}");
    assert_eq!(counts.values().map(|c| c.0).sum::<usize>(), 3000);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
