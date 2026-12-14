//! Native parity of GCode/PrintExtents.cpp:31-99, the overloads of `extrusionentity_extents`
//! (ExtrusionPath, ExtrusionLoop, ExtrusionMultiPath, ExtrusionEntityCollection and the
//! `const ExtrusionEntity *` dispatch with its nullptr case), against vectors the pin's code wrote
//! (tests/data/print_extents/gen.cpp): every result bit-equal.
use libslic3r::extrusion_entity::{
    ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionMultiPath, ExtrusionPath,
    ExtrusionRole,
};
use libslic3r::gcode::print_extents::extrusionentity_extents;
use libslic3r::geometry::{BoundingBoxF, Point, Polyline};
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
        self.s().parse().expect("coordinate")
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).expect("double"))
    }
    fn f(&mut self) -> f32 {
        f32::from_bits(u32::from_str_radix(self.s(), 16).expect("float"))
    }
}

fn path(t: &mut Toks) -> ExtrusionPath {
    assert_eq!(t.s(), "p");
    // ExtrusionEntity.hpp:221 `float width`: the float, held exactly in the f64 field.
    let width = t.f() as f64;
    let n = t.n();
    let points: Vec<Point> = (0..n).map(|_| Point::new(t.i(), t.i())).collect();
    let mut path = ExtrusionPath::new(ExtrusionRole::Perimeter);
    path.polyline = Polyline::from_points(points);
    path.width = width;
    path
}

fn paths(t: &mut Toks) -> Vec<ExtrusionPath> {
    let k = t.n();
    (0..k).map(|_| path(t)).collect()
}

fn entity(t: &mut Toks, tag: &str) -> ExtrusionEntityType {
    match tag {
        "p" => {
            // `path` reads the tag itself.
            unreachable!()
        }
        "l" => ExtrusionEntityType::Loop(ExtrusionLoop::new(paths(t), ExtrusionLoopRole::default())),
        "m" => {
            let mut m = ExtrusionMultiPath::new();
            m.paths = paths(t);
            ExtrusionEntityType::MultiPath(m)
        }
        "c" => ExtrusionEntityType::Collection(Box::new(collection(t))),
        other => panic!("tree tag {other}"),
    }
}

fn tree(t: &mut Toks) -> ExtrusionEntityType {
    let mut peek = Toks { it: t.it.clone() };
    let tag = peek.s();
    if tag == "p" {
        return ExtrusionEntityType::Path(path(t));
    }
    t.s();
    entity(t, tag)
}

fn collection(t: &mut Toks) -> ExtrusionEntityCollection {
    let k = t.n();
    let mut c = ExtrusionEntityCollection::new();
    for _ in 0..k {
        c.entities.push(tree(t));
    }
    c
}

fn bits(b: &BoundingBoxF) -> [u64; 5] {
    [b.is_defined() as u64, b.min.x.to_bits(), b.min.y.to_bits(), b.max.x.to_bits(), b.max.y.to_bits()]
}

#[test]
fn extrusionentity_extents_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/print_extents/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<String, (usize, usize)>::new();
    let mut first_failures = Vec::new();
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let mut t = Toks { it: lhs.split_ascii_whitespace() };
        let kind = t.s();
        let got = match kind {
            "P" => extrusionentity_extents(&path(&mut t)),
            "L" => {
                assert_eq!(t.s(), "l");
                extrusionentity_extents(&ExtrusionLoop::new(paths(&mut t), ExtrusionLoopRole::default()))
            }
            "M" => {
                assert_eq!(t.s(), "m");
                let mut m = ExtrusionMultiPath::new();
                m.paths = paths(&mut t);
                extrusionentity_extents(&m)
            }
            "C" => {
                assert_eq!(t.s(), "c");
                extrusionentity_extents(&collection(&mut t))
            }
            "E" => extrusionentity_extents(&tree(&mut t)),
            "N" => extrusionentity_extents(&None::<&ExtrusionEntityType>),
            other => panic!("kind {other}"),
        };
        assert!(t.it.next().is_none(), "unread tokens: {line}");
        let mut r = Toks { it: rhs.split_ascii_whitespace() };
        let want = [r.n() as u64, r.d().to_bits(), r.d().to_bits(), r.d().to_bits(), r.d().to_bits()];
        let entry = counts.entry(kind.to_string()).or_default();
        entry.0 += 1;
        if bits(&got) != want {
            entry.1 += 1;
            if first_failures.len() < 5 {
                first_failures.push(format!("{line}\n  got {:?}", bits(&got)));
            }
        }
    }
    eprintln!("cases (total, mismatches) per kind: {counts:?}");
    assert_eq!(counts.values().map(|c| c.0).sum::<usize>(), 12_001);
    assert!(first_failures.is_empty(), "{}", first_failures.join("\n"));
}
