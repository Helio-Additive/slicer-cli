//! ConflictChecker.cpp 145-161 `getExtrusionPathsFromEntity` against the pin: random nested
//! ExtrusionEntityCollections (paths, multi-paths, loops, collections three levels deep) flattened by the pin's own
//! function (tests/data/conflict_checker_paths/gen.cpp includes the pin's GCode/ConflictChecker.cpp); the paths, their
//! roles and points in order must be equal.
use libslic3r::extrusion_entity::{
    ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionMultiPath, ExtrusionPath,
    ExtrusionRole,
};
use libslic3r::gcode::conflict_checker::get_extrusion_paths_from_entity;
use libslic3r::geometry::{Point, Polyline};

const ROLES: [ExtrusionRole; 5] = [
    ExtrusionRole::Perimeter,
    ExtrusionRole::ExternalPerimeter,
    ExtrusionRole::InternalInfill,
    ExtrusionRole::SupportMaterial,
    ExtrusionRole::GapFill,
];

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
}

fn read_path(t: &mut Tokens<'_>) -> ExtrusionPath {
    assert_eq!(t.s(), "P");
    let role = ROLES[t.i() as usize];
    let n = t.i() as usize;
    let mut path = ExtrusionPath::new(role);
    path.polyline = Polyline::from_points((0..n).map(|_| Point::new(t.i(), t.i())).collect());
    path
}

fn read_collection(t: &mut Tokens<'_>) -> ExtrusionEntityCollection {
    assert_eq!(t.s(), "C");
    let n = t.i() as usize;
    let mut c = ExtrusionEntityCollection::default();
    for _ in 0..n {
        c.entities.push(read_entity_after_kind(t));
    }
    c
}

fn read_entity_after_kind(t: &mut Tokens<'_>) -> ExtrusionEntityType {
    let kind = t.s();
    match kind {
        "P" => {
            let role = ROLES[t.i() as usize];
            let n = t.i() as usize;
            let mut path = ExtrusionPath::new(role);
            path.polyline = Polyline::from_points((0..n).map(|_| Point::new(t.i(), t.i())).collect());
            ExtrusionEntityType::Path(path)
        }
        "M" | "L" => {
            let k = t.i() as usize;
            let paths: Vec<ExtrusionPath> = (0..k).map(|_| read_path(t)).collect();
            if kind == "M" {
                let mut m = ExtrusionMultiPath::new();
                m.paths = paths;
                ExtrusionEntityType::MultiPath(m)
            } else {
                ExtrusionEntityType::Loop(ExtrusionLoop::new(paths, ExtrusionLoopRole::DEFAULT))
            }
        }
        "C" => {
            let n = t.i() as usize;
            let mut child = ExtrusionEntityCollection::default();
            for _ in 0..n {
                child.entities.push(read_entity_after_kind(t));
            }
            ExtrusionEntityType::Collection(Box::new(child))
        }
        other => panic!("unknown entity {other}"),
    }
}

#[test]
fn get_extrusion_paths_from_entity_matches_the_pin() {
    use std::io::Read;
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/conflict_checker_paths/vectors.txt.gz");
    let file = std::fs::File::open(path).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut t = Tokens { it: text.split_whitespace() };
    let cases = t.i();
    let mut total = 0usize;
    for case in 0..cases {
        let root = read_collection(&mut t);
        assert_eq!(t.s(), "E");
        let count = t.i() as usize;
        let mut got = Vec::new();
        get_extrusion_paths_from_entity(&root, &mut got);
        assert_eq!(got.len(), count, "case {case}: path count");
        for (k, p) in got.iter().enumerate() {
            let role = ROLES[t.i() as usize];
            let n = t.i() as usize;
            let pts: Vec<Point> = (0..n).map(|_| Point::new(t.i(), t.i())).collect();
            assert_eq!(p.role, role, "case {case} path {k}: role");
            assert_eq!(p.polyline.points(), pts.as_slice(), "case {case} path {k}: points");
        }
        total += count;
    }
    assert!(total > 1000, "{total} paths");
}
