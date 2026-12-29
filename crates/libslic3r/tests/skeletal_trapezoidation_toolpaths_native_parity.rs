//! `SkeletalTrapezoidation`'s constructor and `generateToolpaths` (SkeletalTrapezoidation.cpp:374-601
//! and everything they call) against the pin's own class, on the Voronoi inputs of real WallToolPaths
//! calls: vectors from `tests/data/skeletal_trapezoidation_toolpaths/gen.cpp`, which makes the wall
//! maker as `WallToolPaths::generate` does (WallToolPaths.cpp:503-532).
//!
//! The cases are the 64 WallToolPaths calls of one Majora layer (index 435). Every ExtrusionLine must
//! be equal: inset index, the odd and closed flags, and every junction's point, width and perimeter
//! index.
//!
//! The test runs with `ARACHNE_UQM_LIBCXX_SORT=1`: generateSegments orders the upward quad middles
//! with `std::sort` (SkeletalTrapezoidation.cpp:1488), which is not stable, and two of the 64 calls
//! (46 and 47, one outline with two bead widths) have equivalent edges whose order decides which
//! beading a node receives (junction widths 33566 at the pin, 32679 from a stable sort). That gate is
//! opt-in on the live path; with it off this test fails on exactly those two cases.

use libslic3r::arachne::beading_strategy::BeadingStrategyFactory;
use libslic3r::arachne::skeletal_trapezoidation::SkeletalTrapezoidation;
use libslic3r::arachne::utils::extrusion_line::VariableWidthLines;
use libslic3r::geometry::{Point, Polygon, Polygons};
use std::io::Read;

fn load() -> String {
    let path = format!(
        "{}/tests/data/skeletal_trapezoidation_toolpaths/vectors.txt.gz",
        env!("CARGO_MANIFEST_DIR")
    );
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{}: {}", path, e));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

struct Case {
    params: Vec<String>,
    polys: Polygons,
    lines: Vec<String>,
}

fn parse(text: &str) -> Vec<Case> {
    let mut out: Vec<Case> = Vec::new();
    for line in text.lines() {
        let mut t = line.split_whitespace();
        match t.next() {
            Some("case") => out.push(Case { params: Vec::new(), polys: Polygons::new(), lines: Vec::new() }),
            Some("params") => out.last_mut().expect("case").params = t.map(str::to_string).collect(),
            Some("poly") => {
                let n: usize = t.next().expect("count").parse().expect("count");
                let v: Vec<i64> = t.map(|s| s.parse().expect("coordinate")).collect();
                assert_eq!(v.len(), 2 * n);
                let pts: Vec<Point> = v.chunks(2).map(|c| Point::new(c[0], c[1])).collect();
                out.last_mut().expect("case").polys.push(Polygon::from_points(pts));
            }
            Some("l") => out.last_mut().expect("case").lines.push(line.to_string()),
            _ => {}
        }
    }
    out
}

fn bits(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex bits"))
}

/// The ExtrusionLines of one case, printed as gen.cpp prints them.
fn run(c: &Case) -> Vec<String> {
    let p = &c.params;
    let int = |i: usize| -> i64 { p[i].parse().expect("integer") };
    let nholes = int(16) as usize;
    let hole_indices: Vec<i32> = (0..nholes).map(|i| int(17 + i) as i32).collect();
    // WallToolPaths.cpp:503-517
    let strategy = BeadingStrategyFactory::make_strategy(
        int(0),
        int(1),
        int(2),
        bits(&p[3]),
        int(4) != 0,
        int(5),
        int(6),
        bits(&p[7]),
        bits(&p[8]),
        int(9),
        int(10),
        int(11) as i32,
        0.5,
    );
    // WallToolPaths.cpp:520-532
    let mut st = SkeletalTrapezoidation::new(
        &*strategy,
        strategy.get_transitioning_angle(),
        int(12),
        int(13),
        int(14),
        int(2),
        int(15) != 0,
        hole_indices,
    );
    st.construct_from_polygons(&c.polys);
    let mut toolpaths: Vec<VariableWidthLines> = Vec::new();
    st.generate_toolpaths(&mut toolpaths, false);
    let mut out = Vec::new();
    for ls in &toolpaths {
        for l in ls {
            let mut s = format!("l {} {} {} {}", l.inset_idx, l.is_odd as i32, l.is_closed as i32, l.junctions.len());
            for j in &l.junctions {
                s.push_str(&format!(" {} {} {} {}", j.p.x, j.p.y, j.w, j.perimeter_index));
            }
            out.push(s);
        }
    }
    out
}

#[test]
fn generate_toolpaths_matches_the_pin_on_a_majora_layer() {
    // Before the first gate is read (the gates take one snapshot of the environment).
    std::env::set_var("ARACHNE_UQM_LIBCXX_SORT", "1");
    let text = load();
    let cases = parse(&text);
    assert_eq!(cases.len(), 64);
    let (mut lines, mut junctions) = (0usize, 0usize);
    let mut differing: Vec<String> = Vec::new();
    for (i, c) in cases.iter().enumerate() {
        let got = run(c);
        lines += c.lines.len();
        junctions += c.lines.iter().map(|l| l.split_whitespace().nth(4).unwrap().parse::<usize>().unwrap()).sum::<usize>();
        if got != c.lines {
            // Every differing line, with its first differing junction (x y w perimeter_index).
            let mut msg = format!("case {}: {} lines, the pin {}", i, got.len(), c.lines.len());
            for k in 0..got.len().max(c.lines.len()) {
                if got.get(k) == c.lines.get(k) {
                    continue;
                }
                let a: Vec<&str> = got.get(k).map(|l| l.split_whitespace().collect()).unwrap_or_default();
                let b: Vec<&str> = c.lines.get(k).map(|l| l.split_whitespace().collect()).unwrap_or_default();
                let t = (0..a.len().max(b.len())).find(|&t| a.get(t) != b.get(t)).unwrap();
                let j = t.saturating_sub(5) / 4;
                let at = |v: &Vec<&str>| v.iter().skip(5 + 4 * j).take(4).cloned().collect::<Vec<_>>().join(" ");
                msg.push_str(&format!(
                    "\n  line {}: head port {:?} pin {:?}; junction {}: port [{}] pin [{}]",
                    k,
                    a.iter().take(5).collect::<Vec<_>>(),
                    b.iter().take(5).collect::<Vec<_>>(),
                    j,
                    at(&a),
                    at(&b)
                ));
            }
            differing.push(msg);
        }
    }
    eprintln!("{} cases, {} lines, {} junctions; {} cases differ", cases.len(), lines, junctions, differing.len());
    assert!(differing.is_empty(), "{}", differing.join("\n"));
}
