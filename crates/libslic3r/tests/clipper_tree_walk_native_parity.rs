//! ClipperLib of `src/clipper.rs` (the build without `CLIPPERLIB_USE_XYZ`) against the pin's
//! src/clipper compiled natively (tests/data/clipper_tree_walk/gen.cpp): `ReversePaths`,
//! `CleanPolygons(in, out, distance)`, `ClipperBase::GetBounds`, `Clipper::Execute` into a
//! `PolyTree` walked with `PolyTree::GetFirst` / `PolyNode::GetNext` (each node's hole and open
//! state, child count and contour), and `Clipper::Clear` followed by `GetBounds` and another
//! `Execute` into paths on the same clipper.
use libslic3r::clipper::{clean_polygons, reverse_paths, ClipType, Clipper, IntPoint, Paths, PolyFillType, PolyTree, PolyType};
use std::io::Read;

fn pr_paths(out: &mut String, ps: &Paths) {
    out.push_str(&format!(" {}", ps.len()));
    for p in ps {
        out.push_str(&format!(" {}", p.len()));
        for q in p {
            out.push_str(&format!(" {} {}", q.x, q.y));
        }
    }
}

fn read_paths(t: &[&str], at: &mut usize) -> Paths {
    let n: usize = t[*at].parse().unwrap();
    *at += 1;
    let mut out = Paths::new();
    for _ in 0..n {
        let m: usize = t[*at].parse().unwrap();
        *at += 1;
        out.push((0..m).map(|k| IntPoint::new(t[*at + 2 * k].parse().unwrap(), t[*at + 2 * k + 1].parse().unwrap())).collect());
        *at += 2 * m;
    }
    out
}

const CT: [ClipType; 4] = [ClipType::ctIntersection, ClipType::ctUnion, ClipType::ctDifference, ClipType::ctXor];
const PF: [PolyFillType; 4] = [PolyFillType::pftEvenOdd, PolyFillType::pftNonZero, PolyFillType::pftPositive, PolyFillType::pftNegative];

#[test]
fn clipper_tree_walk_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/clipper_tree_walk/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut nodes, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        cases += 1;
        let (lhs, rhs) = row.split_once(" ->").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().skip(1).collect();
        let (ct, sf, cf) = (CT[t[0].parse::<usize>().unwrap()], PF[t[1].parse::<usize>().unwrap()], PF[t[2].parse::<usize>().unwrap()]);
        let dist = f64::from_bits(u64::from_str_radix(t[3], 16).unwrap());
        let mut at = 4usize;
        let subj = read_paths(&t, &mut at);
        let clip = read_paths(&t, &mut at);
        let mut got = String::new();
        let mut rev = subj.clone();
        reverse_paths(&mut rev);
        pr_paths(&mut got, &rev);
        let mut cleaned: Paths = vec![Vec::new(); subj.len()];
        clean_polygons(&subj, &mut cleaned, dist);
        pr_paths(&mut got, &cleaned);
        let mut cl = Clipper::new(0);
        cl.add_paths(&subj, PolyType::ptSubject, true);
        cl.add_paths(&clip, PolyType::ptClip, true);
        let b = cl.get_bounds();
        got.push_str(&format!(" | {} {} {} {}", b.left, b.top, b.right, b.bottom));
        let mut tree = PolyTree::new();
        let ok = cl.execute_poly_tree(ct, &mut tree, sf, cf);
        got.push_str(&format!(" | {} {} {}", ok as i32, tree.total(), tree.child_count()));
        let mut n = tree.get_first();
        while let Some(i) = n {
            nodes += 1;
            let node = tree.node(i);
            got.push_str(&format!(" [{} {} {}", tree.is_hole(i) as i32, node.m_is_open as i32, node.child_count()));
            pr_paths(&mut got, &vec![node.contour.clone()]);
            got.push(']');
            n = tree.get_next(i);
        }
        cl.clear();
        let b2 = cl.get_bounds();
        got.push_str(&format!(" | {} {} {} {}", b2.left, b2.top, b2.right, b2.bottom));
        cl.add_paths(&clip, PolyType::ptSubject, true);
        let mut un = Paths::new();
        let ok2 = cl.execute(ClipType::ctUnion, &mut un, cf, cf);
        got.push_str(&format!(" | {}", ok2 as i32));
        pr_paths(&mut got, &un);
        if got.trim() != rhs.trim() {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {cases}:\n want {}\n got  {}", &rhs.trim()[..rhs.trim().len().min(600)], &got.trim()[..got.trim().len().min(600)]));
            }
        }
    }
    eprintln!("clipper tree walk: {cases} cases, {nodes} tree nodes, {bad} mismatches");
    assert_eq!(cases, 600);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
