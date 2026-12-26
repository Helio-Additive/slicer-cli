//! ClipperLib 6.4.2 in `libslic3r::clipper` and `libslic3r::clipper_lib_z` against Snapmaker Orca's own
//! (tests/data/clipper/gen.cpp): the same paths, in the same order, each from the same start vertex, the same tree,
//! and the same Z at every point of the XYZ build.

use std::fmt::Write as _;
use std::io::Read;

struct Tokens<'a>(std::str::SplitAsciiWhitespace<'a>);

impl Tokens<'_> {
    fn int(&mut self) -> i32 {
        self.0.next().expect("a token").parse().expect("an integer")
    }
    fn float(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.0.next().expect("a token"), 16).expect("sixteen hex digits"))
    }
    fn paths(&mut self) -> Vec<Vec<[i32; 3]>> {
        (0..self.int()).map(|_| (0..self.int()).map(|_| [self.int(), self.int(), self.int()]).collect()).collect()
    }
}

/// The calls that both builds of ClipperLib take; `$point` makes a point, `$print` writes one.
macro_rules! build {
    ($name:ident, $lib:ident, $point:expr, $print:expr) => {
        mod $name {
            use super::Tokens;
            use libslic3r::$lib::{Clipper, ClipType, Path, Paths, PolyFillType, PolyTree, PolyType, POLY_TREE_ROOT};
            use std::fmt::Write as _;

            pub const CLIP: [ClipType; 4] = [ClipType::ctIntersection, ClipType::ctUnion, ClipType::ctDifference, ClipType::ctXor];
            pub const FILL: [PolyFillType; 4] =
                [PolyFillType::pftEvenOdd, PolyFillType::pftNonZero, PolyFillType::pftPositive, PolyFillType::pftNegative];

            pub fn paths(raw: &[Vec<[i32; 3]>]) -> Paths {
                raw.iter().map(|p| p.iter().map($point).collect()).collect()
            }

            pub fn print_path(out: &mut String, path: &Path) {
                let _ = write!(out, " {}", path.len());
                for q in path {
                    out.push_str(&$print(q));
                }
            }

            #[allow(dead_code)]
            pub fn print_paths(out: &mut String, paths: &Paths) {
                let _ = write!(out, " {}", paths.len());
                for p in paths {
                    print_path(out, p);
                }
            }

            fn print_node(out: &mut String, tree: &PolyTree, node: usize) {
                let n = tree.node(node);
                let _ = write!(out, " {}", n.m_is_open as i32);
                print_path(out, &n.contour);
                let _ = write!(out, " {}", n.childs.len());
                for c in &n.childs {
                    print_node(out, tree, *c);
                }
            }

            pub fn execute(t: &mut Tokens<'_>, into_tree: bool, prepare: impl Fn(&mut Clipper)) -> String {
                let (clip_type, subj_fill, clip_fill) = (CLIP[t.int() as usize], FILL[t.int() as usize], FILL[t.int() as usize]);
                let (strictly_simple, preserve_collinear, reverse_solution) = (t.int() != 0, t.int() != 0, t.int() != 0);
                let (subject, clip, open) = (paths(&t.paths()), paths(&t.paths()), paths(&t.paths()));
                let mut c = Clipper::new(0);
                c.set_strictly_simple(strictly_simple);
                c.set_preserve_collinear(preserve_collinear);
                c.set_reverse_solution(reverse_solution);
                prepare(&mut c);
                c.add_paths(&subject, PolyType::ptSubject, true);
                c.add_paths(&clip, PolyType::ptClip, true);
                let mut out = String::new();
                if into_tree {
                    for p in &open {
                        c.add_path(p, PolyType::ptSubject, false);
                    }
                    let mut tree = PolyTree::new();
                    let ok = c.execute_poly_tree(clip_type, &mut tree, subj_fill, clip_fill);
                    let _ = write!(out, " {}", ok as i32);
                    print_node(&mut out, &tree, POLY_TREE_ROOT);
                } else {
                    let mut solution = Paths::new();
                    let ok = c.execute(clip_type, &mut solution, subj_fill, clip_fill);
                    let _ = write!(out, " {}", ok as i32);
                    print_paths(&mut out, &solution);
                }
                out
            }
        }
    };
}

build!(xy, clipper, |q: &[i32; 3]| libslic3r::clipper::IntPoint::new(q[0], q[1]), |q: &libslic3r::clipper::IntPoint| format!(
    " {} {}",
    q.x, q.y
));
build!(
    xyz,
    clipper_lib_z,
    |q: &[i32; 3]| libslic3r::clipper_lib_z::IntPoint::new_xyz(q[0], q[1], q[2]),
    |q: &libslic3r::clipper_lib_z::IntPoint| format!(" {} {} {}", q.x, q.y, q.z)
);

fn offset(t: &mut Tokens<'_>) -> String {
    use libslic3r::clipper::{ClipperOffset, EndType, JoinType, Paths};
    const JOIN: [JoinType; 3] = [JoinType::jtSquare, JoinType::jtRound, JoinType::jtMiter];
    const END: [EndType; 5] =
        [EndType::etClosedPolygon, EndType::etClosedLine, EndType::etOpenButt, EndType::etOpenSquare, EndType::etOpenRound];
    let (join, end) = (JOIN[t.int() as usize], END[t.int() as usize]);
    let (delta, miter_limit, arc_tolerance, shortest_edge) = (t.float(), t.float(), t.float(), t.float());
    let mut co = ClipperOffset::new(miter_limit, arc_tolerance, shortest_edge);
    co.add_paths(&xy::paths(&t.paths()), join, end);
    let mut solution = Paths::new();
    co.execute(&mut solution, delta);
    let mut out = String::new();
    xy::print_paths(&mut out, &solution);
    out
}

fn simplify(t: &mut Tokens<'_>) -> String {
    let fill = xy::FILL[t.int() as usize];
    let mut out = String::new();
    xy::print_paths(&mut out, &libslic3r::clipper::simplify_polygons(&xy::paths(&t.paths()), fill));
    out
}

#[test]
fn clipper_lib_is_the_engines() {
    libslic3r_snapmaker::install().expect("one engine in this process");
    let file = std::fs::File::open(format!("{}/tests/data/clipper/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut cases = std::collections::BTreeMap::<&str, (usize, usize)>::new();
    let mut first = String::new();
    for (number, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" ->").expect("an arrow");
        let (tag, arguments) = lhs.split_once(' ').expect("a tag");
        let mut t = Tokens(arguments.split_ascii_whitespace());
        let got = match tag {
            "paths" => xy::execute(&mut t, false, |_| {}),
            "tree" => xy::execute(&mut t, true, |_| {}),
            "z" => xyz::execute(&mut t, true, |c| {
                c.m_z_fill = libslic3r::clipper_lib_z::ZFillCallback::new(|a, b, d, e, pt| {
                    pt.z = 1000 + a.z + 3 * b.z + 5 * d.z + 7 * e.z;
                })
            }),
            "offset" => offset(&mut t),
            "simplify" => simplify(&mut t),
            _ => panic!("unknown call {tag}"),
        };
        let count = cases.entry(tag).or_default();
        count.0 += 1;
        if got != rhs {
            count.1 += 1;
            if first.is_empty() {
                let _ = write!(first, "line {}: {lhs}\n C++ {rhs}\nRust {got}", number + 1);
            }
        }
    }
    let bad: usize = cases.values().map(|c| c.1).sum();
    assert!(text.lines().count() == 6000 && bad == 0, "(cases, different) {cases:?}\n{first}");
}
