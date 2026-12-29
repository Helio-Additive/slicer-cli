//! Native parity of libnest2d's vertex helpers leftmostDownVertex / rightmostUpVertex /
//! leftmostBottomVertex / referenceVertex (geometry_traits_nfp.hpp:150-204), nfpInnerRectBed
//! (geometry_traits_nfp.hpp:205-247) and both correctNfpPosition overloads (nfpplacer.hpp:358-405), the
//! pieces of the arrangement placer's CONVEX_ONLY calcnfp (nfpplacer.hpp:613-700), against vectors the
//! pin's code wrote (tests/data/nfp_inner_rect_bed/gen.cpp).
use libslic3r::arrange::libnest2d::{_Box, _Item};
use libslic3r::arrange::nfp::{
    correct_nfp_position, leftmost_bottom_vertex, leftmost_down_vertex, nfp_convex_only, nfp_inner_rect_bed, reference_vertex,
    rightmost_up_vertex,
};
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use std::io::Read;

fn points(t: &[i64], at: &mut usize) -> Vec<Point> {
    let n = t[*at] as usize;
    let v = (0..n).map(|k| Point::new(t[*at + 1 + 2 * k], t[*at + 2 + 2 * k])).collect();
    *at += 1 + 2 * n;
    v
}

fn flat(pts: &[Point]) -> Vec<i64> {
    let mut v = vec![pts.len() as i64];
    for q in pts {
        v.extend([q.x, q.y]);
    }
    v
}

fn nums(s: &str) -> Vec<i64> {
    s.split_ascii_whitespace().map(|x| x.parse().unwrap()).collect()
}

#[test]
fn nfp_inner_rect_bed_and_helpers_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/nfp_inner_rect_bed/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut nv, mut nb, mut nc, mut bad) = (0usize, 0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let (kind, rest) = lhs.split_at(1);
        let t = nums(rest);
        let mut at = 0usize;
        let (got, want): (Vec<i64>, Vec<i64>) = match kind {
            "V" => {
                nv += 1;
                let sh = ExPolygon::new(Polygon::from_points(points(&t, &mut at)));
                let mut g = Vec::new();
                for p in [leftmost_down_vertex(&sh), rightmost_up_vertex(&sh), leftmost_bottom_vertex(&sh), reference_vertex(&sh)] {
                    g.extend([p.x, p.y]);
                }
                (g, nums(rhs))
            }
            "B" => {
                nb += 1;
                let bed = _Box::new(Point::new(t[0], t[1]), Point::new(t[2], t[3]));
                at = 4;
                let sh = ExPolygon::new(Polygon::from_points(points(&t, &mut at)));
                let (r, rp) = nfp_inner_rect_bed(&bed, &sh);
                let mut g = flat(&r.contour.points);
                g.extend([rp.x, rp.y]);
                (g, nums(rhs))
            }
            "C" => {
                nc += 1;
                let a = points(&t, &mut at);
                let b = points(&t, &mut at);
                let tr = Point::new(t[at], t[at + 1]);
                let sh = ExPolygon::new(Polygon::from_points(a));
                let other = ExPolygon::new(Polygon::from_points(b));
                let mut r1 = nfp_convex_only(&sh, &other);
                let mut r2 = r1.clone();
                let orb = _Item::new(other.clone());
                correct_nfp_position(&mut r1, &sh, &orb);
                let mut st = _Item::new(sh.clone());
                st.set_translation(tr);
                correct_nfp_position(&mut r2, &st, &orb);
                let mut g = flat(&r1.0.contour.points);
                g.push(-1);
                g.extend(flat(&r2.0.contour.points));
                let (w1, w2) = rhs.split_once(" | ").expect("bar");
                let mut w = nums(w1);
                w.push(-1);
                w.extend(nums(w2));
                (g, w)
            }
            _ => panic!("kind {kind}"),
        };
        if got != want {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("{} | got {:?}", row.chars().take(160).collect::<String>(), &got[..got.len().min(14)]));
            }
        }
    }
    eprintln!("nfp helpers: {nv} vertex, {nb} inner-rect-bed, {nc} correctNfpPosition cases, {bad} mismatches");
    assert_eq!((nv, nb, nc), (3000, 3000, 3000));
    assert!(first.is_empty(), "{}", first.join("\n"));
}
