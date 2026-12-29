//! fill/fill_adaptive.rs `triangle_aabb_intersects` (FillAdaptive.cpp 41-160) and `is_overhang_triangle`
//! (1451-1456) against the engine's compiled code (tests/data/fill_adaptive_sat/gen.cpp): P lines check the two
//! scalar forms of the cross-axis tests, `sat_diff` (`p * q - u * v`) and `sat_sum` (`p * q + u * v`), bit for bit
//! against clang's contraction of them; T lines check the two predicates on random triangles and boxes, the first
//! through the engine's own `triangle_AABB_intersects<Vec3d>`.
use libslic3r::fill::fill_adaptive::{is_overhang_triangle, sat_diff, sat_sum, triangle_aabb_intersects, BoundingBoxf3};
use libslic3r::geometry::aabb_tree::Vec3;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn fill_adaptive_sat_matches_the_engine() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/fill_adaptive_sat/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut p_cases, mut p_bad, mut unfused_differs) = (0usize, 0usize, 0usize);
    let (mut t_cases, mut hit_bad, mut oh_bad, mut hits, mut overhangs) = (0usize, 0usize, 0usize, 0usize, 0usize);
    for row in text.lines() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        if t[0] == "P" {
            p_cases += 1;
            let v: Vec<f64> = t[1..7].iter().map(|s| hd(s)).collect();
            let (p, q, u, w) = (v[0], v[1], v[2], v[3]);
            if sat_diff(p, q, u, w).to_bits() != v[4].to_bits() || sat_sum(p, q, u, w).to_bits() != v[5].to_bits() {
                p_bad += 1;
            }
            if (p * q - u * w).to_bits() != v[4].to_bits() {
                unfused_differs += 1;
            }
        } else if t[0] == "T" {
            t_cases += 1;
            let v: Vec<f64> = t[1..19].iter().map(|s| hd(s)).collect();
            let p3 = |k: usize| Vec3::new(v[3 * k], v[3 * k + 1], v[3 * k + 2]);
            let want_hit = t[19] == "1";
            let want_oh = t[20] == "1";
            hits += want_hit as usize;
            overhangs += want_oh as usize;
            if triangle_aabb_intersects(p3(0), p3(1), p3(2), &BoundingBoxf3::new(p3(3), p3(4))) != want_hit {
                hit_bad += 1;
            }
            if is_overhang_triangle(p3(0), p3(1), p3(2), p3(5)) != want_oh {
                oh_bad += 1;
            }
        }
    }
    eprintln!(
        "sat_diff / sat_sum: {} of {p_cases} equal (the unfused difference differs in {unfused_differs}); \
         triangle_aabb_intersects {} of {t_cases} ({hits} hits), is_overhang_triangle {} of {t_cases} ({overhangs} overhangs)",
        p_cases - p_bad,
        t_cases - hit_bad,
        t_cases - oh_bad
    );
    assert_eq!((p_cases, t_cases), (5000, 6000));
    assert!(unfused_differs > 0);
    assert_eq!((p_bad, hit_bad, oh_bad), (0, 0, 0));
}
