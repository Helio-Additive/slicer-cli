//! Native parity of Polygon helpers against vectors the pin's code wrote (tests/data/polygon_small_helpers):
//! polygons_rotate, polygons_reverse, count_points, to_polyline (Polygon.hpp:165-229), get_extents_vector
//! (Polygon.cpp:443-450), Polygon::new_scale (Polygon.hpp:30-36), Polygon::convex_points / concave_points
//! (Polygon.cpp:299-307 with filter_convex_concave_points_by_angle_threshold and filter_points_by_vectors)
//! and remove_sticks (Polygon.cpp:540-560 with is_stick).
use libslic3r::geometry::{count_points_polygons as count_points, get_extents_vector_polygons as get_extents_vector, polygons_reverse, polygons_rotate, remove_sticks, to_polyline_polygon, Point, PointF, Polygon};
use std::io::Read;

fn pts(t: &[&str], at: &mut usize) -> Vec<Point> {
    let n: usize = t[*at].parse().unwrap();
    let v = (0..n).map(|k| Point::new(t[*at + 1 + 2 * k].parse().unwrap(), t[*at + 2 + 2 * k].parse().unwrap())).collect();
    *at += 1 + 2 * n;
    v
}

fn pp(v: &[Point], out: &mut Vec<String>) {
    out.push(v.len().to_string());
    for q in v {
        out.push(q.x.to_string());
        out.push(q.y.to_string());
    }
}

fn hb(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

#[test]
fn polygon_small_helpers_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/polygon_small_helpers/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<String, usize>::new();
    let (mut bad, mut first) = (0usize, Vec::new());
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        *counts.entry(t[0].to_string()).or_default() += 1;
        let mut got: Vec<String> = Vec::new();
        match t[0] {
            "R" => {
                let angle = hb(t[1]);
                let np: usize = t[2].parse().unwrap();
                let mut at = 3;
                let polys: Vec<Polygon> = (0..np).map(|_| Polygon::from_points(pts(&t, &mut at))).collect();
                let (mut rot, mut rev) = (polys.clone(), polys.clone());
                polygons_rotate(&mut rot, angle);
                polygons_reverse(&mut rev);
                for p in &rot {
                    pp(&p.points, &mut got);
                }
                got.push("|".into());
                for p in &rev {
                    pp(&p.points, &mut got);
                }
                got.push("|".into());
                got.push(count_points(&polys).to_string());
                got.push("|".into());
                pp(&to_polyline_polygon(&polys[0]).points, &mut got);
                got.push("|".into());
                for bb in get_extents_vector(&polys) {
                    got.extend([(bb.is_defined() as i32).to_string(), bb.min.x.to_string(), bb.min.y.to_string(), bb.max.x.to_string(), bb.max.y.to_string()]);
                }
            }
            "S" => {
                let n: usize = t[1].parse().unwrap();
                let v: Vec<PointF> = (0..n).map(|k| PointF::new(hb(t[2 + 2 * k]), hb(t[3 + 2 * k]))).collect();
                pp(&Polygon::new_scale(&v).points, &mut got);
            }
            "C" => {
                let angle = hb(t[1]);
                let mut at = 2;
                let p = Polygon::from_points(pts(&t, &mut at));
                pp(&p.convex_points(angle), &mut got);
                got.push("|".into());
                pp(&p.concave_points(angle), &mut got);
            }
            "K" => {
                let mut at = 1;
                let mut p = Polygon::from_points(pts(&t, &mut at));
                let r = remove_sticks(&mut p);
                got.push((r as i32).to_string());
                pp(&p.points, &mut got);
            }
            k => panic!("tag {k}"),
        }
        let want: Vec<String> = rhs.split_ascii_whitespace().map(|s| s.to_string()).collect();
        if got != want {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("{} | got {}", row.chars().take(200).collect::<String>(), got.join(" ").chars().take(200).collect::<String>()));
            }
        }
    }
    eprintln!("Polygon helpers: {counts:?}, {bad} mismatches");
    assert_eq!(counts.values().sum::<usize>(), 7500);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
