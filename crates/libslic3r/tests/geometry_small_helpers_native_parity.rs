//! Native parity of Geometry.hpp / Geometry.cpp helpers (geometry/geometry.rs): orient, is_ccw,
//! ray_ray_intersection, segment_segment_intersection, rad2deg, deg2rad, angle_to_0_2PI, to_range_pi_pi and
//! arrange, against vectors the pin's code wrote (tests/data/geometry_small_helpers/gen.cpp).
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::geometry::geometry::{
    angle_to_0_2pi, arrange, deg2rad, is_ccw, orient, rad2deg, ray_ray_intersection, segment_segment_intersection, to_range_pi_pi,
    Vec2d,
};
use libslic3r::geometry::{Point, PointF, Polygon};
use std::io::Read;

fn hb(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

fn hx(v: f64) -> String {
    format!("{:016x}", v.to_bits())
}

#[test]
fn geometry_small_helpers_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/geometry_small_helpers/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<String, (usize, usize)>::new();
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let i = |k: usize| t[k].parse::<i64>().unwrap();
        let got = match t[0] {
            "O" => format!("{}", orient(&Point::new(i(1), i(2)), &Point::new(i(3), i(4)), &Point::new(i(5), i(6))) as i32),
            "C" => {
                let n = i(1) as usize;
                let pts: Vec<Point> = (0..n).map(|k| Point::new(i(2 + 2 * k), i(3 + 2 * k))).collect();
                format!("{}", is_ccw(&Polygon::from_points(pts)) as i32)
            }
            "R" => {
                let v: Vec<f64> = (1..9).map(|k| hb(t[k])).collect();
                let (p1, v1, p2, v2) = (Vec2d::new(v[0], v[1]), Vec2d::new(v[2], v[3]), Vec2d::new(v[4], v[5]), Vec2d::new(v[6], v[7]));
                let (mut r1, mut r2) = (Vec2d::new(0.0, 0.0), Vec2d::new(0.0, 0.0));
                let ok1 = ray_ray_intersection(&p1, &v1, &p2, &v2, &mut r1);
                let ok2 = segment_segment_intersection(&p1, &v1, &p2, &v2, &mut r2);
                format!("{} {} {} | {} {} {}", ok1 as i32, hx(r1.x), hx(r1.y), ok2 as i32, hx(r2.x), hx(r2.y))
            }
            "A" => {
                let a = hb(t[1]);
                let mut r = a;
                to_range_pi_pi(&mut r);
                format!("{} {} {} {}", hx(rad2deg(a)), hx(deg2rad(a)), hx(angle_to_0_2pi(a)), hx(r))
            }
            "G" => {
                let n = i(1) as usize;
                let part = PointF::new(hb(t[2]), hb(t[3]));
                let gap = hb(t[4]);
                let hasbb = t[5] == "1";
                let bb = BoundingBoxf::new_from_points(PointF::new(hb(t[6]), hb(t[7])), PointF::new(hb(t[8]), hb(t[9])));
                let mut pos: Vec<PointF> = Vec::new();
                let ok = arrange(n, &part, gap, if hasbb { Some(&bb) } else { None }, &mut pos);
                let mut s = format!("{} {}", ok as i32, pos.len());
                for q in &pos {
                    s.push_str(&format!(" {} {}", hx(q.x), hx(q.y)));
                }
                s
            }
            k => panic!("tag {k}"),
        };
        let e = counts.entry(t[0].to_string()).or_default();
        e.0 += 1;
        if got != rhs {
            e.1 += 1;
            if first.len() < 6 {
                first.push(format!("{} | got {}", row.chars().take(200).collect::<String>(), got.chars().take(200).collect::<String>()));
            }
        }
    }
    eprintln!("Geometry helpers (cases, mismatches): {counts:?}");
    assert_eq!(counts.values().map(|v| v.0).sum::<usize>(), 15500);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
