//! The rest of mcut's math.cpp against the libmcut.a the engine links: `calculate_projection_matrix`,
//! both `project_to_2d`, `determine_three_noncollinear_vertices`, the segment / line / plane
//! intersection types, `compute_line_plane_intersection` and both `compute_point_in_polygon_test`
//! on the polygons of tests/data/math2/gen.cpp, bit for bit.

use std::io::Read;

use mcut_min::math::*;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn h(x: f64) -> String {
    format!("{:x}", x.to_bits())
}

fn v3(t: &[&str], at: usize) -> Vec3 {
    [hexf(t[at]), hexf(t[at + 1]), hexf(t[at + 2])]
}

#[test]
fn math2_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/math2/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");

    let mut poly: Vec<Vec3> = Vec::new();
    let mut normal: Vec3 = [0.0; 3];
    let mut d = 0.0;
    let mut lc = 0i32;
    let mut pm = matrix_t::new(2, 3);
    let mut x: Vec<Vec2> = Vec::new();
    let (mut polys, mut segs, mut pips) = (0usize, 0usize, 0usize);
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        match t[0] {
            "P" => {
                let n: usize = t[1].parse().unwrap();
                poly = (0..n).map(|i| v3(&t, 2 + 3 * i)).collect();
                // the polygon's plane comes from the library's compute_polygon_plane_coefficients
                // (verified in R1046); check the port gives the same before using it
                let mut nn = [0.0; 3];
                let mut dd = 0.0;
                let l = compute_polygon_plane_coefficients(&mut nn, &mut dd, &poly, n as i32);
                normal = v3(&t, 2 + 3 * n);
                d = hexf(t[5 + 3 * n]);
                lc = t[6 + 3 * n].parse().unwrap();
                assert_eq!((nn.map(f64::to_bits), dd.to_bits(), l), (normal.map(f64::to_bits), d.to_bits(), lc), "{line}");
                polys += 1;
            }
            "PM" => {
                pm = calculate_projection_matrix(&normal, lc);
                let mut got = "PM".to_string();
                for r in 0..2 {
                    for c in 0..3 {
                        got += &format!(" {}", h(pm.at(r, c)));
                    }
                }
                assert_eq!(got, line, "calculate_projection_matrix of polygon {polys}");
            }
            "PX" => {
                project_to_2d(&mut x, &poly, &normal, lc);
                let mut got = "PX".to_string();
                for q in &x {
                    got += &format!(" {} {}", h(q[0]), h(q[1]));
                }
                assert_eq!(got, line, "project_to_2d of polygon {polys}");
            }
            "PY" => {
                let mut y: Vec<Vec2> = Vec::new();
                project_to_2d_on_plane(&mut y, &poly, &normal);
                let mut got = "PY".to_string();
                for q in &y {
                    got += &format!(" {} {}", h(q[0]), h(q[1]));
                }
                assert_eq!(got, line, "project_to_2d (3 args) of polygon {polys}");
            }
            "D" => {
                let (mut i, mut j, mut k) = (-1, -1, -1);
                let b = determine_three_noncollinear_vertices(&mut i, &mut j, &mut k, &poly, &normal, lc);
                assert_eq!(format!("D {} {} {} {}", b as i32, i, j, k), line, "polygon {polys}");
            }
            "S" => {
                let q = v3(&t, 1);
                let r = v3(&t, 4);
                let a1 = compute_segment_plane_intersection_type(&q, &r, &poly, &normal, lc);
                let a2 = compute_segment_line_plane_intersection_type(&q, &r, &poly, lc, &normal);
                let mut p: Vec3 = [7.0; 3];
                let a3 = compute_line_plane_intersection(&mut p, &q, &r, &poly, lc, &normal, d);
                let got = format!(
                    "S {} {} {} {} {} {} {} {} {} {} {} {}",
                    t[1], t[2], t[3], t[4], t[5], t[6], a1, a2, a3, h(p[0]), h(p[1]), h(p[2])
                );
                assert_eq!(got, line, "polygon {polys}");
                segs += 1;
            }
            "Q" => {
                let q = v3(&t, 1);
                let c3 = compute_point_in_polygon_test(&q, &poly, &normal, lc);
                let q2 = pm.mul_vec3(&q);
                let c2 = compute_point_in_polygon_test_2d(&q2, &x);
                assert_eq!(format!("Q {} {} {} {} {}", t[1], t[2], t[3], c3, c2), line, "polygon {polys}");
                pips += 1;
            }
            other => panic!("unknown tag {other}"),
        }
    }
    eprintln!("math2_native_parity: {polys} polygons, {segs} segments / lines, {pips} point-in-polygon queries, all equal");
    assert_eq!(polys, 1500);
}
