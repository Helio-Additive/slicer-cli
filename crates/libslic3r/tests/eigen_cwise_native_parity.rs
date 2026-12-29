//! eigen-min plugins/matrix_cwise_binary_ops.rs (`cwiseMin`, `cwiseMax`, `cwiseProduct`, `cwiseQuotient`) and
//! plugins/matrix_cwise_unary_ops.rs (`cwiseAbs`), with core/arch/neon/packet_math.rs (the FMIN / FMAX lanes of
//! `pmin` / `pmax`), against Eigen 5.0.1 on the pin's Point.hpp types compiled with the engine's flags
//! (tests/data/eigen_cwise/gen.cpp), and the pin's own BoundingBoxf / BoundingBoxf3 / BoundingBox merges
//! (BoundingBox.cpp 73-84 / 137-148): every coefficient bit for bit, on values with signed zeros, NaNs and infinities.
//! The engine's geometry::BoundingBoxF / BoundingBox3F merges (gate BOUNDING_BOX_EIGEN_CWISE) must equal the pin's;
//! so must bounding_box.rs BoundingBoxf / BoundingBoxf3 built from points, merge_point and merge_bb (gate
//! BOUNDING_BOXF_EIGEN_CWISE).
use eigen_min::plugins::matrix_cwise_binary_ops::{
    cwise_max2, cwise_max3, cwise_max_i64, cwise_min2, cwise_min3, cwise_min_i64, cwise_product, cwise_quotient, cwise_quotient33,
};
use eigen_min::plugins::matrix_cwise_unary_ops::{cwise_abs_f32, cwise_abs_f64, cwise_abs_i64};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}
fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}
fn hi(s: &str) -> i64 {
    u64::from_str_radix(s, 16).expect("hex") as i64
}
fn bd(v: &[f64]) -> Vec<String> {
    v.iter().map(|x| format!("{:016x}", x.to_bits())).collect()
}
fn bf(v: &[f32]) -> Vec<String> {
    v.iter().map(|x| format!("{:08x}", x.to_bits())).collect()
}
fn bi(v: &[i64]) -> Vec<String> {
    v.iter().map(|x| format!("{:016x}", *x as u64)).collect()
}

#[test]
fn eigen_cwise_matches_eigen_and_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_cwise/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<&str, (usize, usize)>::new();
    let mut engine_bb_differs = 0usize;
    let mut geometry_bb_differs = 0usize;
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let tag = t[0];
        let got: Vec<String> = match tag {
            "D2" => {
                let a = [hd(t[1]), hd(t[2])];
                let b = [hd(t[3]), hd(t[4])];
                [bd(&cwise_min2(&a, &b)), bd(&cwise_max2(&a, &b)), bd(&cwise_abs_f64(&a)), bd(&cwise_product(&a, &b)), bd(&cwise_quotient(&a, &b))].concat()
            }
            "D3" => {
                let a = [hd(t[1]), hd(t[2]), hd(t[3])];
                let b = [hd(t[4]), hd(t[5]), hd(t[6])];
                [bd(&cwise_min3(&a, &b)), bd(&cwise_max3(&a, &b)), bd(&cwise_abs_f64(&a)), bd(&cwise_product(&a, &b)), bd(&cwise_quotient(&a, &b))].concat()
            }
            "F2" => {
                let a = [hf(t[1]), hf(t[2])];
                let b = [hf(t[3]), hf(t[4])];
                [bf(&cwise_min2(&a, &b)), bf(&cwise_max2(&a, &b)), bf(&cwise_abs_f32(&a)), bf(&cwise_product(&a, &b)), bf(&cwise_quotient(&a, &b))].concat()
            }
            "F3" => {
                let a = [hf(t[1]), hf(t[2]), hf(t[3])];
                let b = [hf(t[4]), hf(t[5]), hf(t[6])];
                [bf(&cwise_min3(&a, &b)), bf(&cwise_max3(&a, &b)), bf(&cwise_abs_f32(&a)), bf(&cwise_product(&a, &b)), bf(&cwise_quotient(&a, &b))].concat()
            }
            "I2" => {
                let a = [hi(t[1]), hi(t[2])];
                let b = [hi(t[3]), hi(t[4])];
                [bi(&cwise_min_i64(&a, &b)), bi(&cwise_max_i64(&a, &b)), bi(&cwise_abs_i64(&a))].concat()
            }
            "I3" => {
                let a = [hi(t[1]), hi(t[2]), hi(t[3])];
                let b = [hi(t[4]), hi(t[5]), hi(t[6])];
                [bi(&cwise_min_i64(&a, &b)), bi(&cwise_max_i64(&a, &b)), bi(&cwise_abs_i64(&a))].concat()
            }
            "M3" => {
                let m = |o: usize| -> [[f64; 3]; 3] { std::array::from_fn(|r| std::array::from_fn(|c| hd(t[o + 3 * r + c]))) };
                let q = cwise_quotient33(&m(1), &m(10));
                q.iter().flat_map(|r| bd(r)).collect()
            }
            "BB" => {
                // BoundingBoxf: min = max = a, then min.cwiseMin(b), max.cwiseMax(b); likewise BoundingBoxf3, BoundingBox
                let (a, b) = ([hd(t[1]), hd(t[2])], [hd(t[3]), hd(t[4])]);
                let (a3, b3) = ([hd(t[9]), hd(t[10]), hd(t[11])], [hd(t[12]), hd(t[13]), hd(t[14])]);
                let (p, q) = ([hi(t[21]), hi(t[22])], [hi(t[23]), hi(t[24])]);
                let mut eng = libslic3r::bounding_box::BoundingBoxf::new();
                eng.merge_point(libslic3r::geometry::Vec2d::new(a[0], a[1]));
                eng.merge_point(libslic3r::geometry::Vec2d::new(b[0], b[1]));
                let mut eng3 = libslic3r::bounding_box::BoundingBoxf3::new();
                eng3.merge_point(libslic3r::geometry::Vec3d::new(a3[0], a3[1], a3[2]));
                eng3.merge_point(libslic3r::geometry::Vec3d::new(b3[0], b3[1], b3[2]));
                let eng_bits = [
                    bd(&[eng.min.x, eng.min.y]),
                    bd(&[eng.max.x, eng.max.y]),
                    bd(&[eng3.min.x, eng3.min.y, eng3.min.z]),
                    bd(&[eng3.max.x, eng3.max.y, eng3.max.z]),
                ]
                .concat();
                let want_f: Vec<String> = [&t[5..9], &t[15..21]].concat().iter().map(|s| s.to_string()).collect();
                // and the same corners through new_from_points_slice / from_iterator and merge_bb
                let c2 = libslic3r::bounding_box::BoundingBoxf::new_from_points_slice(&[libslic3r::geometry::Vec2d::new(a[0], a[1]), libslic3r::geometry::Vec2d::new(b[0], b[1])]);
                let c3 = libslic3r::bounding_box::BoundingBoxf3::new_from_points_slice(&[libslic3r::geometry::Vec3d::new(a3[0], a3[1], a3[2]), libslic3r::geometry::Vec3d::new(b3[0], b3[1], b3[2])]);
                let mut mb2 = libslic3r::bounding_box::BoundingBoxf::new();
                mb2.merge_point(libslic3r::geometry::Vec2d::new(a[0], a[1]));
                let mut ob2 = libslic3r::bounding_box::BoundingBoxf::new();
                ob2.merge_point(libslic3r::geometry::Vec2d::new(b[0], b[1]));
                mb2.merge_bb(&ob2);
                let mut mb3 = libslic3r::bounding_box::BoundingBoxf3::new();
                mb3.merge_point(libslic3r::geometry::Vec3d::new(a3[0], a3[1], a3[2]));
                let mut ob3 = libslic3r::bounding_box::BoundingBoxf3::new();
                ob3.merge_point(libslic3r::geometry::Vec3d::new(b3[0], b3[1], b3[2]));
                mb3.merge_bb(&ob3);
                let more = [
                    bd(&[c2.min.x, c2.min.y]),
                    bd(&[c2.max.x, c2.max.y]),
                    bd(&[c3.min.x, c3.min.y, c3.min.z]),
                    bd(&[c3.max.x, c3.max.y, c3.max.z]),
                ]
                .concat();
                let more_b = [
                    bd(&[mb2.min.x, mb2.min.y]),
                    bd(&[mb2.max.x, mb2.max.y]),
                    bd(&[mb3.min.x, mb3.min.y, mb3.min.z]),
                    bd(&[mb3.max.x, mb3.max.y, mb3.max.z]),
                ]
                .concat();
                if eng_bits != want_f || more != want_f || more_b != want_f {
                    engine_bb_differs += 1;
                }
                // geometry::BoundingBoxF / BoundingBox3F (gate BOUNDING_BOX_EIGEN_CWISE, on by default)
                let mut g2 = libslic3r::geometry::BoundingBoxF::new();
                g2.merge_point(libslic3r::geometry::PointF::new(a[0], a[1]));
                g2.merge_point(libslic3r::geometry::PointF::new(b[0], b[1]));
                let mut g3 = libslic3r::geometry::BoundingBox3F::new();
                g3.merge_point(libslic3r::geometry::Point3F::new(a3[0], a3[1], a3[2]));
                g3.merge_point(libslic3r::geometry::Point3F::new(b3[0], b3[1], b3[2]));
                // and merged as boxes: (a) + (b)
                let mut m2 = libslic3r::geometry::BoundingBoxF::new();
                m2.merge(&{ let mut x = libslic3r::geometry::BoundingBoxF::new(); x.merge_point(libslic3r::geometry::PointF::new(a[0], a[1])); x });
                m2.merge(&{ let mut x = libslic3r::geometry::BoundingBoxF::new(); x.merge_point(libslic3r::geometry::PointF::new(b[0], b[1])); x });
                let geo_bits = [
                    bd(&[g2.min.x, g2.min.y]),
                    bd(&[g2.max.x, g2.max.y]),
                    bd(&[g3.min.x, g3.min.y, g3.min.z]),
                    bd(&[g3.max.x, g3.max.y, g3.max.z]),
                ]
                .concat();
                let box_bits = [bd(&[m2.min.x, m2.min.y]), bd(&[m2.max.x, m2.max.y])].concat();
                if geo_bits != want_f || box_bits[..] != want_f[..4] {
                    geometry_bb_differs += 1;
                }
                [
                    bd(&a),
                    bd(&b),
                    bd(&cwise_min2(&a, &b)),
                    bd(&cwise_max2(&a, &b)),
                    bd(&a3),
                    bd(&b3),
                    bd(&cwise_min3(&a3, &b3)),
                    bd(&cwise_max3(&a3, &b3)),
                    bi(&p),
                    bi(&q),
                    bi(&cwise_min_i64(&p, &q)),
                    bi(&cwise_max_i64(&p, &q)),
                ]
                .concat()
            }
            _ => panic!("tag {tag}"),
        };
        let skip = match tag {
            "D2" | "F2" | "I2" => 4,
            "D3" | "F3" | "I3" => 6,
            "M3" => 18,
            _ => 0,
        };
        let want: Vec<String> = t[1 + skip..].iter().map(|s| s.to_string()).collect();
        let e = counts.entry(tag).or_default();
        e.0 += 1;
        if got != want {
            e.1 += 1;
            first.get_or_insert(format!("line {}: {tag}\n got {:?}\nwant {:?}", ln + 1, got, want));
        }
    }
    eprintln!("eigen cwise: {counts:?}; geometry::BoundingBoxF / BoundingBox3F differ from the pin in {geometry_bb_differs} of 3000; bounding_box.rs BoundingBoxf / BoundingBoxf3 (points, merge_point, merge_bb) in {engine_bb_differs} of 3000");
    assert_eq!(counts.values().map(|c| c.0).sum::<usize>(), 24000);
    assert!(counts.values().all(|c| c.1 == 0), "{}", first.unwrap_or_default());
    if libslic3r::faithful_gate("BOUNDING_BOXF_EIGEN_CWISE") {
        assert_eq!(engine_bb_differs, 0, "bounding_box.rs BoundingBoxf / BoundingBoxf3 differ from the pin");
    }
    if libslic3r::faithful_gate("BOUNDING_BOX_EIGEN_CWISE") {
        assert_eq!(geometry_bb_differs, 0, "geometry::BoundingBoxF / BoundingBox3F merges differ from the pin");
    }
}
