//! CGAL 5.4's `do_intersect_bbox_segment_aux` in doubles without static filters
//! (Bbox_3_Segment_3_do_intersect.h 130-448) against CGAL on the queries and boxes of
//! tests/data/bbox_3_segment_3_do_intersect/gen.cpp: a segment, a ray and a line each.

use std::io::Read;

use cgal_min::intersections_3::bbox_3_segment_3_do_intersect::do_intersect_bbox_segment_aux;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn bbox_3_segment_3_do_intersect_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/bbox_3_segment_3_do_intersect/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut n_cases = 0usize;
    let mut n_true = [0usize; 3];
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        let v: Vec<f64> = t[..12].iter().map(|s| hexf(s)).collect();
        let (p, q) = ([v[0], v[1], v[2]], [v[3], v[4], v[5]]);
        let bbox = [v[6], v[7], v[8], v[9], v[10], v[11]];
        for (k, (bounded_0, bounded_1)) in [(true, true), (true, false), (false, false)].into_iter().enumerate() {
            let got = do_intersect_bbox_segment_aux(&p, &q, &bbox, bounded_0, bounded_1);
            assert_eq!(got as i32, t[12 + k].parse::<i32>().unwrap(), "case {n_cases}, bounded {bounded_0} {bounded_1}: {line}");
            n_true[k] += got as usize;
        }
        n_cases += 1;
    }
    eprintln!("bbox_3_segment_3_do_intersect_native_parity: {n_cases} cases x 3, all equal; true for {} segments, {} rays, {} lines", n_true[0], n_true[1], n_true[2]);
    assert_eq!(n_cases, 40000);
    assert!(n_true[0] > 1000 && n_true[0] < n_true[1] && n_true[1] < n_true[2] && n_true[2] < 39000);
}
