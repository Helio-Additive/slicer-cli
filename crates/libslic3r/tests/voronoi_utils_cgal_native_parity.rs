//! The pin's filtered parabola predicates (Geometry/VoronoiUtilsCgal.cpp:39-126, CGAL 5.4's
//! `Filtered_predicate` over `Interval_nt_advanced` and `MP_Float`) against
//! `voronoi_utils_cgal::impl_`, on the vectors `tests/data/voronoi_utils_cgal/gen.cpp` printed.

use std::io::Read;

use libslic3r::geometry::voronoi_utils_cgal::impl_::{parabolic_tangent_to_parabolic_tangent_orientation, parabolic_tangent_to_segment_orientation, Orientation};

fn d(tok: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(tok, 16).expect("hex bits"))
}

fn o(tok: &str) -> Orientation {
    match tok {
        "1" => Orientation::LeftTurn,
        "-1" => Orientation::RightTurn,
        "0" => Orientation::Collinear,
        _ => panic!("orientation {tok}"),
    }
}

#[test]
fn parabola_predicates_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/voronoi_utils_cgal/vectors.txt.gz");
    let mut s = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut s).expect("gunzip");
    let (mut n_seg, mut n_par, mut zeros) = (0usize, 0usize, 0usize);
    for line in s.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        let pt = |i: usize| [d(t[1 + 2 * i]), d(t[2 + 2 * i])];
        match t[0] {
            "seg" => {
                let got = parabolic_tangent_to_segment_orientation(pt(0), pt(1), pt(2), pt(3), pt(4), o(t[11]));
                let want = o(t[12]);
                assert_eq!(got, want, "ParabolicTangentToSegmentOrientation {line}");
                n_seg += 1;
                zeros += (want == Orientation::Collinear) as usize;
            }
            "par" => {
                // p f0 u0 v0 o0 f1 u1 v1 o1 r
                let p = [d(t[1]), d(t[2])];
                let f0 = [d(t[3]), d(t[4])];
                let u0 = [d(t[5]), d(t[6])];
                let v0 = [d(t[7]), d(t[8])];
                let o0 = o(t[9]);
                let f1 = [d(t[10]), d(t[11])];
                let u1 = [d(t[12]), d(t[13])];
                let v1 = [d(t[14]), d(t[15])];
                let o1 = o(t[16]);
                let want = o(t[17]);
                let got = parabolic_tangent_to_parabolic_tangent_orientation(p, f0, u0, v0, o0, f1, u1, v1, o1);
                assert_eq!(got, want, "ParabolicTangentToParabolicTangentOrientation {line}");
                n_par += 1;
                zeros += (want == Orientation::Collinear) as usize;
            }
            _ => panic!("line {line}"),
        }
    }
    eprintln!("segment {n_seg}, parabola {n_par}, collinear {zeros}");
    assert_eq!((n_seg, n_par), (9000, 12000));
}
