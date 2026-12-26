//! The curve fit of the seam line (`Geometry/Curves.hpp`) and the float reductions of three values against Snapmaker
//! Orca's own build (tests/data/curves/gen.cpp). It is built with Eigen 3.3.7, which adds in another order than the
//! Eigen 5 of the Bambu Studio reference; `Engine::eigen_3_3` says which of the two the shared code follows.

use libslic3r::geometry::bicubic::CubicBSplineKernel;
use libslic3r::geometry::curves::fit_cubic_bspline;

use libslic3r::triangle_set_sampling::{eigen_dot3f, eigen_squared_norm3f, Vec3f};
use std::io::Read;

fn float(word: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(word, 16).expect("eight hex digits"))
}

#[test]
fn curve_fit_and_reductions_equal_the_cpp() {
    libslic3r_snapmaker::install();
    let mut text = String::new();
    flate2::read::GzDecoder::new(&include_bytes!("data/curves/vectors.txt.gz")[..]).read_to_string(&mut text).expect("the vectors");
    let (mut fits, mut reductions) = (0, 0);
    for (number, line) in text.lines().enumerate() {
        let (call, result) = line.split_once(" -> ").expect("a result");
        let mut words = call.split(' ');
        let tag = words.next();
        let expected: Vec<&str> = result.split(' ').collect();
        let mut got: Vec<f32> = Vec::new();
        match tag {
            Some("F") => {
                let segments: usize = words.next().expect("segments").parse().expect("a number");
                let points: usize = words.next().expect("points").parse().expect("a number");
                let values: Vec<f32> = words.map(float).collect();
                let rows: Vec<&[f32]> = values.chunks(4).collect();
                assert_eq!(rows.len(), points);
                let observations: Vec<Vec<f32>> = rows.iter().map(|r| vec![r[0], r[1]]).collect();
                let observation_points: Vec<f32> = rows.iter().map(|r| r[2]).collect();
                let weights: Vec<f32> = rows.iter().map(|r| r[3]).collect();
                let curve = fit_cubic_bspline(&observations, &observation_points, &weights, segments, 0, 2);
                assert_eq!(curve.coefficients.ncols().to_string(), expected[0], "line {number}");
                got.extend(curve.coefficients.iter());
                for z in observation_points {
                    got.extend(curve.get_fitted_value::<CubicBSplineKernel>(z));
                }
                fits += 1;
            }
            Some("V") => {
                let v: Vec<f32> = words.map(float).collect();
                let (a, b) = (Vec3f::new(v[0], v[1], v[2]), Vec3f::new(v[3], v[4], v[5]));
                let unit = libslic3r::gcode::seam_placer::eigen_normalized_3f(a);
                got.extend([eigen_dot3f(&a, &b), eigen_squared_norm3f(&a), eigen_squared_norm3f(&a).sqrt(), unit.x, unit.y, unit.z]);
                reductions += 1;
            }
            other => panic!("{other:?}"),
        }
        let skip = usize::from(tag == Some("F"));
        let expected: Vec<u32> = expected[skip..].iter().map(|w| float(w).to_bits()).collect();
        let got: Vec<u32> = got.iter().map(|v| v.to_bits()).collect();
        assert_eq!(got, expected, "line {number}");
    }
    assert_eq!((fits, reductions), (260, 400));
}
