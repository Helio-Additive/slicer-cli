//! CGAL 5.4's `CGAL::Random` (seeding, `get_double`, `get_int`) and `Random_points_on_sphere_3`
//! (the ray directions of `Point_inside_vertical_ray_cast`, seed 1340818006) against cgal-min's on
//! the vectors of tests/data/random/gen.cpp: every value bit-equal, but the sphere points' x and y
//! where the pin's `__sincos_stret` differs from separate `sin` / `cos` calls (cgal-min has no FFI;
//! the generator takes the pin's sine-cosine from its caller): those are counted, each within one
//! ulp, with z and the other coordinate exact.

use std::io::Read;

use cgal_min::point_generators_3::Random_points_on_sphere_3;
use cgal_min::random::Random;

#[test]
fn random_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/random/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut rng: Option<Random> = None;
    let mut sphere_rng = Random::new(1340818006);
    let mut sphere = Random_points_on_sphere_3::new(1.0, &mut sphere_rng);
    let (mut values, mut points, mut sincos_ulp) = (0usize, 0usize, 0usize);
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        let hex = |s: &str| f64::from_bits(u64::from_str_radix(s, 16).unwrap());
        match t[0] {
            "seed" => rng = Some(Random::new(t[1].parse().unwrap())),
            "d" => {
                assert_eq!(rng.as_mut().unwrap().get_double(0.0, 1.0).to_bits(), hex(t[1]).to_bits(), "get_double #{values}");
                values += 1;
            }
            "r" => {
                assert_eq!(rng.as_mut().unwrap().get_double(-2.5, 7.0).to_bits(), hex(t[1]).to_bits(), "get_double(-2.5, 7) #{values}");
                values += 1;
            }
            "i" => {
                let (lo, hi, v): (i32, i32, i32) = (t[1].parse().unwrap(), t[2].parse().unwrap(), t[3].parse().unwrap());
                assert_eq!(rng.as_mut().unwrap().get_int(lo, hi), v, "get_int({lo}, {hi}) #{values}");
                values += 1;
            }
            "p" => {
                let p = sphere.next_point();
                let want = [hex(t[1]), hex(t[2]), hex(t[3])];
                assert_eq!(p[2].to_bits(), want[2].to_bits(), "sphere point {points}: z");
                if p[0].to_bits() != want[0].to_bits() || p[1].to_bits() != want[1].to_bits() {
                    for c in 0..2 {
                        assert!((p[c].to_bits() as i64 - want[c].to_bits() as i64).abs() <= 1, "sphere point {points}: more than an ulp");
                    }
                    sincos_ulp += 1;
                }
                points += 1;
            }
            other => panic!("tag {other}"),
        }
    }
    assert_eq!((values, points), (1200, 4000));
    assert!(sincos_ulp * 20 < points, "too many sin/cos differences: {sincos_ulp}");
    eprintln!("random: {values} values over 6 seeds equal; {points} points on the sphere, {sincos_ulp} of them one ulp off in x or y (__sincos_stret), the rest equal");
}
