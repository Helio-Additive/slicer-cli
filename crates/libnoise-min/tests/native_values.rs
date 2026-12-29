//! The values of the four modules against those of the C++ library (`data/gen.cpp`), bit for bit.

use libnoise_min::module::{Billow, Module, Perlin, RidgedMulti, Voronoi};

#[test]
fn values_equal_the_cpp_library() {
    let mut count = 0;
    for line in include_str!("data/noise.txt").lines() {
        let field: Vec<&str> = line.split(' ').collect();
        let double = |i: usize| f64::from_bits(u64::from_str_radix(field[i], 16).unwrap());
        let frequency = 1. / double(1);
        let octave_count = field[2].parse().unwrap();
        let persistence = double(3);
        let module: Box<dyn Module> = match field[0] {
            "0" => Box::new(Perlin { frequency, octave_count, persistence }),
            "1" => Box::new(Billow { frequency, octave_count, persistence }),
            "2" => Box::new(RidgedMulti { frequency, octave_count }),
            _ => Box::new(Voronoi { frequency, displacement: 1.0 }),
        };
        let value = module.get_value(double(4), double(5), double(6));
        assert_eq!(value.to_bits(), double(7).to_bits(), "{line}: {value} for {}", double(7));
        count += 1;
    }
    assert_eq!(count, 1200);
}
