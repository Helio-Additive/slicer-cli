//! `data/fuzzy_regions_order.txt`: different fuzzy skin settings in the order a layer has them, and the order
//! `regions_by_fuzzify` gives them in (FuzzySkin.cpp 164-203), written by a program with the `std::hash<FuzzySkinConfig>` of
//! PerimeterGenerator.hpp 43-57, Apple's libc++ and Boost 1.90.

use libslic3r_snapmaker::fuzzy_skin::{order_of_regions, FuzzySkinConfig};

#[test]
fn the_fuzzy_regions_are_in_the_order_of_the_unordered_map() {
    let mut cases = 0;
    for line in include_str!("data/fuzzy_regions_order.txt").lines() {
        let (configs, order) = line.split_once('=').expect("a line of the program");
        let configs: Vec<FuzzySkinConfig> = configs
            .split_whitespace()
            .map(|config| {
                let v: Vec<f64> = config.split(',').map(|v| v.parse().expect("a number")).collect();
                FuzzySkinConfig {
                    type_: v[0] as i32,
                    thickness: v[1] as i64,
                    point_distance: v[2] as i64,
                    fuzzy_first_layer: v[3] != 0.,
                    noise_type: v[4] as i32,
                    noise_scale: v[5],
                    noise_octaves: v[6] as i32,
                    noise_persistence: v[7],
                    mode: v[8] as i32,
                }
            })
            .collect();
        let order: Vec<usize> = order.split_whitespace().map(|v| v.parse().expect("a number")).collect();
        assert_eq!(order_of_regions(&configs), order);
        cases += 1;
    }
    assert_eq!(cases, 20);
}
