//! How far a wall curls up and the line distancer in single precision, for `slowdown_for_curled_perimeters`, against
//! Snapmaker Orca's own build (tests/data/curled_walls/gen.cpp).

use libslic3r_snapmaker::aabb_tree_lines::{Linef32, LinesDistancer32};
use libslic3r_snapmaker::support::support_spots_generator::estimate_curled_up_height;
use std::io::Read;

fn float(word: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(word, 16).expect("eight hex digits"))
}

fn lines(values: &[f32]) -> Vec<Linef32> {
    values.chunks(4).map(|v| Linef32 { a: [v[0], v[1]], b: [v[2], v[3]] }).collect()
}

#[test]
fn curled_heights_and_line_distances_equal_the_cpp() {
    libslic3r_snapmaker::install();
    let mut text = String::new();
    flate2::read::GzDecoder::new(&include_bytes!("data/curled_walls/vectors.txt.gz")[..]).read_to_string(&mut text).expect("the vectors");
    let mut distancer = LinesDistancer32::new(Vec::new());
    let (mut heights, mut distances, mut hits) = (0, 0, 0_usize);
    for (number, line) in text.lines().enumerate() {
        let (call, result) = line.split_once(" ->").unwrap_or((line, ""));
        let mut words = call.split(' ');
        let tag = words.next().expect("a tag");
        let v: Vec<f32> = words.map(float).collect();
        let expected: Vec<&str> = result.split_whitespace().collect();
        let mut got: Vec<String> = Vec::new();
        let mut push = |value: f32| got.push(format!("{:08x}", value.to_bits()));
        match tag {
            "H" => {
                push(estimate_curled_up_height(v[0], v[1], v[2], v[3], v[4]));
                heights += 1;
            }
            "L" => distancer = LinesDistancer32::new(lines(&v)),
            "D" => {
                let (distance, nearest) = distancer.distance_from_lines_extra([v[0], v[1]]);
                push(distance);
                got.push(nearest.expect("a line").to_string());
                distances += 1;
            }
            "I" => {
                let points = distancer.sorted_intersections_with_line(&lines(&v)[0]);
                hits += points.len();
                points.into_iter().flatten().for_each(push);
            }
            other => panic!("{other}"),
        }
        assert_eq!(got, expected, "line {number}: {call}");
    }
    assert_eq!((heights, distances, hits), (1000, 1000, 309));
}
