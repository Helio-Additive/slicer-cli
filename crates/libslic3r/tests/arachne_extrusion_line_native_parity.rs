//! `Arachne::ExtrusionLine` against Arachne/utils/ExtrusionLine.cpp and ExtrusionLine.hpp at the pin.
//!
//! `tests/data/arachne_extrusion_line/vectors.txt.gz` is the output of `gen.cpp` beside it, which links the
//! engine's libslic3r and calls the pin's functions on generated lines (open and closed, a third with steps of
//! 0.02 mm, a third of 0.2 mm and a third of 2 mm, a closed line half of the time repeating its first junction
//! at its end) and junction triples; the header comment there describes the lines. Every result is compared
//! exactly: getLength / polylineLength, getMinimalWidth, is_contour, area (its bits), shouldApplyHoleCompensation
//! at 0.8 and 0.5, toPolygon, to_thick_polyline, to_polygon, simplify with three sets of thresholds and
//! calculateExtrusionAreaDeviationError with its weighted average width.

use libslic3r::arachne::utils::extrusion_junction::ExtrusionJunction;
use libslic3r::arachne::utils::extrusion_line::{to_polygon, to_thick_polyline, ExtrusionLine};
use libslic3r::geometry::Point;
use std::io::Read;

fn read_vectors() -> String {
    let path = format!("{}/tests/data/arachne_extrusion_line/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

fn points(line: &[Point]) -> Vec<i64> {
    line.iter().flat_map(|p| [p.x, p.y]).collect()
}

#[test]
fn extrusion_line_matches_the_pin() {
    let text = read_vectors();
    let mut line: Option<ExtrusionLine> = None;
    let mut counts = std::collections::BTreeMap::<&str, (usize, usize)>::new();
    let mut first_bad: Vec<String> = Vec::new();
    for row in text.lines() {
        let mut it = row.split_whitespace();
        let tag = it.next().unwrap();
        let nums: Vec<&str> = it.collect();
        let int = |i: usize| nums[i].parse::<i64>().unwrap();
        let mut check = |name: &'static str, ok: bool, what: String| {
            let e = counts.entry(name).or_insert((0, 0));
            e.0 += 1;
            if !ok {
                e.1 += 1;
                if first_bad.len() < 12 {
                    first_bad.push(format!("{name}: {what}"));
                }
            }
        };
        match tag {
            "L" => {
                let mut l = ExtrusionLine::with_closed(int(1) as usize, int(2) != 0, int(0) != 0);
                let n = int(3) as usize;
                for k in 0..n {
                    let b = 4 + 5 * k;
                    let mut j = ExtrusionJunction::new(Point::new(int(b), int(b + 1)), int(b + 2), int(b + 3) as usize);
                    j.hole_compensation_flag = int(b + 4) != 0;
                    l.junctions.push(j);
                }
                line = Some(l);
            }
            "R" => {
                let l = line.as_ref().unwrap();
                check("ExtrusionLine::getLength", l.get_length() == int(0), format!("{} / {}", l.get_length(), nums[0]));
                check("ExtrusionLine::polylineLength", l.polyline_length() == int(1), String::new());
                check(
                    "ExtrusionLine::getMinimalWidth",
                    l.get_minimal_width() == int(2),
                    format!("{} / {}", l.get_minimal_width(), nums[2]),
                );
                check("ExtrusionLine::is_contour", (l.is_contour() as i64) == int(3), String::new());
                if nums[4] != "-" {
                    let bits = u64::from_str_radix(nums[4], 16).unwrap();
                    check("ExtrusionLine::area", l.area().to_bits() == bits, format!("{} / {}", l.area(), f64::from_bits(bits)));
                }
                check(
                    "ExtrusionLine::shouldApplyHoleCompensation",
                    (l.should_apply_hole_compensation(0.8) as i64) == int(5)
                        && (l.should_apply_hole_compensation(0.5) as i64) == int(6),
                    String::new(),
                );
                let expected: Vec<i64> = nums[8..].iter().map(|s| s.parse().unwrap()).collect();
                check("ExtrusionLine::toPolygon", points(&l.to_polygon().points) == expected, String::new());
            }
            "T" => {
                let l = line.as_ref().unwrap();
                let tp = to_thick_polyline(l);
                let n = int(0) as usize;
                let expected_points: Vec<i64> = (0..2 * n).map(|k| int(1 + k)).collect();
                let m = int(1 + 2 * n) as usize;
                let expected_widths: Vec<i64> = (0..m).map(|k| int(2 + 2 * n + k)).collect();
                let widths: Vec<i64> = tp.widths.iter().map(|&w| w as i64).collect();
                check(
                    "to_thick_polyline",
                    points(&tp.points) == expected_points
                        && widths == expected_widths
                        && tp.widths.iter().all(|w| w.fract() == 0.0),
                    String::new(),
                );
            }
            "P" => {
                let l = line.as_ref().unwrap();
                let expected: Vec<i64> = nums[1..].iter().map(|s| s.parse().unwrap()).collect();
                check("to_polygon", points(&to_polygon(l).points) == expected, String::new());
            }
            "S" => {
                let mut s = line.clone().unwrap();
                s.simplify(int(0), int(1), int(2));
                let n = int(3) as usize;
                let expected: Vec<i64> = (0..3 * n).map(|k| int(4 + k)).collect();
                let got: Vec<i64> = s.junctions.iter().flat_map(|j| [j.p.x, j.p.y, j.w]).collect();
                check("ExtrusionLine::simplify", got == expected, format!("{} junctions / {}", s.junctions.len(), n));
            }
            "D" => {
                let j = |b: usize| ExtrusionJunction::new(Point::new(int(b), int(b + 1)), int(b + 2), 0);
                let mut waw = -1;
                let err = ExtrusionLine::calculate_extrusion_area_deviation_error(j(0), j(3), j(6), &mut waw);
                check(
                    "ExtrusionLine::calculateExtrusionAreaDeviationError",
                    err == int(9) && waw == int(10),
                    format!("{err} {waw} / {} {}", nums[9], nums[10]),
                );
            }
            other => panic!("unknown line {other}"),
        }
    }
    for (name, (n, bad)) in &counts {
        println!("{name}: {} of {n} equal", n - bad);
    }
    assert!(counts.len() == 11, "every function is compared: {counts:?}");
    assert!(first_bad.is_empty(), "differs from the pin: {first_bad:#?}");
}
