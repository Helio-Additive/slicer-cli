//! PrintConfig.cpp 11450-11476 `get_shared_poly` (with `to_points`) against the pin (tests/data/print_config_shared_poly:
//! gen.cpp calls it over fixed lists of extruder areas and prints each result's scaled points).

use libslic3r::geometry::Vec2d;
use libslic3r::print_config::config_def::get_shared_poly;

#[test]
fn get_shared_poly_matches_the_pin() {
    let quad = |x0: f64, y0: f64, x1: f64, y1: f64| vec![Vec2d::new(x0, y0), Vec2d::new(x1, y0), Vec2d::new(x1, y1), Vec2d::new(x0, y1)];
    let cases: Vec<Vec<Vec<Vec2d>>> = vec![
        vec![],
        vec![quad(0.0, 0.0, 256.0, 256.0)],
        vec![quad(0.0, 0.0, 325.0, 320.0), quad(25.0, 0.0, 350.0, 320.0)],
        vec![quad(0.0, 0.0, 100.0, 100.0), quad(150.0, 0.0, 250.0, 100.0)],
        vec![quad(0.0, 0.0, 200.0, 200.0), quad(50.0, 10.0, 250.0, 190.0), quad(20.0, 30.0, 180.0, 260.0)],
        vec![vec![Vec2d::new(10.0, 0.0), Vec2d::new(20.0, 10.0), Vec2d::new(10.0, 20.0), Vec2d::new(0.0, 10.0)], quad(5.0, 5.0, 15.0, 15.0)],
        vec![quad(0.123456, 0.987654, 100.5, 200.25), quad(-0.5, 1.5, 99.999999, 199.9999)],
        vec![quad(0.0, 0.0, 10.0, 10.0), quad(10.0, 0.0, 20.0, 10.0)],
    ];
    let want: Vec<String> = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/print_config_shared_poly/vectors.txt"))
        .expect("vectors")
        .lines()
        .map(str::to_owned)
        .collect();
    let got: Vec<String> = cases
        .iter()
        .enumerate()
        .map(|(i, areas)| {
            let p = get_shared_poly(areas);
            let mut s = format!("case {} {}", i, p.points.len());
            for q in &p.points {
                s += &format!(" {} {}", q.x, q.y);
            }
            s
        })
        .collect();
    assert_eq!(got, want);
}
