//! Native parity of `Model::set_print_speed_table` (Model.cpp 4091-4148 at the pin): the speed
//! table and the usable bed polygon the automatic brim width reads through `Model::printSpeedMap`.
//!
//! `tests/data/model_print_speed_table/vectors.txt` is the output of `gen.cpp` beside it (how to
//! build it is in its header): 240 cases in order on one table, half on the full print config, half
//! on an empty config with the printable area and some of the six speed keys (a missing key keeps
//! the previous value), with none, one or two excluded rectangles, a trailing incomplete one, or the
//! whole bed excluded. Every output field has to be equal: the speeds and the maximum bit for bit,
//! the bed polygon point for point.

use libslic3r::calib::FullDynamicPrintConfig;
use libslic3r::config::ConfigBase;
use libslic3r::geometry::PointF;
use libslic3r::model::{GlobalSpeedMap, Model};

fn hex(v: f64) -> String {
    format!("{:016x}", v.to_bits())
}

/// The ConfigOptionPoints text the generator wrote ("AxB,CxD,...").
fn points(text: &str) -> Vec<PointF> {
    text.split(',')
        .map(|p| {
            let (x, y) = p.split_once('x').expect("a point is XxY");
            PointF::new(x.parse().expect("x"), y.parse().expect("y"))
        })
        .collect()
}

#[test]
fn print_speed_table_matches_the_pin() {
    let path = format!("{}/tests/data/model_print_speed_table/vectors.txt", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut lines = text.lines();
    // Model::printSpeedMap: one static table for all cases, in order.
    let mut map = GlobalSpeedMap::default();
    let (mut cases, mut bad) = (0usize, 0usize);
    while let Some(input) = lines.next() {
        let expected = lines.next().expect("an out line after every in line");
        let mut t = input.split(' ');
        assert_eq!(t.next(), Some("in"));
        let case = t.next().expect("case");
        let full = t.next() == Some("1");
        let n: usize = t.next().expect("count").parse().expect("count");
        let mut config = if full { FullDynamicPrintConfig::full_print_config() } else { FullDynamicPrintConfig::new() };
        let mut exclude: Vec<PointF> = Vec::new();
        for _ in 0..n {
            let key = t.next().expect("key");
            let value = t.next().expect("value");
            config.set_deserialize_strict(key, value, false).unwrap_or_else(|e| panic!("{key} {value}: {e:?}"));
            if key == "bed_exclude_area" {
                exclude = points(value);
            }
        }
        Model::set_print_speed_table(&config, &exclude, &mut map);
        let mut out = format!(
            "out {case} {} {} {} {} {} {} {} {}",
            hex(map.perimeter_speed),
            hex(map.external_perimeter_speed),
            hex(map.infill_speed),
            hex(map.solid_infill_speed),
            hex(map.top_solid_infill_speed),
            hex(map.support_speed),
            hex(map.max_speed),
            map.bed_poly.points.len()
        );
        for p in &map.bed_poly.points {
            out += &format!(" {} {}", p.x(), p.y());
        }
        cases += 1;
        if out != expected {
            bad += 1;
            if bad <= 5 {
                eprintln!("case {case}\n  rust {out}\n  pin  {expected}");
            }
        }
    }
    println!("{cases} cases, {bad} differ");
    assert_eq!(cases, 240);
    assert_eq!(bad, 0);
}
