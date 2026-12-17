//! Orient.cpp 45-53 `CostItems::field_names` / `CostItems::field_values` and Orient.hpp 47 `OrientMesh::apply`
//! against the pin's own translation unit (tests/data/orient_cost_items/gen.cpp): the names line; 4,000 cost sets
//! (zeros of both signs, ties of the one-decimal rounding, tiny and huge values, infinities, NaNs of both signs, a
//! denormal) as `std::fixed << std::setprecision(1)` prints them; 200 meshes with and without a setter, applied
//! once or twice: the number of calls and the angle, orientation and name the setter was given.
use libslic3r::orient::{CostItems, OrientMesh};
use std::io::Read;
use std::sync::{Arc, Mutex};

fn f(hex: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(hex, 16).expect("float bits"))
}
fn d(hex: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(hex, 16).expect("double bits"))
}

#[test]
fn orient_cost_items_and_apply_match_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_cost_items/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut names, mut values, mut applies, mut called, mut bad) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        if let Some(want) = row.strip_prefix("N|") {
            names += 1;
            if CostItems::field_names() != want {
                bad += 1;
                first.get_or_insert(format!("line {}: field_names", ln + 1));
            }
        } else if row.starts_with("V ") {
            let (lhs, want) = row.split_once('|').expect("|");
            let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
            let mut ci = CostItems::default();
            ci.overhang = f(t[1]);
            ci.bottom = f(t[2]);
            ci.bottom_hull = f(t[3]);
            ci.contour = f(t[4]);
            ci.area_laf = f(t[5]);
            ci.area_projected = f(t[6]);
            ci.unprintability = f(t[7]);
            values += 1;
            let got = ci.field_values();
            if got != want {
                bad += 1;
                first.get_or_insert(format!("line {}: got {got:?} want {want:?}", ln + 1));
            }
        } else {
            let (lhs, want) = row.split_once(" = ").expect("=");
            let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
            assert_eq!(t[0], "A");
            let has = t[1] == "1";
            let times: usize = t[2].parse().unwrap();
            let mut om = OrientMesh::default();
            om.angle = d(t[3]);
            om.orientation = nalgebra::Vector3::new(d(t[4]), d(t[5]), d(t[6]));
            om.name = t[7].to_string();
            let seen: Arc<Mutex<(usize, String)>> = Arc::new(Mutex::new((0, String::new())));
            if has {
                let seen = seen.clone();
                om.setter = Some(Arc::new(move |m: &OrientMesh| {
                    let mut s = seen.lock().unwrap();
                    s.0 += 1;
                    s.1 = format!(
                        " {:016x} {:016x} {:016x} {:016x} {}",
                        m.angle.to_bits(),
                        m.orientation.x.to_bits(),
                        m.orientation.y.to_bits(),
                        m.orientation.z.to_bits(),
                        m.name
                    );
                }));
            }
            for _ in 0..times {
                om.apply();
            }
            // a copy shares the callable, as a copy of the pin's std::function calls the same closure state
            let s = seen.lock().unwrap();
            let got = format!("{}{}", s.0, s.1);
            applies += 1;
            if s.0 > 0 {
                called += 1;
            }
            if got != want {
                bad += 1;
                first.get_or_insert(format!("line {}: got {got:?} want {want:?}", ln + 1));
            }
        }
    }
    eprintln!("orient cost items: {names} names line, {values} value lines, {applies} apply cases ({called} with a setter), {bad} differ");
    assert_eq!((names, values, applies), (1, 4000, 200));
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
