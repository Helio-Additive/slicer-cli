//! bbs_3mf.cpp 517-522 `bbs_has_attribute_value_int` and 538-545 `add_vec3` against the pin
//! (tests/data/bbs_3mf_attribute_helpers: gen.cpp calls them over an attribute array and fixed float vectors).

use libslic3r::format::bbs_3mf::{add_vec3, bbs_has_attribute_value_int};
use libslic3r::normal_utils::Vec3f;

#[test]
fn attribute_helpers_match_the_pin() {
    let want: Vec<String> = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/bbs_3mf_attribute_helpers/vectors.txt"))
        .expect("vectors")
        .lines()
        .map(str::to_owned)
        .collect();
    let attrs: Vec<(String, String)> = [("id", "3"), ("objectid", ""), ("transform", "1 0 0"), ("printable", "0"), ("ID", "7")]
        .iter()
        .map(|(k, v)| (k.to_string(), v.to_string()))
        .collect();
    let mut got = Vec::new();
    for key in ["id", "objectid", "transform", "printable", "ID", "missing", "", "3"] {
        got.push(format!("has {} {}", if key.is_empty() { "-" } else { key }, bbs_has_attribute_value_int(&attrs, key) as i32));
    }
    got.push(format!("has_empty_list {}", bbs_has_attribute_value_int(&[], "id") as i32));
    let vecs = [
        Vec3f::new(0.0, -0.0, 1.5),
        Vec3f::new(0.1, 1.0 / 3.0, 123456.7),
        Vec3f::new(1234567.0, 1e-5, -3.25e10),
        Vec3f::new(12.800000190734863, -12.8, 999999.5),
        Vec3f::new(1e-4, 0.000123456, 100000.0),
    ];
    for v in &vecs {
        let mut s = String::new();
        add_vec3(&mut s, v);
        got.push(format!("vec3 {}", s));
    }
    assert_eq!(got, want);
}
