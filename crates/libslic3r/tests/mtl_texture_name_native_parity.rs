//! R1035: the texture name of an MTL `map_Kd` line past its options (objparser.cpp 379-478 `mtl_is_space` ...
//! `mtl_parse_texture_name`, called from `mtl_parseline` 515-518) against the pin: `tests/data/mtl_texture_name/
//! gen.cpp` linked against the pinned engine ran `ObjParser::mtlparse` over `cases.mtl` (27 materials) and printed
//! each material's name and `map_Kd` as hexadecimal bytes (`-` for empty), in the file's order (`vectors.txt`).
use libslic3r::format::objparser::{mtlparse, MtlData};

fn hex(s: &str) -> String {
    if s.is_empty() {
        return "-".to_owned();
    }
    s.bytes().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn mtl_texture_names_match_the_pin() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/mtl_texture_name");
    let mut data = MtlData::new();
    assert!(mtlparse(&dir.join("cases.mtl"), &mut data));
    let got: Vec<String> = data.mtl_orders.iter().map(|name| format!("{} {}", hex(name), hex(&data.new_mtl_unmap[name].map_kd))).collect();
    let want: Vec<String> = std::fs::read_to_string(dir.join("vectors.txt")).unwrap().lines().map(str::to_owned).collect();
    assert_eq!(got.len(), 27);
    let bad: Vec<String> = got.iter().zip(&want).filter(|(g, w)| g != w).map(|(g, w)| format!("got {g} want {w}")).collect();
    assert!(bad.is_empty(), "{} of {} differ:\n{}", bad.len(), want.len(), bad.join("\n"));
}
