//! Native parity of utils.cpp's directory registry (utils.rs): set_var_dir / var_dir / var, set_resources_dir /
//! resources_dir, set_temporary_dir / temporary_dir, set_local_dir / localization_dir, set_sys_shapes_dir /
//! sys_shapes_dir, set_data_dir / data_dir, custom_shapes_dir, is_shapes_dir, encode_path / decode_path, against
//! vectors the pin wrote (tests/data/utils_dirs/gen.cpp). The registry is global state: one test runs it all.
use libslic3r::utils::*;
use std::io::Read;

fn unhex(s: &str) -> String {
    if s == "-" {
        return String::new();
    }
    String::from_utf8((0..s.len() / 2).map(|k| u8::from_str_radix(&s[2 * k..2 * k + 2], 16).unwrap()).collect()).unwrap()
}

fn hex(s: &str) -> String {
    if s.is_empty() {
        return "-".to_string();
    }
    s.bytes().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn utils_dirs_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/utils_dirs/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let (dir, name, probe) = (unhex(t[1]), unhex(t[2]), unhex(t[3]));
        let want: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let sys = unhex(want[10]);
        set_var_dir(&dir);
        set_resources_dir(&format!("{dir}r"));
        set_temporary_dir(&format!("{dir}t"));
        set_local_dir(&format!("{dir}l"));
        set_sys_shapes_dir(&sys);
        set_data_dir(&dir);
        let got = format!(
            "{} {} {} {} {} {} {} {} {} {} {} {}",
            hex(&var(&name)),
            hex(&custom_shapes_dir()),
            is_shapes_dir(&probe) as i32,
            is_shapes_dir(&format!("{dir}/shapes")) as i32,
            hex(&encode_path(&name)),
            hex(&decode_path(&name)),
            hex(&var_dir()),
            hex(&resources_dir().to_string_lossy()),
            hex(&temporary_dir()),
            hex(&localization_dir()),
            hex(&sys_shapes_dir()),
            hex(&data_dir())
        );
        cases += 1;
        if got != rhs.trim() {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("dir {dir:?} name {name:?} probe {probe:?}\n want {rhs}\n got  {got}"));
            }
        }
    }
    eprintln!("utils dirs: {cases} cases, {bad} mismatches");
    assert_eq!(cases, 3000);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
