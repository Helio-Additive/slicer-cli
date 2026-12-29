//! Native parity of utils.cpp's pure helpers (crate::utils): is_gcode_file, is_json_file, is_img_file,
//! is_gallery_file (the string overload), PerlUtils::path_to_filename / path_to_stem / path_to_extension /
//! path_to_parent_path (boost::filesystem v3 decomposition), format_memsize_MB and format_diameter_to_str,
//! against vectors the pin's code wrote (tests/data/utils_pure/gen.cpp).
use libslic3r::utils::perl_utils::{path_to_extension, path_to_filename, path_to_parent_path, path_to_stem};
use libslic3r::utils::{format_diameter_to_str, format_memsize_mb, is_gallery_file, is_gcode_file, is_img_file, is_json_file};
use std::io::Read;

fn unhex(s: &str) -> Vec<u8> {
    if s == "-" {
        return Vec::new();
    }
    (0..s.len() / 2).map(|k| u8::from_str_radix(&s[2 * k..2 * k + 2], 16).unwrap()).collect()
}

fn hex(s: &str) -> String {
    if s.is_empty() {
        return "-".to_string();
    }
    s.bytes().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn utils_pure_helpers_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/utils_pure/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut np, mut nf, mut nd, mut bad) = (0usize, 0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let got = match t[0] {
            "P" => {
                np += 1;
                let p = String::from_utf8(unhex(t[1])).expect("utf-8 path");
                format!(
                    "{} {} {} {} {} {} {} {}",
                    is_gcode_file(&p) as i32,
                    is_json_file(&p) as i32,
                    is_img_file(&p) as i32,
                    is_gallery_file(&p, ".stl") as i32,
                    hex(&path_to_filename(&p)),
                    hex(&path_to_stem(&p)),
                    hex(&path_to_extension(&p)),
                    hex(&path_to_parent_path(&p))
                )
            }
            "F" => {
                nf += 1;
                format_memsize_mb(t[1].parse::<u64>().unwrap() as usize)
            }
            "D" => {
                nd += 1;
                let d = f64::from_bits(u64::from_str_radix(t[1], 16).unwrap());
                format_diameter_to_str(d, t[2].parse().unwrap())
            }
            k => panic!("kind {k}"),
        };
        if got != rhs {
            bad += 1;
            if first.len() < 6 {
                first.push(format!("{row} | got {got}"));
            }
        }
    }
    eprintln!("utils: {np} path, {nf} memsize, {nd} diameter cases, {bad} mismatches");
    assert_eq!((np, nf, nd), (8000, 3000, 3000));
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
