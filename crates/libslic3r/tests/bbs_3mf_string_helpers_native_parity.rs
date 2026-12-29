//! bbs_3mf.cpp 557-692, the string helpers, against the pin (tests/data/bbs_3mf_string_helpers: gen.cpp calls the
//! pin's parse_int_list, join_int_list_comma, get_vec3_from_string, bbs_get_transform_from_3mf_specs_string,
//! bbs_get_offset_from_3mf_specs_string, bbs_get_unit_factor and bbs_is_valid_object_type over a fixed list of inputs,
//! inputs in hex, floats as their bits). format/bbs_3mf.rs must give the same values bit for bit.

use libslic3r::format::bbs_3mf::{
    bbs_get_offset_from_3mf_specs_string, bbs_get_transform_from_3mf_specs_string, bbs_get_unit_factor,
    bbs_is_valid_object_type, get_vec3_from_string, join_int_list_comma, parse_int_list,
};

fn unhex(s: &str) -> String {
    if s == "-" {
        return String::new();
    }
    let bytes: Vec<u8> = (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect();
    String::from_utf8(bytes).unwrap()
}

fn hex(s: &str) -> String {
    if s.is_empty() {
        return "-".into();
    }
    s.bytes().map(|b| format!("{:02x}", b)).collect()
}

#[test]
fn bbs_3mf_string_helpers_match_the_pin() {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/bbs_3mf_string_helpers/vectors.txt"))
        .expect("vectors");
    let (mut n, mut bad) = (0usize, Vec::new());
    for line in text.lines() {
        let f: Vec<&str> = line.split(' ').collect();
        let got = match f[0] {
            "ints" => {
                let v = parse_int_list(&unhex(f[1]));
                let mut s = format!("ints {} {}", f[1], v.len());
                for x in v {
                    s += &format!(" {}", x);
                }
                s
            }
            "join" => {
                let count: usize = f[1].parse().unwrap();
                let values: Vec<i32> = f[2..2 + count].iter().map(|x| x.parse().unwrap()).collect();
                let mut s = format!("join {}", count);
                for x in &values {
                    s += &format!(" {}", x);
                }
                s + &format!(" {}", hex(&join_int_list_comma(&values)))
            }
            "vec3" => {
                let v = get_vec3_from_string(&unhex(f[1]));
                format!("vec3 {} {:08x} {:08x} {:08x}", f[1], v[0].to_bits(), v[1].to_bits(), v[2].to_bits())
            }
            "mat" => {
                let t = bbs_get_transform_from_3mf_specs_string(&unhex(f[1]));
                let mut s = format!("mat {}", f[1]);
                for r in 0..4 {
                    for c in 0..4 {
                        s += &format!(" {:016x}", t[(r, c)].to_bits());
                    }
                }
                s
            }
            "off" => {
                let v = bbs_get_offset_from_3mf_specs_string(&unhex(f[1]));
                format!("off {} {:016x} {:016x} {:016x}", f[1], v[0].to_bits(), v[1].to_bits(), v[2].to_bits())
            }
            "unit" => format!("unit {} {:08x}", f[1], bbs_get_unit_factor(&unhex(f[1])).to_bits()),
            "type" => format!("type {} {}", f[1], bbs_is_valid_object_type(&unhex(f[1])) as i32),
            other => panic!("unknown row {other}"),
        };
        n += 1;
        if got != line {
            bad.push(format!("got  {got}\nwant {line}"));
        }
    }
    assert_eq!(n, 54);
    assert!(bad.is_empty(), "{} of {} rows differ:\n{}", bad.len(), n, bad.join("\n"));
}
