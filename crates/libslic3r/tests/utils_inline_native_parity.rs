//! Utils.hpp's inline helpers against the pin (R1051, R1052): round_divide, round_up_divide (Utils.hpp:150-159),
//! next_highest_power_of_2 (:300-351, the uint16_t / uint32_t / uint64_t / size_t overloads), prev_idx_modulo and
//! next_idx_modulo (:364-390, by count and by container), get_bbl_time_dhms (:546), get_timezone_utc_hm (:599),
//! get_time_dhm (:617), get_time_hms (:638), get_bbl_monitor_time_dhm (:651), format_time_hm (:675),
//! get_bbl_remain_time_dhms (:748), filter_characters (:772, on bytes: texts and filters that are not ASCII too)
//! and convert_to_full_version (:114).
//!
//! `tests/data/utils_inline/vectors.txt.gz` is the output of `gen.cpp` beside it, which links the engine's libslic3r.
use libslic3r::utils::{
    convert_to_full_version, filter_characters, format_time_hm, get_bbl_monitor_time_dhm, get_bbl_remain_time_dhms,
    get_bbl_time_dhms, get_time_dhm, get_time_hms, get_timezone_utc_hm, next_highest_power_of_2,
    next_highest_power_of_2_u16, next_highest_power_of_2_u32, next_highest_power_of_2_u64, next_idx_modulo,
    prev_idx_modulo, round_divide, round_up_divide, IdxModuloOfContainer, NextHighestPowerOf2,
};

fn unhex_bytes(s: &str) -> Vec<u8> {
    if s == "-" {
        return Vec::new();
    }
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
}

fn unhex(s: &str) -> String {
    if s == "-" {
        return String::new();
    }
    let bytes: Vec<u8> = (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect();
    String::from_utf8(bytes).expect("UTF-8")
}

/// A C `%a` float (printed from a `float` promoted to double).
fn hexf(s: &str) -> f32 {
    let (neg, s) = match s.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, s),
    };
    let s = s.strip_prefix("0x").expect("hex float");
    let (mantissa, exponent) = s.split_once('p').expect("exponent");
    let (int_part, frac_part) = mantissa.split_once('.').unwrap_or((mantissa, ""));
    let mut value = u64::from_str_radix(int_part, 16).unwrap() as f64;
    let mut scale = 1.0 / 16.0;
    for c in frac_part.chars() {
        value += c.to_digit(16).unwrap() as f64 * scale;
        scale /= 16.0;
    }
    let value = value * 2f64.powi(exponent.parse::<i32>().unwrap());
    (if neg { -value } else { value }) as f32
}

#[test]
fn utils_inline_native_parity() {
    let path = format!("{}/tests/data/utils_inline/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let mut text = String::new();
    {
        use std::io::Read;
        let file = std::fs::File::open(path).expect("vectors");
        flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    }
    let mut rows = 0usize;
    let mut failures: Vec<String> = Vec::new();
    for line in text.lines() {
        let f: Vec<&str> = line.split(' ').collect();
        let (got, want): (String, String) = match f[0] {
            "RD" => (round_divide(f[1].parse().unwrap(), f[2].parse().unwrap()).to_string(), f[3].to_string()),
            "RU" => (round_up_divide(f[1].parse().unwrap(), f[2].parse().unwrap()).to_string(), f[3].to_string()),
            // The overloads under the pin's name (the trait's impls) and their old Rust names.
            "P16" => {
                let v: u16 = f[1].parse().unwrap();
                assert_eq!(next_highest_power_of_2_u16(v), NextHighestPowerOf2::next_highest_power_of_2(v));
                (NextHighestPowerOf2::next_highest_power_of_2(v).to_string(), f[2].to_string())
            }
            "P32" => {
                let v: u32 = f[1].parse().unwrap();
                assert_eq!(next_highest_power_of_2_u32(v), NextHighestPowerOf2::next_highest_power_of_2(v));
                (NextHighestPowerOf2::next_highest_power_of_2(v).to_string(), f[2].to_string())
            }
            "P64" => {
                let v: u64 = f[1].parse().unwrap();
                assert_eq!(next_highest_power_of_2_u64(v), NextHighestPowerOf2::next_highest_power_of_2(v));
                (NextHighestPowerOf2::next_highest_power_of_2(v).to_string(), f[2].to_string())
            }
            "PS" => (next_highest_power_of_2(f[1].parse().unwrap()).to_string(), f[2].to_string()),
            "PI" => (prev_idx_modulo(f[1].parse().unwrap(), f[2].parse().unwrap()).to_string(), f[3].to_string()),
            "NI" => (next_idx_modulo(f[1].parse().unwrap(), f[2].parse().unwrap()).to_string(), f[3].to_string()),
            // The overloads that take the container (a vector of f[2] items).
            "PIC" => {
                let container = vec![0i32; f[2].parse().unwrap()];
                let idx: usize = f[1].parse().unwrap();
                (IdxModuloOfContainer::prev_idx_modulo(idx, &container[..]).to_string(), f[3].to_string())
            }
            "NIC" => {
                let container = vec![0i32; f[2].parse().unwrap()];
                let idx: usize = f[1].parse().unwrap();
                (IdxModuloOfContainer::next_idx_modulo(idx, &container[..]).to_string(), f[3].to_string())
            }
            "T" => {
                let t = hexf(f[2]);
                let got = match f[1] {
                    "bbl" => get_bbl_time_dhms(t),
                    "dhm" => get_time_dhm(t),
                    "hms" => get_time_hms(t),
                    "monitor" => get_bbl_monitor_time_dhm(t),
                    "remain" => get_bbl_remain_time_dhms(t),
                    other => panic!("time kind {other}"),
                };
                (got, unhex(f[3]))
            }
            "TZ" => (get_timezone_utc_hm(f[1].parse().unwrap()), unhex(f[2])),
            "FT" => (format_time_hm(f[1].parse().unwrap(), f[2].parse().unwrap(), f[3] == "1"), unhex(f[4])),
            "FC" => {
                // Bytes, as the pin's std::string: the result need not be UTF-8.
                let got = filter_characters(unhex_bytes(f[1]), unhex_bytes(f[2]));
                (format!("{got:02x?}"), format!("{:02x?}", unhex_bytes(f[3])))
            }
            "FV" => (convert_to_full_version(&unhex(f[1])), unhex(f[2])),
            other => panic!("row kind {other}"),
        };
        rows += 1;
        if got != want {
            failures.push(format!("{line}: got {got:?}, the pin {want:?}"));
        }
    }
    assert!(rows >= 7300, "only {rows} rows");
    assert!(failures.is_empty(), "{} of {rows} rows differ:\n{}", failures.len(), failures[..failures.len().min(30)].join("\n"));
    eprintln!("utils_inline: {rows} rows");
}
