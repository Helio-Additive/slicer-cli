//! utils.rs `normalize_utf8_nfc` (faithful gate NORMALIZE_UTF8_NFC_ICU) against the pin's (utils.cpp,
//! boost::locale::normalize(norm_nfc) on ICU, locale C.UTF-8; tests/data/normalize_utf8_nfc/gen.cpp): every code
//! point but the surrogates as a one-character string (the `S` lines list those whose NFC differs, every other one
//! is its own NFC) and 15,000 random strings of starters, combining marks of many classes, precomposed letters,
//! Hangul jamo and syllables, exclusions, singletons and pairs of starters that compose.
use libslic3r::utils::normalize_utf8_nfc;
use std::collections::HashMap;
use std::io::Read;

fn unhex(h: &str) -> String {
    if h == "-" {
        return String::new();
    }
    let bytes: Vec<u8> = (0..h.len() / 2).map(|i| u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap()).collect();
    String::from_utf8(bytes).expect("utf-8")
}

#[test]
fn normalize_utf8_nfc_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/normalize_utf8_nfc/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut changed: HashMap<u32, String> = HashMap::new();
    let (mut strings, mut bad) = (0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let t: Vec<&str> = row.split(' ').collect();
        match t[0] {
            "S" => {
                changed.insert(u32::from_str_radix(t[1], 16).unwrap(), unhex(t[2]));
            }
            _ => {
                strings += 1;
                let (src, want) = (unhex(t[1]), unhex(t[2]));
                let got = normalize_utf8_nfc(&src);
                if got != want {
                    bad += 1;
                    if first.len() < 4 {
                        first.push(format!("{:?}: want {:?} got {:?}", src.chars().map(|c| c as u32).collect::<Vec<_>>(), want.chars().map(|c| c as u32).collect::<Vec<_>>(), got.chars().map(|c| c as u32).collect::<Vec<_>>()));
                    }
                }
            }
        }
    }
    let mut code_points = 0usize;
    for cp in 1u32..=0x10FFFF {
        let Some(ch) = char::from_u32(cp) else { continue };
        code_points += 1;
        let src = ch.to_string();
        let want = changed.get(&cp).cloned().unwrap_or_else(|| src.clone());
        let got = normalize_utf8_nfc(&src);
        if got != want {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("U+{cp:04X}: want {:?} got {:?}", want.chars().map(|c| c as u32).collect::<Vec<_>>(), got.chars().map(|c| c as u32).collect::<Vec<_>>()));
            }
        }
    }
    eprintln!("normalize_utf8_nfc: {code_points} code points ({} change), {strings} strings, {bad} differing", changed.len());
    assert_eq!((code_points, changed.len(), strings), (1_112_063, 1120, 15000));
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
