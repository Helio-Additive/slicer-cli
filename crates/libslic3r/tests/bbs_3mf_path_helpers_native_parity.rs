//! The file-static helpers of bbs_3mf.cpp for archive member names and the exporter's lists, against the pin
//! (R1048): ZipUnicodePathExtraField::encode / decode (bbs_3mf.cpp:69-101), local_tag_name (:204-208),
//! is_texture_resource_tag (:210-214), add_vector<int> (:547-555), bbs_join_path_within_dir (:694-705),
//! bbs_encoded_has_dotdot_component (:714-729), bbs_auxiliary_subpath_safe_for_encoding (:731-736),
//! bbs_auxiliary_sanitize_after_encoding (:742-764), bbs_encoded_path_within_dir (:770-781),
//! bbs_auxiliary_shorten_subpath_for_max_path (:792-826) and PlateData::get_gcode_prediction_str /
//! get_gcode_weight_str (bbs_3mf.hpp:150-156), modify_import_color (:4389-4405), check_painting_version
//! (:4558-4562); and the port of boost::filesystem's lexically_normal (v3) that
//! bbs_join_path_within_dir calls (`norm` cases; R1048 BBS_JOIN_PATH_LEXICALLY_NORMAL).
//!
//! `tests/data/bbs_3mf_path_helpers/vectors.txt.gz` is the output of `gen.cpp` beside it (gzip -9n), which
//! compiles the pin's bbs_3mf.cpp into itself and links the engine's libslic3r.
use std::io::Read;

use libslic3r::format::bbs_3mf::{
    add_vector, bbs_auxiliary_sanitize_after_encoding, check_painting_version, modify_import_color, bbs_auxiliary_shorten_subpath_for_max_path,
    bbs_auxiliary_subpath_safe_for_encoding, bbs_encoded_has_dotdot_component, bbs_encoded_path_within_dir,
    bbs_join_path_within_dir, is_texture_resource_tag, lexically_normal, local_tag_name, PlateData,
    ZipUnicodePathExtraField,
};

fn read_vectors() -> String {
    let path = format!("{}/tests/data/bbs_3mf_path_helpers/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(path).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

fn bytes(s: &str) -> Vec<u8> {
    if s == "-" {
        return Vec::new();
    }
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
}

fn text(s: &str) -> String {
    String::from_utf8(bytes(s)).unwrap()
}

fn flag(b: bool) -> &'static str {
    if b {
        "1"
    } else {
        "0"
    }
}

#[test]
fn bbs_3mf_path_helpers_match_the_pin() {
    let vectors = read_vectors();
    let mut counts = std::collections::BTreeMap::<&str, usize>::new();
    for line in vectors.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        *counts.entry(t[0]).or_default() += 1;
        match t[0] {
            "zenc" => assert_eq!(ZipUnicodePathExtraField::encode(&text(t[1]), &text(t[2])), bytes(t[3]), "{line}"),
            "zdec" => assert_eq!(ZipUnicodePathExtraField::decode(&bytes(t[1]), &text(t[2])), text(t[3]), "{line}"),
            "tag" => {
                let name = text(t[1]);
                assert_eq!(local_tag_name(&name), text(t[2]), "{line}");
                assert_eq!(flag(is_texture_resource_tag(&name)), t[3], "{line}");
            }
            "vec" => {
                let n: usize = t[1].parse().unwrap();
                let values: Vec<i32> = t[2..2 + n].iter().map(|v| v.parse().unwrap()).collect();
                let mut stream = String::new();
                add_vector(&mut stream, &values);
                assert_eq!(stream, text(t[2 + n]), "{line}");
            }
            "join" => assert_eq!(bbs_join_path_within_dir(&text(t[1]), &text(t[2])), text(t[3]), "{line}"),
            "norm" => assert_eq!(lexically_normal(&text(t[1])), text(t[2]), "{line}"),
            "dotdot" => {
                let s = text(t[1]);
                assert_eq!(flag(bbs_encoded_has_dotdot_component(&s)), t[2], "{line}");
                assert_eq!(flag(bbs_auxiliary_subpath_safe_for_encoding(&s)), t[3], "{line}");
                assert_eq!(bbs_auxiliary_sanitize_after_encoding(&s), text(t[4]), "{line}");
            }
            "within" => assert_eq!(flag(bbs_encoded_path_within_dir(&text(t[1]), &text(t[2]))), t[3], "{line}"),
            "shorten" => {
                assert_eq!(bbs_auxiliary_shorten_subpath_for_max_path(&text(t[1]), &text(t[2])), text(t[3]), "{line}")
            }
            "plate" => {
                let mut pd = PlateData::new();
                pd.gcode_prediction = text(t[1]);
                pd.gcode_weight = text(t[2]);
                assert_eq!(pd.get_gcode_prediction_str(), text(t[3]), "{line}");
                assert_eq!(pd.get_gcode_weight_str(), text(t[4]), "{line}");
            }
            "color" => {
                let mut c: Vec<i32> = t[1..4].iter().map(|v| v.parse().unwrap()).collect();
                modify_import_color(&mut c);
                let want: Vec<i32> = t[5..8].iter().map(|v| v.parse().unwrap()).collect();
                assert_eq!(c, want, "{line}");
            }
            "paint" => {
                let what = match check_painting_version(t[1].parse().unwrap(), t[2].parse().unwrap(), &text(t[3])) {
                    Ok(()) => String::new(),
                    Err(e) => e.what,
                };
                assert_eq!(what, text(t[4]), "{line}");
            }
            "skipped" => assert_eq!(t[1], "0"),
            other => panic!("unknown line kind {other}"),
        }
    }
    let want: Vec<(&str, usize)> = vec![
        ("color", 120),
        ("dotdot", 822),
        ("join", 840),
        ("norm", 1528),
        ("paint", 40),
        ("plate", 20),
        ("shorten", 40),
        ("skipped", 1),
        ("tag", 114),
        ("vec", 100),
        ("within", 740),
        ("zdec", 738),
        ("zenc", 236),
    ];
    assert_eq!(counts.into_iter().collect::<Vec<_>>(), want);
}
