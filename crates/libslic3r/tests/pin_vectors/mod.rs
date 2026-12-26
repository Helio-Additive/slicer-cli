//! The recorded vectors of the pin a test run answers for.
//!
//! The port follows Bambu Studio 02.09.02.65 (`7aff212`) and still gives the answers of 02.09.01.70 (`56a57d0`) with every
//! gate of `libslic3r::PIN_7AFF212_GATES` off. Where the newer pin changed what a generator (`tests/data/<name>/gen.cpp`)
//! writes, the directory holds one file for each: `<file>.<ext>` from the C++ of `7aff212` and `<file>_pin_56a57d0.<ext>`
//! from the C++ of `56a57d0`. Vectors depend on several gates at once; the version gate stands for them here, as it does
//! in `tests/rust-engine/pin_vectors.py`, so such a test is run with all of them on or with all of them off.
#![allow(dead_code)]

use std::io::Read;
use std::path::{Path, PathBuf};

/// Whether this run answers for the pin `7aff212` (and not for `56a57d0`).
pub fn pin_7aff212() -> bool {
    libslic3r::faithful_gate("PIN_7AFF212_VERSION")
}

/// The resources of the pin `7aff212`, which reads the rule sets of the multi-diameter mode from them
/// (`info/multi_nozzle_rules.json`); the generators are given the same folder in RESOURCES_DIR.
pub fn use_pin_resources() {
    if pin_7aff212() {
        libslic3r::utils::set_resources_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../references/BambuStudio/resources"));
    }
}

/// `new` from the C++ of `7aff212`, `old` from the C++ of `56a57d0`.
pub fn pin_value<T>(new: T, old: T) -> T {
    if pin_7aff212() {
        new
    } else {
        old
    }
}

/// `tests/data/<file>`, or its `_pin_56a57d0` sibling when the run answers for that pin and the two pins differ (there is
/// one file when both write the same).
pub fn pin_vectors(file: &str) -> PathBuf {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(file);
    if pin_7aff212() {
        return path;
    }
    let name = path.file_name().and_then(|n| n.to_str()).expect("a file name");
    let (stem, ext) = name.split_once('.').expect("an extension");
    let old = path.with_file_name(format!("{stem}_pin_56a57d0.{ext}"));
    if old.exists() {
        old
    } else {
        path
    }
}

/// The text of [`pin_vectors`], unpacked when the file is a `.gz`. Where few lines of a big file differ, the file of
/// `56a57d0` is `<stem>_pin_56a57d0.lines.gz` instead of a second copy: `<line number from 1> <the line>` for each line that
/// takes the place of the one in `<file>`.
pub fn read_pin_vectors(file: &str) -> String {
    let path = pin_vectors(file);
    let text = read_text(&path);
    if pin_7aff212() {
        return text;
    }
    let name = path.file_name().and_then(|n| n.to_str()).expect("a file name");
    let lines_path = path.with_file_name(format!("{}_pin_56a57d0.lines.gz", name.split_once('.').expect("an extension").0));
    if !lines_path.exists() {
        return text;
    }
    let old_lines = read_text(&lines_path);
    let mut lines: Vec<&str> = text.split('\n').collect();
    for old in old_lines.lines() {
        let (number, line) = old.split_once(' ').expect("a line number");
        lines[number.parse::<usize>().expect("a line number") - 1] = line;
    }
    lines.join("\n")
}

fn read_text(path: &Path) -> String {
    let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    if path.extension().is_some_and(|e| e == "gz") {
        let mut text = String::new();
        flate2::read::GzDecoder::new(&bytes[..]).read_to_string(&mut text).expect("gzip");
        return text;
    }
    String::from_utf8(bytes).expect("utf-8")
}
