//! The recorded vectors of the pin a test run answers for.
//!
//! The port follows Snapmaker Orca 2.4.2 (`e8f1aa0`) and still gives the answers of 2.4.1 (`bac6fd5`) with every gate of
//! `libslic3r_snapmaker::PIN_E8F1AA0_GATES` off. Where the newer pin changed what a generator (`tests/data/<name>/gen.cpp`)
//! writes, the directory holds one file for each: `<file>.<ext>` from the C++ of `e8f1aa0` and `<file>_pin_bac6fd5.<ext>`
//! from the C++ of `bac6fd5`. Vectors depend on several gates at once; the version gate stands for them here, so such a
//! test is run with all of them on or with all of them off.
#![allow(dead_code)]

use std::io::Read;
use std::path::{Path, PathBuf};

/// Whether this run answers for the pin `e8f1aa0` (and not for `bac6fd5`).
pub fn pin_e8f1aa0() -> bool {
    libslic3r_snapmaker::pin_e8f1aa0_gate("PIN_E8F1AA0_VERSION")
}

/// `new` from the C++ of `e8f1aa0`, `old` from the C++ of `bac6fd5`.
pub fn pin_value<T>(new: T, old: T) -> T {
    if pin_e8f1aa0() {
        new
    } else {
        old
    }
}

/// The text of `tests/data/<file>`, unpacked when it is a `.gz`; where the run answers for `bac6fd5` and the two pins
/// differ, that of its `_pin_bac6fd5` sibling. Where few lines of a big file differ, the sibling is
/// `<stem>_pin_bac6fd5.lines.gz` instead of a second copy: `<line number from 1> <the line>` for each line that takes the
/// place of the one in `<file>`.
pub fn read_pin_vectors(file: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(file);
    if pin_e8f1aa0() {
        return read_text(&path);
    }
    let name = path.file_name().and_then(|n| n.to_str()).expect("a file name");
    let (stem, ext) = name.split_once('.').expect("an extension");
    let old: PathBuf = path.with_file_name(format!("{stem}_pin_bac6fd5.{ext}"));
    if old.exists() {
        return read_text(&old);
    }
    let text = read_text(&path);
    let lines_path = path.with_file_name(format!("{stem}_pin_bac6fd5.lines.gz"));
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
