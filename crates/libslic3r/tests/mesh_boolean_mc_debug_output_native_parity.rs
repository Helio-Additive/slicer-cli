//! MeshBoolean.cpp's `mcDebugOutput` (604-649), the callback MeshBoolean.cpp 658 registers with
//! `mcDebugMessageCallback`, against `mesh_boolean::mcut::mc_debug_output`.
//! tests/data/mesh_boolean_mc_debug_output/gen.cpp calls the engine's own function with every
//! combination of seven source values, seven type values and eight severity values (the
//! enumerators, zero, sums of two, the IGNORE bits, the ALL wildcards), with ids up to the
//! largest unsigned and messages with per cent signs, a tab, two lines and UTF-8, at the log
//! level "debug", and catches the log records. The port's records must be the pin's: their
//! number, each one's severity and its text.
//!
//! The engine's log macro puts "[MeshBoolean.cpp:<line> mcDebugOutput] " in front of a record's
//! text. The port's record carries the text alone (a `log` record has its own file and line), so
//! the test takes that prefix off the pin's text after checking that it names the function and a
//! line of it.

use std::io::Read;
use std::sync::Mutex;

use libslic3r::mesh_boolean::mcut::mc_debug_output;

/// the records of one call: the severity as boost::log::trivial numbers it, and the text
static RECORDS: Mutex<Vec<(i32, String)>> = Mutex::new(Vec::new());

struct Capture;

impl log::Log for Capture {
    fn enabled(&self, _metadata: &log::Metadata) -> bool {
        true
    }
    fn log(&self, record: &log::Record) {
        let level = match record.level() {
            log::Level::Trace => 0,
            log::Level::Debug => 1,
            log::Level::Info => 2,
            log::Level::Warn => 3,
            log::Level::Error => 4,
        };
        RECORDS.lock().unwrap().push((level, format!("{}", record.args())));
    }
    fn flush(&self) {}
}

static CAPTURE: Capture = Capture;

fn unhex(s: &str) -> String {
    if s == "-" {
        return String::new();
    }
    let bytes: Vec<u8> = (0..s.len() / 2).map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).expect("hex")).collect();
    String::from_utf8(bytes).expect("utf-8")
}

#[test]
fn mesh_boolean_mc_debug_output_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/mesh_boolean_mc_debug_output/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    log::set_logger(&CAPTURE).expect("the test's logger");
    log::set_max_level(log::LevelFilter::Trace);

    let lines: Vec<&str> = text.lines().collect();
    let (mut cases, mut records) = (0usize, 0usize);
    let mut by_count = [0usize; 5];
    let mut i = 0usize;
    while i < lines.len() {
        let c: Vec<&str> = lines[i].split(' ').collect();
        assert_eq!(c[0], "C", "line {i}");
        let source: u32 = c[1].parse().unwrap();
        let type_: u32 = c[2].parse().unwrap();
        let id: u32 = c[3].parse().unwrap();
        let severity: u32 = c[4].parse().unwrap();
        let length: usize = c[5].parse().unwrap();
        let message = unhex(c[6]);
        let g: Vec<&str> = lines[i + 1].split(' ').collect();
        assert_eq!(g[0], "G", "line {}", i + 1);
        let n: usize = g[1].parse().unwrap();
        i += 2;
        let mut want: Vec<(i32, String)> = Vec::new();
        for _ in 0..n {
            let l: Vec<&str> = lines[i].split(' ').collect();
            assert_eq!(l[0], "L", "line {i}");
            let pin = unhex(l[2]);
            // "[MeshBoolean.cpp:612 mcDebugOutput] mcut mcDebugOutput message ( 7 ): ... "
            let rest = pin.strip_prefix("[MeshBoolean.cpp:").unwrap_or_else(|| panic!("case {cases}: the prefix of {pin:?}"));
            let (place, body) = rest.split_once("] ").unwrap_or_else(|| panic!("case {cases}: the prefix of {pin:?}"));
            let (line, function) = place.split_once(' ').unwrap_or_else(|| panic!("case {cases}: the prefix of {pin:?}"));
            let line: u32 = line.parse().unwrap();
            assert!((604..=649).contains(&line) && function == "mcDebugOutput", "case {cases}: the prefix of {pin:?}");
            want.push((l[1].parse().unwrap(), body.to_string()));
            i += 1;
        }

        RECORDS.lock().unwrap().clear();
        mc_debug_output(source, type_, id, severity, length, &message);
        let have: Vec<(i32, String)> = RECORDS.lock().unwrap().clone();
        assert_eq!(have, want, "case {cases}: source {source} type {type_} id {id} severity {severity} message {message:?}");
        by_count[n.min(4)] += 1;
        records += n;
        cases += 1;
    }
    assert!(cases >= 392 && records >= 868 && by_count[1] >= 80 && by_count[2] >= 172 && by_count[3] >= 116 && by_count[4] >= 24, "{cases} {records} {by_count:?}");
    println!(
        "mesh_boolean_mc_debug_output_native_parity: {cases} calls, {records} records equal ({} / {} / {} / {} calls with one / two / three / four records)",
        by_count[1], by_count[2], by_count[3], by_count[4]
    );
}
