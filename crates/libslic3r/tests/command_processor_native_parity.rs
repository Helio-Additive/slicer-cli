//! The command trie of GCodeProcessor against the pin (R1048): CommandProcessor::register_command
//! (GCodeProcessor.cpp:192-212) and CommandProcessor::process_comand (:214-233), with early-quit nodes. The pin's
//! process_comand runs the handler and returns whether one ran; the port returns the handler for its caller to
//! run, so a case compares the handler the pin ran (or none) with the one the port returns.
//!
//! `tests/data/command_processor/vectors.txt` is the output of `gen.cpp` beside it, which links the engine's
//! libslic3r.
use libslic3r::gcode::g_code_processor::CommandProcessor;

const POOL: [&str; 16] =
    ["G1", "G10", "G11", "M1", "M10", "M104", "M1040", "T", "SYNC", "M62", "M622", "M623", "G", "M", "G2", "G28"];

fn text(h: &str) -> String {
    if h == "-" {
        return String::new();
    }
    String::from_utf8((0..h.len()).step_by(2).map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap()).collect()).unwrap()
}

#[test]
fn command_processor_matches_the_pin() {
    let vectors =
        std::fs::read_to_string(format!("{}/tests/data/command_processor/vectors.txt", env!("CARGO_MANIFEST_DIR")))
            .expect("vectors");
    let (mut cases, mut queries) = (0, 0);
    for line in vectors.lines() {
        let (reg, asks) = line.split_once(" | ").unwrap();
        let mut r = reg.split(' ');
        assert_eq!(r.next(), Some("case"));
        let mut cp = CommandProcessor::new();
        let n: usize = r.next().unwrap().parse().unwrap();
        for _ in 0..n {
            let i: usize = r.next().unwrap().parse().unwrap();
            let early = r.next().unwrap() == "1";
            cp.register_command(POOL[i], i, early);
        }
        let mut a = asks.split(' ');
        while let Some(cmd) = a.next() {
            let want: i64 = a.next().unwrap().parse().unwrap();
            let got = cp.process_comand(&text(cmd)).map(|i| i as i64).unwrap_or(-1);
            assert_eq!(got, want, "{line}: {}", text(cmd));
            queries += 1;
        }
        cases += 1;
    }
    assert_eq!((cases, queries), (400, 4800));
}
