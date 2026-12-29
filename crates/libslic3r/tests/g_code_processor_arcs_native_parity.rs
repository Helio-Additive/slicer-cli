//! GCodeProcessor.cpp 4945-4967 `arc_interpolation` (process_G2_G3, called at 5001) against the pin
//! (tests/data/g_code_processor_arcs: gen.cpp runs the pin's GCodeProcessor over a program of arcs and prints every
//! move's interpolation points as float bits). gcode/g_code_processor.rs must give the same moves and points.

use libslic3r::gcode::g_code_processor::GCodeProcessor;
use std::io::Read;

const PROG: &str = "G28\n\
M83\n\
G1 Z0.3 F600\n\
G1 X20 Y20 F12000\n\
; FEATURE: Inner wall\n\
G2 X40 Y20 I10 J0 E1.2 F3000\n\
G3 X20 Y20 I-10 J0 E1.2\n\
G2 X20 Y20 I5 J5 E2\n\
G1 X150 Y240 F12000\n\
; FEATURE: Prime tower\n\
G3  X168.669 Y222.374   I19.307 J15.530 E0.1712\n\
G3  X165.474 Y239.816   I-16.423 J18.639 E0.1732\n\
G2 X165.48 Y239.816 I0.004 J0 E0.01\n\
G3 X175.474 Y239.816 I5 J0 Z0.8 E1\n\
G2 X185 Y230 R10 E0.8\n\
G2 X185 Y230 I3 J4 P1 E1.5\n\
G2 X190 Y230 I3 J4 P2 E1.5\n\
G1 X100 Y100 F12000\n";

#[test]
fn arc_interpolation_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/g_code_processor_arcs/vectors.txt.gz"))
        .expect("vectors");
    let mut want = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut want).expect("gzip");
    let mut p = GCodeProcessor::new();
    p.reset();
    p.apply_config(&libslic3r::print_config::PrintConfig::default());
    p.process_buffer(PROG);
    p.finalize(false);
    let moves = &p.result().moves;
    let mut got = vec![format!("moves {}", moves.len())];
    for (i, mv) in moves.iter().enumerate() {
        let mut s = format!(
            "mv {} {} {} {:08x} {}",
            i,
            mv.move_type as i32,
            mv.is_arc_move_with_interpolation_points() as i32,
            mv.volumetric_rate().to_bits(),
            mv.interpolation_points.len()
        );
        for q in &mv.interpolation_points {
            s += &format!(" {:08x} {:08x} {:08x}", q[0].to_bits(), q[1].to_bits(), q[2].to_bits());
        }
        got.push(s);
    }
    let want: Vec<&str> = want.lines().collect();
    assert_eq!(got.len(), want.len(), "{:?}", got.iter().map(|l| l.chars().take(30).collect::<String>()).collect::<Vec<_>>());
    let bad: Vec<String> = got
        .iter()
        .zip(&want)
        .filter(|(g, w)| g.as_str() != **w)
        .map(|(g, w)| format!("got  {}\nwant {}", g.chars().take(200).collect::<String>(), w.chars().take(200).collect::<String>()))
        .collect();
    assert!(bad.is_empty(), "{} moves differ:\n{}", bad.len(), bad.join("\n"));
}
