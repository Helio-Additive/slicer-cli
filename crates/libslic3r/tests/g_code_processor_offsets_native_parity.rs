//! GCodeProcessor::TimeProcessor::handle_offsets_of_first_process / handle_offsets_of_second_process
//! (GCodeProcessor.cpp:1307-1378) and GCodeProcessor::CachedPosition::reset (:228-232) against the pin's compiled
//! functions: tests/data/g_code_processor_offsets (gen.cpp, its header says how it is built) prints 1,500 cases of
//! each pass (sorted and unsorted offsets and moves, ids that wrap past UINT_MAX, (unsigned)-1 ids) and 20 resets.
use std::io::Read;

use libslic3r::gcode::g_code_processor::{
    CachedPosition, ExtruderUsageBlcok, FilamentUsageBlock, InsertLineType, InsertedLinesMap, MoveVertex, TimeProcessor,
};

fn read_vectors() -> String {
    let path = format!("{}/tests/data/g_code_processor_offsets/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(path).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

struct Words<'a>(std::str::SplitWhitespace<'a>);

impl Words<'_> {
    fn next(&mut self) -> &str {
        self.0.next().expect("a word")
    }
    fn u(&mut self) -> u32 {
        self.next().parse().expect("u32")
    }
    fn i(&mut self) -> i32 {
        self.next().parse().expect("i32")
    }
    fn n(&mut self) -> usize {
        self.next().parse().expect("count")
    }
}

fn moves_of(ids: &[u32]) -> Vec<MoveVertex> {
    ids.iter()
        .map(|&id| {
            let mut m = MoveVertex::default();
            m.gcode_id = id;
            m
        })
        .collect()
}

#[test]
fn time_processor_offsets_and_cached_position_reset_match_the_pin() {
    let text = read_vectors();
    let tp = TimeProcessor::default();
    let (mut first, mut second, mut cached) = (0, 0, 0);
    for (line_no, line) in text.lines().enumerate() {
        let (input, expected) = line.split_once(" -> ").unwrap_or((line, ""));
        let mut w = Words(input.split_whitespace());
        match w.next() {
            "first" => {
                let offsets: Vec<(u32, u32)> = (0..w.n()).map(|_| (w.u(), w.u())).collect();
                let ids: Vec<u32> = (0..w.n()).map(|_| w.u()).collect();
                let mut moves = moves_of(&ids);
                let mut fblocks: Vec<FilamentUsageBlock> =
                    (0..w.n()).map(|_| FilamentUsageBlock::new(w.i(), w.i(), w.i(), w.u(), w.u())).collect();
                let mut eblocks: Vec<ExtruderUsageBlcok> = (0..w.n())
                    .map(|_| {
                        let mut b = ExtruderUsageBlcok::default();
                        b.start_id = w.u();
                        b.end_id = w.u();
                        b.post_extrusion_start_id = w.u();
                        b.post_extrusion_end_id = w.u();
                        b
                    })
                    .collect();
                let mut skippable: Vec<(u32, u32)> = (0..w.n()).map(|_| (w.u(), w.u())).collect();
                let (mut start_end, mut end_start) = (w.u(), w.u());
                tp.handle_offsets_of_first_process(
                    &offsets,
                    &mut moves,
                    &mut fblocks,
                    &mut eblocks,
                    &mut skippable,
                    &mut start_end,
                    &mut end_start,
                );
                let mut out = vec![moves.len().to_string()];
                out.extend(moves.iter().map(|m| m.gcode_id.to_string()));
                out.push(fblocks.len().to_string());
                for b in &fblocks {
                    out.push(b.lower_gcode_id.to_string());
                    out.push(b.upper_gcode_id.to_string());
                }
                out.push(eblocks.len().to_string());
                for b in &eblocks {
                    for v in [b.start_id, b.end_id, b.post_extrusion_start_id, b.post_extrusion_end_id] {
                        out.push(v.to_string());
                    }
                }
                out.push(skippable.len().to_string());
                for k in &skippable {
                    out.push(k.0.to_string());
                    out.push(k.1.to_string());
                }
                out.push(start_end.to_string());
                out.push(end_start.to_string());
                assert_eq!(out.join(" "), expected, "first-pass case at line {}", line_no + 1);
                first += 1;
            }
            "second" => {
                let mut inserted = InsertedLinesMap::new();
                for _ in 0..w.n() {
                    let (line, count) = (w.u(), w.n());
                    inserted.insert(line, vec![(String::from("M104"), InsertLineType::PreHeating); count]);
                }
                let ids: Vec<u32> = (0..w.n()).map(|_| w.u()).collect();
                let mut moves = moves_of(&ids);
                tp.handle_offsets_of_second_process(&inserted, &mut moves);
                let mut out = vec![moves.len().to_string()];
                out.extend(moves.iter().map(|m| m.gcode_id.to_string()));
                assert_eq!(out.join(" "), expected, "second-pass case at line {}", line_no + 1);
                second += 1;
            }
            "cached" => {
                let mut cp = CachedPosition { position: [1.5, -2.25, 3.0, 4.75], feedrate: 12.5 };
                cp.reset();
                let mut out: Vec<String> = cp.position.iter().map(|v| format!("{:016x}", v.to_bits())).collect();
                out.push(format!("{:08x}", cp.feedrate.to_bits()));
                assert_eq!(out.join(" "), w.0.collect::<Vec<_>>().join(" "), "cached position at line {}", line_no + 1);
                cached += 1;
            }
            other => panic!("unknown case {other}"),
        }
    }
    assert_eq!((first, second, cached), (1500, 1500, 20));
}
