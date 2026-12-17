//! ShortestPath.cpp's `FlipEdge::flip` (1272-1278, the edge's end points swapped, its source index kept) and
//! `ConnectionCost::flip` (1280-1286, the cost and the flipped cost swapped) against the C++ at the pin, each after
//! zero to three calls.
//!
//! `tests/data/shortest_path_flip/vectors.txt` is the output of `gen.cpp` beside it; the header of gen.cpp describes
//! the lines. Doubles bit-equal.

use libslic3r::shortest_path::{ConnectionCost, FlipEdge};

#[test]
fn shortest_path_flip_native_parity() {
    let path = format!("{}/tests/data/shortest_path_flip/vectors.txt", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).expect("vectors");
    let d = |s: &str| f64::from_bits(u64::from_str_radix(s, 16).expect("double"));
    let (mut edges, mut costs) = (0, 0);
    for (n, line) in text.lines().enumerate() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        match t[0] {
            "E" => {
                let mut e = FlipEdge::new([d(t[1]), d(t[2])], [d(t[3]), d(t[4])], t[5].parse().expect("index"));
                let flips: usize = t[6].parse().expect("flips");
                assert_eq!(t[7], "|");
                for _ in 0..flips {
                    e.flip();
                }
                let got = [e.p1[0].to_bits(), e.p1[1].to_bits(), e.p2[0].to_bits(), e.p2[1].to_bits()];
                let want = [d(t[8]).to_bits(), d(t[9]).to_bits(), d(t[10]).to_bits(), d(t[11]).to_bits()];
                assert_eq!(got, want, "line {n}: points");
                assert_eq!(e.source_index, t[12].parse::<usize>().expect("index"), "line {n}: source index");
                assert_eq!(t.len(), 13, "line {n}: tokens");
                edges += 1;
            }
            "C" => {
                let mut k = ConnectionCost::new(d(t[1]), d(t[2]));
                let flips: usize = t[3].parse().expect("flips");
                assert_eq!(t[4], "|");
                for _ in 0..flips {
                    k.flip();
                }
                assert_eq!((k.cost.to_bits(), k.cost_flipped.to_bits()), (d(t[5]).to_bits(), d(t[6]).to_bits()), "line {n}");
                assert_eq!(t.len(), 7, "line {n}: tokens");
                costs += 1;
            }
            other => panic!("line {n}: unknown tag {other}"),
        }
    }
    assert_eq!((edges, costs), (300, 300));
}
