//! Layer.cpp's perimeter continuity helpers against the C++ at the pin: `ContinuitiousDistancer::to_lines`
//! (Layer.cpp 446-454: the polyline's consecutive point pairs, nothing under two points) and
//! `get_node_continuity_rang_limit` (458-467: the width at the previous point when its index is in range and not 0,
//! else the first width, times the int `dist_scale_threshold`, 1).
//!
//! `tests/data/layer_continuity/vectors.txt` is the output of `gen.cpp` beside it; the header of gen.cpp describes
//! the lines. Integers equal, doubles bit-equal.

use libslic3r::geometry::Point;
use libslic3r::layer::{get_node_continuity_rang_limit, ContinuitiousDistancer};

#[test]
fn layer_continuity_native_parity() {
    let path = format!("{}/tests/data/layer_continuity/vectors.txt", env!("CARGO_MANIFEST_DIR"));
    let text = std::fs::read_to_string(&path).expect("vectors");
    let (mut lines_cases, mut width_cases) = (0, 0);
    for (n, line) in text.lines().enumerate() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        let int = |k: usize| -> i64 { t[k].parse().expect("integer") };
        match t[0] {
            "T" => {
                let count = int(1) as usize;
                let pts: Vec<Point> = (0..count).map(|i| Point::new(int(2 + 2 * i), int(3 + 2 * i))).collect();
                let mut k = 2 + 2 * count;
                assert_eq!(t[k], "|");
                k += 1;
                let want_count = int(k) as usize;
                k += 1;
                let got = ContinuitiousDistancer::to_lines(&pts);
                assert_eq!(got.len(), want_count, "line {n}: line count");
                for l in &got {
                    let want = (int(k), int(k + 1), int(k + 2), int(k + 3));
                    assert_eq!((l.a.x, l.a.y, l.b.x, l.b.y), want, "line {n}: line");
                    k += 4;
                }
                assert_eq!(k, t.len(), "line {n}: tokens left");
                lines_cases += 1;
            }
            "W" => {
                let count = int(1) as usize;
                let widths: Vec<i64> = (0..count).map(|i| int(2 + i)).collect();
                let idx = int(2 + count) as i32;
                let want = u64::from_str_radix(t[3 + count], 16).expect("double");
                assert_eq!(get_node_continuity_rang_limit(&widths, idx).to_bits(), want, "line {n}");
                assert_eq!(4 + count, t.len(), "line {n}: tokens left");
                width_cases += 1;
            }
            other => panic!("line {n}: unknown tag {other}"),
        }
    }
    assert_eq!((lines_cases, width_cases), (300, 600));
}
