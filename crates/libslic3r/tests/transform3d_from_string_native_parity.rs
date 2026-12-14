//! R1033: `Geometry::transform3d_from_string` (Geometry.cpp 692-717) and the C library's `atof` it calls,
//! against the pin. The vectors are the output of `tests/data/transform3d_from_string/gen.cpp` linked against
//! the pinned engine (macOS libc): per line the input's bytes in hexadecimal (`-` for none) and the bits of the
//! doubles, `A` for `atof(token)` and `T` for the 16 entries of the matrix in row order.
use libslic3r::geometry::geometry::{c_atof, transform3d_from_string};

fn unhex(s: &str) -> String {
    if s == "-" {
        return String::new();
    }
    let bytes: Vec<u8> = (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect();
    String::from_utf8(bytes).unwrap()
}

#[test]
fn transform3d_from_string_and_atof_match_the_pin() {
    let text = include_str!("data/transform3d_from_string/vectors.txt");
    let (mut rows, mut bad) = (0usize, Vec::new());
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let mut lhs = lhs.splitn(2, ' ');
        let kind = lhs.next().unwrap();
        let input = unhex(lhs.next().unwrap());
        let want: Vec<u64> = rhs.split_whitespace().map(|w| u64::from_str_radix(w, 16).unwrap()).collect();
        let got: Vec<u64> = match kind {
            "A" => vec![c_atof(&input).to_bits()],
            "T" => {
                let t = transform3d_from_string(&input);
                (0..4).flat_map(|r| (0..4).map(move |c| (r, c))).map(|(r, c)| t[(r, c)].to_bits()).collect()
            }
            other => panic!("unknown row kind {other}"),
        };
        rows += 1;
        if got != want {
            bad.push(format!("{kind} {input:?}: got {got:x?} want {want:x?}"));
        }
    }
    assert!(rows >= 90, "{rows} rows");
    assert!(bad.is_empty(), "{} of {rows} rows differ:\n{}", bad.len(), bad.join("\n"));
}
