//! PrintObject.cpp's `is_significant_contact_piece` (698-707: a positive erode_r, the piece eroded by it survives and
//! its box exceeds `zero_gap_length_thresh`, scale_(2), on one axis) and `filter_significant_contact_pieces`
//! (709-716: the pieces that are) against the C++ at the pin, on quadrilaterals of 0.02 to 12 mm, thin ones and ones
//! with a hole, and erode radii that are negative, zero or up to about 1.5 mm.
//!
//! `tests/data/zero_gap_contact_pieces/vectors.txt.gz` is the output of `gen.cpp` beside it; the header of gen.cpp
//! describes the lines.

use libslic3r::geometry::{ExPolygon, Point, Polygon};
use libslic3r::print_object::faithful::{filter_significant_contact_pieces, is_significant_contact_piece};
use std::io::Read;

fn read_points(t: &[&str], k: &mut usize) -> Vec<Point> {
    let count: usize = t[*k].parse().expect("count");
    let pts = (0..count)
        .map(|i| Point::new(t[*k + 1 + 2 * i].parse().expect("x"), t[*k + 2 + 2 * i].parse().expect("y")))
        .collect();
    *k += 1 + 2 * count;
    pts
}

#[test]
fn zero_gap_contact_pieces_native_parity() {
    let path = format!("{}/tests/data/zero_gap_contact_pieces/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(&path).expect("vectors")).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut significant) = (0, 0);
    for (n, line) in text.lines().enumerate() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        let erode_r = f32::from_bits(u32::from_str_radix(t[0], 16).expect("float"));
        let count: usize = t[1].parse().expect("count");
        let mut k = 2;
        let mut pieces: Vec<ExPolygon> = Vec::with_capacity(count);
        for _ in 0..count {
            let contour = Polygon::from_points(read_points(&t, &mut k));
            let holes: usize = t[k].parse().expect("holes");
            k += 1;
            let holes = (0..holes).map(|_| Polygon::from_points(read_points(&t, &mut k))).collect();
            pieces.push(ExPolygon::with_holes(contour, holes));
        }
        assert_eq!(t[k], "|", "line {n}");
        k += 1;
        for (i, piece) in pieces.iter().enumerate() {
            let want = t[k] == "1";
            assert_eq!(is_significant_contact_piece(piece, erode_r), want, "line {n}: piece {i}");
            significant += want as usize;
            k += 1;
        }
        let kept_count: usize = t[k].parse().expect("kept");
        k += 1;
        let want_kept: Vec<ExPolygon> = (0..kept_count).map(|i| pieces[t[k + i].parse::<usize>().expect("index")].clone()).collect();
        k += kept_count;
        let kept = filter_significant_contact_pieces(pieces, erode_r);
        assert_eq!(kept, want_kept, "line {n}: kept pieces");
        assert_eq!(k, t.len(), "line {n}: tokens left");
        cases += 1;
    }
    assert_eq!(cases, 1500);
    assert!(significant > 100, "too few significant pieces: {significant}");
}
