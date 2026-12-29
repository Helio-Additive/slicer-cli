//! CGAL 5.4's Epick predicates and `CGAL::spatial_sort` against this crate's ports, on the vectors
//! `tests/data/kernel/gen.cpp` printed with the real library (doubles as IEEE-754 bits in hex).

use std::io::Read;

use cgal_min::exact_predicates_inexact_constructions_kernel::{orientation_2, orientation_3, side_of_oriented_circle_2, Point_2};
use cgal_min::spatial_sort::spatial_sort;

fn vectors() -> String {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/kernel/vectors.txt.gz");
    let f = std::fs::File::open(path).expect("vectors.txt.gz");
    let mut s = String::new();
    flate2::read::GzDecoder::new(f).read_to_string(&mut s).expect("gunzip");
    s
}

fn d(tok: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(tok, 16).expect("hex bits"))
}

#[test]
fn epick_predicates_native_parity() {
    let s = vectors();
    let (mut n_o2, mut n_ic, mut n_o3) = (0usize, 0usize, 0usize);
    let mut zeros = [0usize; 3];
    for line in s.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        match t[0] {
            "o2" => {
                let p = Point_2::new(d(t[1]), d(t[2]));
                let q = Point_2::new(d(t[3]), d(t[4]));
                let r = Point_2::new(d(t[5]), d(t[6]));
                let want: i32 = t[7].parse().unwrap();
                assert_eq!(orientation_2(&p, &q, &r).as_i32(), want, "orientation_2 {line}");
                n_o2 += 1;
                zeros[0] += (want == 0) as usize;
            }
            "ic" => {
                let p = Point_2::new(d(t[1]), d(t[2]));
                let q = Point_2::new(d(t[3]), d(t[4]));
                let r = Point_2::new(d(t[5]), d(t[6]));
                let u = Point_2::new(d(t[7]), d(t[8]));
                let want: i32 = t[9].parse().unwrap();
                assert_eq!(side_of_oriented_circle_2(&p, &q, &r, &u).as_i32(), want, "side_of_oriented_circle_2 {line}");
                n_ic += 1;
                zeros[1] += (want == 0) as usize;
            }
            "o3" => {
                let pt = |i: usize| [d(t[1 + 3 * i]), d(t[2 + 3 * i]), d(t[3 + 3 * i])];
                let want: i32 = t[13].parse().unwrap();
                assert_eq!(orientation_3(&pt(0), &pt(1), &pt(2), &pt(3)).as_i32(), want, "orientation_3 {line}");
                n_o3 += 1;
                zeros[2] += (want == 0) as usize;
            }
            _ => {}
        }
    }
    eprintln!("orientation_2 {n_o2} (zero {}), side_of_oriented_circle_2 {n_ic} (zero {}), orientation_3 {n_o3} (zero {})", zeros[0], zeros[1], zeros[2]);
    assert!(n_o2 > 10_000 && n_ic > 4_000 && n_o3 > 3_000);
    assert!(zeros.iter().all(|&z| z > 500), "the vectors must hold many degenerate cases");
}

#[test]
fn spatial_sort_native_parity() {
    let s = vectors();
    let mut lines = s.lines().filter(|l| l.starts_with("ss") || l.starts_with("sr"));
    let mut cases = 0usize;
    while let Some(ss) = lines.next() {
        let sr = lines.next().expect("sr line");
        let t: Vec<&str> = ss.split(' ').collect();
        let n: usize = t[1].parse().unwrap();
        let mut pts: Vec<(Point_2, usize)> = (0..n).map(|i| (Point_2::new(d(t[2 + 2 * i]), d(t[3 + 2 * i])), i)).collect();
        spatial_sort(&mut pts, |p: &(Point_2, usize)| p.0);
        let got: Vec<usize> = pts.iter().map(|p| p.1).collect();
        let want: Vec<usize> = sr.split(' ').skip(1).filter(|x| !x.is_empty()).map(|x| x.parse().unwrap()).collect();
        assert_eq!(got, want, "spatial_sort of {n} points");
        cases += 1;
    }
    eprintln!("spatial_sort {cases} cases");
    assert_eq!(cases, 200);
}
