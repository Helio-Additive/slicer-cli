//! qhull-min geom2_r.rs `qh_maxsimplex` (with `qh_detsimplex`, `qh_determinant`, `qh_gausselim`) against qhull 2020.2
//! as the engine links it (tests/data/maxsimplex/gen.cpp, libqhullstatic_r), as qh_initialvertices calls it (after
//! qh_maxmin, on an empty temporary simplex, joggle off): 2,000 full-dimensional point sets of dimension 2 to 4
//! (random, nearly flat, integer grids with duplicates, repeated points; 'Qs' sometimes): the simplex's points in
//! order equal.
use qhull_min::geom2_r::{qh_maxmin, qh_maxsimplex};
use qhull_min::libqhull_r::{QhT, REAL_MAX};
use qhull_min::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
use qhull_min::qset_r::{qh_settemp, qh_settempfree};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn maxsimplex_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/maxsimplex/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        assert_eq!(t[0], "X");
        let (dim, n): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
        let mut qh = QhT::qh_zero();
        qh.hull_dim = dim as i32;
        qh.NEARzero = vec![0.0; dim];
        qh.JOGGLEmax = REAL_MAX;
        qh.ALLpoints = t[3] == "1";
        qh_meminitbuffers(&mut qh.qhmem, 0, 8, 18, 0x10000, 0x20000);
        for sz in [48, 32, 72, 120] {
            qh_memsize(&mut qh.qhmem, sz);
        }
        let i = 16 + (dim as i32 - 1) * 8;
        qh_memsize(&mut qh.qhmem, i);
        qh_memsize(&mut qh.qhmem, dim as i32 * 8);
        qh_memsize(&mut qh.qhmem, i + 8);
        qh_memsetup(&mut qh.qhmem);
        let coords: Vec<f64> = (0..n * dim).map(|k| hd(t[4 + k])).collect();
        let maxpoints = qh_maxmin(&mut qh, &coords, 0, n, dim);
        let mut simplex = Some(qh_settemp(&mut qh.qhmem, dim as i32 + 1));
        qh_maxsimplex(&mut qh, &coords, dim, Some(&maxpoints), 0, n, &mut simplex).expect("no restart");
        let got: String = simplex.as_ref().unwrap().elements().iter().map(|p| format!(" {}", p - 1)).collect();
        qh_settempfree(&mut qh.qhmem, &mut simplex);
        let mut maxpoints = Some(maxpoints);
        qh_settempfree(&mut qh.qhmem, &mut maxpoints);
        cases += 1;
        if got != rhs {
            bad += 1;
            first.get_or_insert(format!("line {}: got{got} want{rhs}", ln + 1));
        }
    }
    eprintln!("maxsimplex: {cases} point sets, {bad} differ");
    assert_eq!(cases, 2000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
