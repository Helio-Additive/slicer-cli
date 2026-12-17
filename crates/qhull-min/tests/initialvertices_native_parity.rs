//! qhull-min poly2_r.rs `qh_initialvertices` (with `qh_point`, random_r.rs `qh_rand`, geom2_r.rs `qh_maxsimplex`)
//! against qhull 2020.2 as the engine links it (tests/data/initialvertices/gen.cpp, libqhullstatic_r): 800
//! full-dimensional point sets of dimension 2, 3, 4 and 8 (the qh_INITIALmax branch), the default branch, 'Qs' and 'Qr'
//! (from a random qh.last_random), after qh_maxmin: the vertices (ids, points, in order), maxpoints after the call,
//! qh.last_random and the temporary stack's size equal.
use qhull_min::geom2_r::qh_maxmin;
use qhull_min::libqhull_r::{QhT, REAL_MAX};
use qhull_min::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
use qhull_min::poly2_r::{qh_initialvertices, qh_newvertex};
use qhull_min::qset_r::{qh_setsize, qh_settempfree};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn initialvertices_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/initialvertices/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        assert_eq!(t[0], "V");
        let (dim, n): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
        let mut qh = QhT::qh_zero();
        qh.hull_dim = dim as i32;
        qh.NEARzero = vec![0.0; dim];
        qh.JOGGLEmax = REAL_MAX;
        qh.ALLpoints = t[3] == "1";
        qh.RANDOMoutside = t[4] == "1";
        qh.last_random = t[5].parse().unwrap();
        qh.num_points = n as i32;
        qh.first_point = 0;
        qh_meminitbuffers(&mut qh.qhmem, 0, 8, 18, 0x10000, 0x20000);
        for sz in [48, 32, 72, 120] {
            qh_memsize(&mut qh.qhmem, sz);
        }
        let i = 16 + (dim as i32 - 1) * 8;
        qh_memsize(&mut qh.qhmem, i);
        qh_memsize(&mut qh.qhmem, dim as i32 * 8);
        qh_memsize(&mut qh.qhmem, i + 8);
        qh_memsetup(&mut qh.qhmem);
        qh.vertex_id = 0;
        qh_newvertex(&mut qh, None);
        let coords: Vec<f64> = (0..n * dim).map(|k| hd(t[6 + k])).collect();
        let mut maxpoints = qh_maxmin(&mut qh, &coords, 0, n, dim);
        let vertices = qh_initialvertices(&mut qh, &coords, dim, &mut maxpoints, 0, n).expect("no restart");
        let mut got = String::new();
        for v in vertices.elements() {
            got += &format!(" {} {}", qh.vertices[v].id, qh.vertices[v].point.unwrap());
        }
        got += " |";
        for k in 0..qh_setsize(Some(&maxpoints)) as usize {
            let p = maxpoints.e[k];
            got += &if p == 0 { " -".to_string() } else { format!(" {}", p - 1) };
        }
        got += &format!(" | {} {}", qh.last_random, qh_setsize(qh.qhmem.tempstack.as_ref()));
        let mut vertices = Some(vertices);
        qh_settempfree(&mut qh.qhmem, &mut vertices);
        let mut maxpoints = Some(maxpoints);
        qh_settempfree(&mut qh.qhmem, &mut maxpoints);
        cases += 1;
        if got != rhs {
            bad += 1;
            first.get_or_insert(format!("line {}: got{got} want{rhs}", ln + 1));
        }
    }
    eprintln!("initialvertices: {cases} point sets, {bad} differ");
    assert_eq!(cases, 800);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
