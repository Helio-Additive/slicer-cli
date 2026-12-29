//! qhull-min geom2_r.rs `qh_maxmin` and `qh_distround` against qhull 2020.2 as the engine links it
//! (tests/data/maxmin/gen.cpp, libqhullstatic_r): 1,500 point sets (1 to 40 points of dimension 2 to 4 with ties;
//! 'QGn', 'Qbb', 'C-0', 'Rn' sometimes): the temporary set of min / max points (maxsize, order), qh.max_outside,
//! MAXabs_coord, MAXwidth, MAXsumcoord, min_vertex, WAScoplanar, ZEROall_ok, MINlastcoord, MAXlastcoord, NEARzero
//! and qh_distround of the result, bit for bit.
use qhull_min::geom2_r::{qh_distround, qh_maxmin};
use qhull_min::libqhull_r::QhT;
use qhull_min::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
use qhull_min::qset_r::qh_settempfree;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn maxmin_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/maxmin/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        assert_eq!(t[0], "M");
        let (dim, n): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
        let good: i64 = t[3].parse().unwrap();
        let mut qh = QhT::qh_zero();
        qh.hull_dim = dim as i32;
        qh.NEARzero = vec![0.0; dim];
        qh_meminitbuffers(&mut qh.qhmem, 0, 8, 18, 0x10000, 0x20000);
        for sz in [48, 32, 72, 120] {
            qh_memsize(&mut qh.qhmem, sz);
        }
        let i = 16 + (dim as i32 - 1) * 8;
        qh_memsize(&mut qh.qhmem, i);
        qh_memsize(&mut qh.qhmem, dim as i32 * 8);
        qh_memsize(&mut qh.qhmem, i + 8);
        qh_memsetup(&mut qh.qhmem);
        qh.GOODpointp = if good >= 0 { Some(good as usize * dim) } else { None };
        qh.SCALElast = t[4] == "1";
        qh.ZEROcentrum = t[5] == "1";
        qh.RANDOMdist = t[6] == "1";
        qh.RANDOMfactor = hd(t[7]);
        qh.MAXabs_coord = hd(t[8]);
        let coords: Vec<f64> = (0..n * dim).map(|k| hd(t[9 + k])).collect();
        let set = qh_maxmin(&mut qh, &coords, 0, n, dim);
        let mut got = format!(" {}", set.maxsize);
        for e in set.elements() {
            got += &format!(" {}", e - 1);
        }
        got += " |";
        for v in [qh.max_outside, qh.MAXabs_coord, qh.MAXwidth, qh.MAXsumcoord, qh.min_vertex] {
            got += &format!(" {:016x}", v.to_bits());
        }
        got += &format!(" {} {}", qh.WAScoplanar as i32, qh.ZEROall_ok as i32);
        for v in [qh.MINlastcoord, qh.MAXlastcoord] {
            got += &format!(" {:016x}", v.to_bits());
        }
        for v in &qh.NEARzero[..dim] {
            got += &format!(" {:016x}", v.to_bits());
        }
        got += &format!(" | {:016x}", qh_distround(&qh, dim as i32, qh.MAXabs_coord, qh.MAXsumcoord).to_bits());
        let mut set = Some(set);
        qh_settempfree(&mut qh.qhmem, &mut set);
        cases += 1;
        if got != rhs {
            bad += 1;
            first.get_or_insert(format!("line {}: got {got} want {rhs}", ln + 1));
        }
    }
    eprintln!("maxmin: {cases} point sets, {bad} differ");
    assert_eq!(cases, 1500);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
