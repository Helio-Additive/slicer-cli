//! qhull-min geom_r.rs `qh_sethyperplane_det`, `qh_sethyperplane_gauss` and `qh_backnormal` against qhull 2020.2 as
//! the engine links it (tests/data/hyperplane/gen.cpp, libqhullstatic_r): 1,500 hyperplanes by determinants
//! (dimension 2 to 4, point0 any of the points, nearly coincident points, round-off thresholds from 1e-13 to 1e-3) and
//! 1,500 by Gaussian elimination (dimension 2 to 6, zero and dependent columns, one in six with joggle and restarts):
//! the normal, offset and nearzero (and the rows after elimination, or the restart), bit for bit.
//! R1051 (the opt-level audit): as many again that are zero-rich (points on an integer or half-integer lattice, one
//! or two coordinates constant over all points, signed zeros), so that exact zeros reach every negated fused
//! multiply-add; the test must pass at the profile's opt-level 3 and at opt-level 0.
use qhull_min::geom_r::{qh_sethyperplane_det, qh_sethyperplane_gauss};
use qhull_min::libqhull_r::{QhT, REAL_MAX};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn bd(v: f64) -> String {
    format!(" {:016x}", v.to_bits())
}

#[test]
fn hyperplane_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/hyperplane/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut nh, mut ng, mut restarts, mut bad) = (0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let mut qh = QhT::qh_zero();
        qh.JOGGLEmax = REAL_MAX;
        let dim: usize = t[1].parse().unwrap();
        qh.hull_dim = dim as i32;
        let got;
        if t[0] == "H" {
            let r0: usize = t[2].parse().unwrap();
            let top = t[3] == "1";
            qh.DISTround = hd(t[4]);
            qh.MINdenom = hd(t[5]);
            qh.MINdenom_1 = hd(t[6]);
            let coords: Vec<f64> = (0..dim * dim).map(|k| hd(t[7 + k])).collect();
            let rows: Vec<&[f64]> = coords.chunks(dim).collect();
            let mut normal = vec![0.0; dim];
            let (mut offset, mut nz) = (0.0, false);
            qh_sethyperplane_det(&qh, dim, &rows, rows[r0], top, &mut normal, &mut offset, &mut nz);
            got = normal.iter().map(|v| bd(*v)).collect::<String>() + &bd(offset) + &format!(" {}", nz as i32);
            nh += 1;
        } else {
            assert_eq!(t[0], "G");
            let top = t[2] == "1";
            let restart = t[3] == "1";
            qh.JOGGLEmax = if restart { 1.0 } else { REAL_MAX };
            qh.ALLOWrestart = restart;
            let mut at = 4;
            qh.NEARzero = (0..dim).map(|k| hd(t[at + k])).collect();
            at += dim;
            qh.MINdenom = hd(t[at]);
            qh.MINdenom_1 = hd(t[at + 1]);
            qh.MINdenom_1_2 = hd(t[at + 2]);
            qh.MINdenom_2 = hd(t[at + 3]);
            at += 4;
            let p0: Vec<f64> = (0..dim).map(|k| hd(t[at + k])).collect();
            at += dim;
            let mut m: Vec<Vec<f64>> = (0..dim - 1).map(|i| (0..dim).map(|k| hd(t[at + i * dim + k])).collect()).collect();
            let ptrs: Vec<*const f64> = m.iter().map(|r| r.as_ptr()).collect();
            let mut rows: Vec<&mut [f64]> = m.iter_mut().map(|r| r.as_mut_slice()).collect();
            let mut normal = vec![0.0; dim];
            let (mut offset, mut nz) = (0.0, false);
            got = match qh_sethyperplane_gauss(&qh, dim, &mut rows, &p0, top, &mut normal, &mut offset, &mut nz) {
                Err(_) => {
                    restarts += 1;
                    " R".to_string()
                }
                Ok(()) => {
                    let mut s = String::new();
                    for r in rows.iter() {
                        let orig = ptrs.iter().position(|&p| std::ptr::eq(p, r.as_ptr())).unwrap();
                        s += &format!(" {orig}");
                        for v in r.iter() {
                            s += &bd(*v);
                        }
                    }
                    s += " |";
                    s + &normal.iter().map(|v| bd(*v)).collect::<String>() + &bd(offset) + &format!(" {}", nz as i32)
                }
            };
            ng += 1;
        }
        if got != rhs {
            bad += 1;
            first.get_or_insert(format!("line {}: got{got} want{rhs}", ln + 1));
        }
    }
    eprintln!("hyperplane: {nh} by determinants, {ng} by elimination ({restarts} restarts), {bad} differ");
    assert_eq!((nh, ng), (3000, 3000));
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
