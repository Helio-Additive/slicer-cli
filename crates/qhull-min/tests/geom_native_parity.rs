//! qhull-min geom2_r.rs `qh_determinant` and geom_r.rs `qh_gausselim` (with libqhull_r.rs `qh_joggle_restart`)
//! against qhull 2020.2 as the engine links it (tests/data/geom/gen.cpp, libqhullstatic_r): 1,500 determinants of
//! dimension 2 to 6 and 1,500 eliminations of dim x dim or dim x (dim + 1) matrices (zero and repeated columns, tiny
//! entries, random NEARzero thresholds; one in four with joggle set and restarts allowed): the determinant and
//! nearzero, or the rows after elimination (values and order), sign and nearzero, or the restart, bit for bit; and
//! geom_r.rs `qh_normalize2` (3,000 normals of dimension 2 to 6: zero, tiny, ordinary; random MINdenom and
//! MINdenom_1), geom2_r.rs `qh_divzero` (2,000) and `qh_maxabsval` (1,000).
use qhull_min::geom2_r::{qh_determinant, qh_divzero, qh_maxabsval};
use qhull_min::geom_r::{qh_gausselim, qh_normalize2};
use qhull_min::libqhull_r::{QhT, REAL_MAX};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn geom_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/geom/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut qh = QhT::qh_zero();
    let (mut nd, mut ng, mut nn, mut restarts, mut bad) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let want: Vec<&str> = rhs.split_ascii_whitespace().collect();
        if t[0] == "D" {
            let dim: usize = t[1].parse().unwrap();
            qh.NEARzero = (0..dim).map(|k| hd(t[2 + k])).collect();
            qh.JOGGLEmax = REAL_MAX;
            qh.ALLOWrestart = false;
            let mut m: Vec<Vec<f64>> = (0..dim).map(|i| (0..dim).map(|j| hd(t[2 + dim + i * dim + j])).collect()).collect();
            let mut rows: Vec<&mut [f64]> = m.iter_mut().map(|r| r.as_mut_slice()).collect();
            let mut nz = false;
            let det = qh_determinant(&qh, &mut rows, dim, &mut nz).expect("no restart");
            let got = format!("{:016x} {}", det.to_bits(), nz as i32);
            nd += 1;
            if got != want.join(" ") {
                bad += 1;
                first.get_or_insert(format!("line {}: got {got} want {}", ln + 1, want.join(" ")));
            }
        } else if t[0] == "N" {
            let dim: usize = t[1].parse().unwrap();
            let top = t[2] == "1";
            let hasmin = t[3] == "1";
            let minnorm = hd(t[4]);
            qh.MINdenom = hd(t[5]);
            qh.MINdenom_1 = hd(t[6]);
            let mut nv: Vec<f64> = (0..dim).map(|k| hd(t[7 + k])).collect();
            let mut ismin = false;
            qh_normalize2(&qh, &mut nv, dim, top, if hasmin { Some(minnorm) } else { None }, &mut ismin);
            let mut got: String = nv.iter().map(|x| format!("{:016x} ", x.to_bits())).collect();
            got += &format!("{}", if hasmin { ismin as i32 } else { 7 });
            nn += 1;
            if got != want.join(" ") {
                bad += 1;
                first.get_or_insert(format!("line {}: got {got} want {}", ln + 1, want.join(" ")));
            }
        } else if t[0] == "Z" {
            let mut zd = false;
            let r = qh_divzero(hd(t[1]), hd(t[2]), hd(t[3]), &mut zd);
            let got = format!("{:016x} {}", r.to_bits(), zd as i32);
            nn += 1;
            if got != want.join(" ") {
                bad += 1;
                first.get_or_insert(format!("line {}: got {got} want {}", ln + 1, want.join(" ")));
            }
        } else if t[0] == "X" {
            let dim: usize = t[1].parse().unwrap();
            let nv: Vec<f64> = (0..dim).map(|k| hd(t[2 + k])).collect();
            let got = format!("{}", qh_maxabsval(&nv, dim).map_or(-1, |k| k as i64));
            nn += 1;
            if got != want.join(" ") {
                bad += 1;
                first.get_or_insert(format!("line {}: got {got} want {}", ln + 1, want.join(" ")));
            }
        } else {
            assert_eq!(t[0], "G");
            let (dim, numcol): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
            qh.NEARzero = (0..dim).map(|k| hd(t[3 + k])).collect();
            let base = 3 + dim;
            let mut m: Vec<Vec<f64>> = (0..dim).map(|i| (0..numcol).map(|j| hd(t[base + i * numcol + j])).collect()).collect();
            let mut sign = t[base + dim * numcol] == "1";
            let restart = t[base + dim * numcol + 1] == "1";
            qh.JOGGLEmax = if restart { 1.0 } else { REAL_MAX };
            qh.ALLOWrestart = restart;
            qh.PREmerge = false;
            qh.MERGEexact = false;
            let ptrs: Vec<*const f64> = m.iter().map(|r| r.as_ptr()).collect();
            let mut rows: Vec<&mut [f64]> = m.iter_mut().map(|r| r.as_mut_slice()).collect();
            let mut nz = false;
            let r = qh_gausselim(&qh, &mut rows, dim, numcol, &mut sign, &mut nz);
            let got = match r {
                Err(_) => {
                    restarts += 1;
                    "R".to_string()
                }
                Ok(()) => {
                    let mut s = String::new();
                    for row in rows.iter() {
                        let orig = ptrs.iter().position(|&p| std::ptr::eq(p, row.as_ptr())).unwrap();
                        s += &format!("{orig}");
                        for x in row.iter() {
                            s += &format!(" {:016x}", x.to_bits());
                        }
                        s += " ";
                    }
                    s + &format!("{} {}", sign as i32, nz as i32)
                }
            };
            ng += 1;
            if got != want.join(" ") {
                bad += 1;
                first.get_or_insert(format!("line {}: got {got} want {}", ln + 1, want.join(" ")));
            }
        }
    }
    eprintln!("geom: {nd} determinants, {ng} eliminations ({restarts} restarts), {nn} normalize2 / divzero / maxabsval cases, {bad} differ");
    assert_eq!((nd, ng, nn), (1500, 1500, 6000));
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
