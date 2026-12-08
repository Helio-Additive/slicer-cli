//! qhull-min qset_r.rs and mem_r.rs (the size table) against qhull 2020.2 as the engine links it
//! (tests/data/qset/gen.cpp, libqhullstatic_r): 400 cases, each a memory size table of 1 to 8 random sizes and 20
//! to 99 random operations on three set variables (qh_setappend, qh_setaddnth, qh_setaddsorted, qh_setappend2ndlast,
//! qh_setdel, qh_setdellast, qh_setdelnth, qh_setdelnthsorted, qh_setdelsorted, qh_setin, qh_setindex, qh_setlast,
//! qh_setsize, qh_setequal, qh_setappend_set, qh_setcopy, qh_setreplace, qh_settruncate, qh_setunique, qh_setzero,
//! qh_setnew, qh_setfree, qh_setequal_except, qh_setequal_skip, qh_setcompact, qh_setnew_delnthsorted, and the
//! temporary stack across qh_setlarger): after every operation the result and each
//! set's maxsize, size slot and elements up to the NULL terminator equal.
use qhull_min::mem_r::{qh_meminit, qh_meminitbuffers, qh_memsetup, qh_memsize, QhMemT};
use qhull_min::qset_r::*;
use std::io::Read;

fn pset(s: &Option<SetT>) -> String {
    match s {
        None => " | -".to_string(),
        Some(s) => {
            let slot = s.e[s.maxsize as usize] as i32;
            let size = if slot != 0 { slot - 1 } else { s.maxsize };
            let mut out = format!(" | {} {}", s.maxsize, slot);
            for k in 0..size as usize {
                out += &format!(" {}", s.e[k]);
            }
            if size < s.maxsize {
                out += &format!(" {}", s.e[size as usize]);
            }
            out
        }
    }
}

fn size_of(s: &Option<SetT>) -> i32 {
    qh_setsize(s.as_ref())
}

#[test]
fn qset_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/qset/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut qh: QhMemT = qh_meminit();
    let mut v: [Option<SetT>; 3] = [None, None, None];
    let (mut cases, mut ops, mut bad) = (0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        if let Some(rest) = row.strip_prefix("M ") {
            let t: Vec<i32> = rest.split_ascii_whitespace().map(|x| x.parse().unwrap()).collect();
            qh = qh_meminit();
            qh_meminitbuffers(&mut qh, 0, 8, 18, 0x10000, 0x20000);
            for &sz in &t[1..] {
                qh_memsize(&mut qh, sz);
            }
            qh_memsetup(&mut qh);
            v = [None, None, None];
            cases += 1;
            continue;
        }
        let (lhs, rhs) = row.split_once(" = ").expect("=");
        let a: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let n = |k: usize| -> i64 { a[k].parse().unwrap() };
        let mut res: i64 = 0;
        match a[0] {
            "skip" => {}
            "append" => qh_setappend(&mut qh, &mut v[n(1) as usize], n(2) as usize),
            "addnth" => qh_setaddnth(&mut qh, &mut v[n(1) as usize], n(2) as i32, n(3) as usize),
            "addsorted" => qh_setaddsorted(&mut qh, &mut v[2], n(1) as usize),
            "append2ndlast" => qh_setappend2ndlast(&mut qh, &mut v[n(1) as usize], n(2) as usize),
            "del" => res = qh_setdel(v[n(1) as usize].as_mut(), n(2) as usize) as i64,
            "dellast" => res = qh_setdellast(v[n(1) as usize].as_mut()) as i64,
            "delnth" => res = qh_setdelnth(v[n(1) as usize].as_mut().unwrap(), n(2) as i32) as i64,
            "delnthsorted" => res = qh_setdelnthsorted(v[2].as_mut().unwrap(), n(1) as i32) as i64,
            "delsorted" => res = qh_setdelsorted(v[2].as_mut(), n(1) as usize) as i64,
            "in" => res = qh_setin(v[n(1) as usize].as_ref(), n(2) as usize) as i64,
            "index" => res = qh_setindex(v[n(1) as usize].as_ref(), n(2) as usize) as i64,
            "last" => res = qh_setlast(v[n(1) as usize].as_ref()) as i64,
            "size" => res = size_of(&v[n(1) as usize]) as i64,
            "equal" => res = qh_setequal(v[n(1) as usize].as_ref(), v[n(2) as usize].as_ref()) as i64,
            "appendset" => {
                let (x, y) = (n(1) as usize, n(2) as usize);
                let ys = v[y].clone();
                qh_setappend_set(&mut qh, &mut v[x], ys.as_ref());
            }
            "copy" => {
                let (x, y, extra) = (n(1) as usize, n(2) as usize, n(3) as i32);
                let ns = qh_setcopy(&mut qh, v[y].as_ref().unwrap(), extra);
                qh_setfree(&mut qh, &mut v[x]);
                v[x] = Some(ns);
            }
            "replace" => qh_setreplace(v[n(1) as usize].as_mut().unwrap(), n(2) as usize, n(3) as usize),
            "truncate" => qh_settruncate(v[n(1) as usize].as_mut().unwrap(), n(2) as i32),
            "unique" => res = qh_setunique(&mut qh, &mut v[n(1) as usize], n(2) as usize) as i64,
            "zero" => qh_setzero(v[n(1) as usize].as_mut().unwrap(), n(2) as i32, n(3) as i32),
            "new" => {
                let x = n(1) as usize;
                qh_setfree(&mut qh, &mut v[x]);
                v[x] = Some(qh_setnew(&mut qh, n(2) as i32));
            }
            "free" => qh_setfree(&mut qh, &mut v[n(1) as usize]),
            "temp" => {
                let (k, m, x) = (n(1) as i32, n(2) as usize, n(3) as usize);
                let mut t = Some(qh_settemp(&mut qh, k));
                for i in 0..m {
                    qh_setappend(&mut qh, &mut t, n(4 + i) as usize);
                }
                let pushed = v[x].is_some();
                if pushed {
                    qh_settemppush(&mut qh, v[x].as_ref());
                }
                let mut ok = true;
                if pushed {
                    ok &= qh_settemppop(&mut qh) == v[x].as_ref().unwrap().id;
                }
                let mut t2 = Some(qh_settemp(&mut qh, 1));
                qh_setappend(&mut qh, &mut t2, 7);
                qh_setappend(&mut qh, &mut t2, 9);
                qh_settempfree(&mut qh, &mut t2);
                ok &= t2.is_none();
                ok &= qh_settemppop(&mut qh) == t.as_ref().unwrap().id;
                ok &= qh_setsize(qh.tempstack.as_ref()) == 0;
                ok &= qh_setsize(t.as_ref()) == m as i32;
                qh_setfree(&mut qh, &mut t);
                res = ok as i64;
            }
            "equalexcept" => {
                res = qh_setequal_except(v[n(1) as usize].as_ref().unwrap(), n(2) as usize, v[n(3) as usize].as_ref().unwrap(), n(4) as usize) as i64
            }
            "equalskip" => {
                res = qh_setequal_skip(v[n(1) as usize].as_ref().unwrap(), n(2) as i32, v[n(3) as usize].as_ref().unwrap(), n(4) as i32) as i64
            }
            "compact" => qh_setcompact(v[n(1) as usize].as_mut()),
            "newdelnthsorted" => {
                let (x, z) = (n(1) as usize, n(2) as usize);
                let mut ns = qh_setnew_delnthsorted(&mut qh, v[z].as_ref().unwrap(), n(3) as i32, n(4) as i32, n(5) as i32);
                for i in 0..n(5) as usize {
                    ns.e[i] = 31 + i; // the caller fills the prepended slots
                }
                qh_setfree(&mut qh, &mut v[x]);
                v[x] = Some(ns);
            }
            other => panic!("line {}: unknown op {other}", ln + 1),
        }
        let got = format!("{res}{}{}{}", pset(&v[0]), pset(&v[1]), pset(&v[2]));
        ops += 1;
        if got != rhs {
            bad += 1;
            if first.is_none() {
                eprintln!("first difference: line {} ({lhs}): got {got} want {rhs}", ln + 1);
            }
            first.get_or_insert(format!("line {} ({lhs}): got {got} want {rhs}", ln + 1));
        }
    }
    eprintln!("qset: {cases} cases, {ops} operations, {bad} differ");
    assert_eq!(cases, 400);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
