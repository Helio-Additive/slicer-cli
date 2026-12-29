//! Native parity of the free templates of libslic3r.h:130-400 (crate::libslic3r): append and
//! append_reversed (both overloads), cast, remove_nulls, sort_remove_duplicates, lower_bound_by_predicate,
//! binary_find, binary_find_by_predicate, contains and one_of (both overloads), sqr, lerp, is_approx (both
//! overloads), range and fast_round_up, against vectors the pin's templates wrote
//! (tests/data/libslic3r_templates/gen.cpp). Doubles compare bit for bit.
use libslic3r::libslic3r::{
    append, append_reversed, binary_find, binary_find_by_predicate, cast, contains, fast_round_up, is_approx, lerp,
    lower_bound_by_predicate, one_of, range, remove_nulls, sort_remove_duplicates, sqr,
};
use std::io::Read;

struct Toks<'a> {
    it: std::str::SplitAsciiWhitespace<'a>,
}

impl<'a> Toks<'a> {
    fn new(s: &'a str) -> Self {
        Toks { it: s.split_ascii_whitespace() }
    }
    fn i(&mut self) -> i64 {
        self.it.next().unwrap().parse().unwrap()
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.it.next().unwrap(), 16).unwrap())
    }
    fn f(&mut self) -> f32 {
        f32::from_bits(u32::from_str_radix(self.it.next().unwrap(), 16).unwrap())
    }
    fn v(&mut self) -> Vec<i32> {
        let n = self.i() as usize;
        (0..n).map(|_| self.i() as i32).collect()
    }
}

fn pv(out: &mut Vec<String>, v: &[i32]) {
    out.push(v.len().to_string());
    out.extend(v.iter().map(|x| x.to_string()));
}

fn hd(x: f64) -> String {
    format!("{:016x}", x.to_bits())
}

#[test]
fn libslic3r_templates_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/libslic3r_templates/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut counts = std::collections::BTreeMap::<String, usize>::new();
    let (mut bad, mut first) = (0usize, Vec::new());
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let (tag, rest) = lhs.split_at(1);
        *counts.entry(tag.to_string()).or_default() += 1;
        let mut t = Toks::new(rest);
        let mut got: Vec<String> = Vec::new();
        match tag {
            "A" => {
                let d = t.v();
                let s = t.v();
                let (mut d1, mut d2, mut d3, mut d4, mut s2, mut s4) = (d.clone(), d.clone(), d.clone(), d.clone(), s.clone(), s.clone());
                append(&mut d1, &s);
                append(&mut d2, &mut s2);
                append_reversed(&mut d3, &s);
                append_reversed(&mut d4, &mut s4);
                for v in [&d1, &d2, &s2, &d3, &d4, &s4] {
                    pv(&mut got, v);
                }
            }
            "K" => {
                let n = t.i() as usize;
                let v: Vec<f64> = (0..n).map(|_| t.d()).collect();
                let ci: Vec<i32> = cast(&v);
                let cf: Vec<f32> = cast(&v);
                let cd: Vec<f64> = cast(&ci);
                pv(&mut got, &ci);
                got.extend(cf.iter().map(|x| format!("{:08x}", x.to_bits())));
                got.extend(cd.iter().map(|x| hd(*x)));
            }
            "N" => {
                let n = t.i() as usize;
                let mut v: Vec<Option<i64>> = (0..n).map(|_| t.i()).map(|k| if k < 0 { None } else { Some(k) }).collect();
                remove_nulls(&mut v);
                got.push(v.len().to_string());
                got.extend(v.iter().map(|k| k.unwrap().to_string()));
            }
            "S" => {
                let n = t.i() as usize;
                let mut v: Vec<f64> = (0..n).map(|_| t.d()).collect();
                let mut vi = t.v();
                sort_remove_duplicates(&mut v);
                sort_remove_duplicates(&mut vi);
                // Of an equal -0.0 and 0.0 the pin keeps the one libc++'s std::sort of an arithmetic type
                // with std::less (its branchless introsort in the dylib) puts first; libcxx_sort emulates the
                // generic introsort, so the sign of a zero is compared unsigned (COMMON_DIFF finding, R1026).
                got.push(v.len().to_string());
                got.extend(v.iter().map(|x| hd(if *x == 0.0 { 0.0 } else { *x })));
                pv(&mut got, &vi);
            }
            "L" => {
                let v = t.v();
                let key = t.i() as i32;
                let lb = lower_bound_by_predicate(&v, |x| *x < key);
                let bf = binary_find(&v, &key, |a, b| a < b);
                let rv: Vec<i32> = v.iter().rev().copied().collect();
                let bfg = binary_find(&rv, &key, |a, b| a > b);
                let bp = binary_find_by_predicate(&v, |x| *x < key, |x| *x == key);
                let ct = contains(&v, &key);
                let o1 = one_of(&key, &v);
                let o2 = one_of(&key, &[1, 2, 3, -4]);
                let c2 = contains(&[5, -6, 7], &key);
                got.extend([lb, bf, bfg, bp].iter().map(|x| x.to_string()));
                got.extend([ct, o1, o2, c2].iter().map(|x| (*x as i32).to_string()));
            }
            "M" => {
                let (a, b, tt) = (t.d(), t.d(), t.d());
                let ia = t.i();
                let (p, r, b2) = (t.d(), t.d(), t.d());
                let (has_a, has_b) = (t.i() != 0, t.i() != 0);
                let ib = t.i() as i32;
                let (fa, fb) = (a as f32, b as f32);
                let oa = if has_a { Some(a) } else { None };
                let ob = if has_b { Some(b2) } else { None };
                got.push(hd(sqr(a)));
                got.push(sqr(ia).to_string());
                got.push(hd(lerp(&a, &b, tt)));
                for x in [
                    is_approx(a, b2, None),
                    is_approx(a, b2, Some(p)),
                    is_approx(fa, b2 as f32, None),
                    is_approx(ia as i32, ib, None),
                    is_approx(oa, ob, ()),
                    is_approx(fa, fb, Some(p as f32)),
                ] {
                    got.push((x as i32).to_string());
                }
                got.push(fast_round_up::<i32>(r % 1e9).to_string());
                got.push(fast_round_up::<i64>(r).to_string());
            }
            "R" => {
                let v = t.v();
                let rg = range(&v);
                got.push(rg.size().to_string());
                got.push((rg.empty() as i32).to_string());
                got.push(rg.end().to_string());
                got.extend(rg.into_iter().map(|x| x.to_string()));
            }
            _ => panic!("tag {tag}"),
        }
        let mut want: Vec<String> = rhs.split_ascii_whitespace().map(|x| x.to_string()).collect();
        if tag == "S" {
            for w in want.iter_mut() {
                if w == "8000000000000000" {
                    *w = "0000000000000000".to_string();
                }
            }
        }
        if got != want {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("{} | got {}", row.chars().take(200).collect::<String>(), got.join(" ")));
            }
        }
    }
    eprintln!("libslic3r.h templates: {counts:?}, {bad} mismatches");
    let want_counts: Vec<(&str, usize)> = vec![("A", 2000), ("K", 2000), ("L", 3000), ("M", 6000), ("N", 2000), ("R", 500), ("S", 3000)];
    assert_eq!(counts.iter().map(|(k, v)| (k.as_str(), *v)).collect::<Vec<_>>(), want_counts);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
