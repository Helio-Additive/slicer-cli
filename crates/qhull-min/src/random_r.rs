//! random_r.c (qhull 2020.2): qhull's own random numbers (`qh_RANDOMtype` 5: `qh_RANDOMint` is `qh_rand(qh)`), the
//! Park & Miller minimal standard generator.
use crate::libqhull_r::QhT;

const QH_RAND_A: i32 = 16807;
const QH_RAND_M: i32 = 2147483647;
const QH_RAND_Q: i32 = 127773; // m div a
const QH_RAND_R: i32 = 2836; // m mod a

/// `qh_RANDOMmax` for `qh_RANDOMtype` 5 (user_r.h 313).
pub const QH_RANDOMMAX: f64 = 2147483646.0;

/// `qh_rand(qh)` (random_r.c 150-165): the next random number from qh.last_random.
pub fn qh_rand(qh: &mut QhT) -> i32 {
    let mut seed = qh.last_random;
    let hi = seed / QH_RAND_Q; // seed div q
    let lo = seed % QH_RAND_Q; // seed mod q
    let test = QH_RAND_A.wrapping_mul(lo).wrapping_sub(QH_RAND_R.wrapping_mul(hi));
    if test > 0 {
        seed = test;
    } else {
        seed = test.wrapping_add(QH_RAND_M);
    }
    qh.last_random = seed;
    seed
}

/// `qh_srand(qh, seed)` (random_r.c 167-174).
pub fn qh_srand(qh: &mut QhT, seed: i32) {
    if seed < 1 {
        qh.last_random = 1;
    } else if seed >= QH_RAND_M {
        qh.last_random = QH_RAND_M - 1;
    } else {
        qh.last_random = seed;
    }
}

/// `qh_randomfactor(qh, scale, offset)` (random_r.c 186-191): `qh_RANDOMint * scale + offset`, fused.
pub fn qh_randomfactor(qh: &mut QhT, scale: f64, offset: f64) -> f64 {
    let randr = qh_rand(qh) as f64;
    randr.mul_add(scale, offset)
}

/// C's `strtod(s, endp)` on the bytes from `s`: leading white space, a sign, then the longest decimal number
/// (digits, '.', digits, an exponent), "inf" / "infinity" or "nan"; returns the value and the end (at `s` when no
/// number was read). The decimal conversion is correctly rounded, as the C library's.
fn c_strtod(b: &[u8], s: usize) -> (f64, usize) {
    let mut i = s;
    while i < b.len() && (b[i] as char).is_ascii_whitespace() {
        i += 1;
    }
    let start = i;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        i += 1;
    }
    let rest = &b[i..];
    let lower = |n: usize| rest.len() >= n && rest[..n].eq_ignore_ascii_case(&b"infinity"[..n]);
    if lower(8) || lower(3) {
        let n = if lower(8) { 8 } else { 3 };
        let neg = b[start] == b'-';
        return (if neg { f64::NEG_INFINITY } else { f64::INFINITY }, i + n);
    }
    if rest.len() >= 3 && rest[..3].eq_ignore_ascii_case(b"nan") {
        return (f64::NAN, i + 3);
    }
    let (mut digits, mut j) = (0usize, i);
    while j < b.len() && b[j].is_ascii_digit() {
        j += 1;
        digits += 1;
    }
    if j < b.len() && b[j] == b'.' {
        j += 1;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
            digits += 1;
        }
    }
    if digits == 0 {
        return (0.0, s);
    }
    if j < b.len() && (b[j] == b'e' || b[j] == b'E') {
        let mut k = j + 1;
        if k < b.len() && (b[k] == b'+' || b[k] == b'-') {
            k += 1;
        }
        if k < b.len() && b[k].is_ascii_digit() {
            while k < b.len() && b[k].is_ascii_digit() {
                k += 1;
            }
            j = k;
        }
    }
    let text = std::str::from_utf8(&b[start..j]).expect("ascii");
    (text.parse::<f64>().expect("decimal"), j)
}

/// C's `strtol(s, endp, 10)` on the bytes from `s` (white space, a sign, decimal digits; saturated at the bounds of
/// a 64-bit long), then the `(int)` cast of `qh_strtol` (truncating).
fn c_strtol(b: &[u8], s: usize) -> (i32, usize) {
    let mut i = s;
    while i < b.len() && (b[i] as char).is_ascii_whitespace() {
        i += 1;
    }
    let mut neg = false;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        neg = b[i] == b'-';
        i += 1;
    }
    let digits_start = i;
    let mut v: i64 = 0;
    let mut overflow = false;
    while i < b.len() && b[i].is_ascii_digit() {
        let d = (b[i] - b'0') as i64;
        match v.checked_mul(10).and_then(|x| if neg { x.checked_sub(d) } else { x.checked_add(d) }) {
            Some(x) => v = x,
            None => overflow = true,
        }
        i += 1;
    }
    if i == digits_start {
        return (0, s);
    }
    if overflow {
        v = if neg { i64::MIN } else { i64::MAX };
    }
    (v as i32, i)
}

/// `qh_strtod(s, endp)` (random_r.c 233-240): strtod without the trailing space some implementations skip.
pub fn qh_strtod(b: &[u8], s: usize) -> (f64, usize) {
    let (result, mut endp) = c_strtod(b, s);
    if s < endp && b[endp - 1] == b' ' {
        endp -= 1;
    }
    (result, endp)
}

/// `qh_strtol(s, endp)` (random_r.c 242-249): strtol base 10 without the trailing space some implementations skip.
pub fn qh_strtol(b: &[u8], s: usize) -> (i32, usize) {
    let (result, mut endp) = c_strtol(b, s);
    if s < endp && b[endp - 1] == b' ' {
        endp -= 1;
    }
    (result, endp)
}
