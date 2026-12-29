//! The number parsing of the C library the engine's sources call: the longest number at the start of the text counts,
//! what follows it is ignored.

/// The length of the decimal number `text` starts with, after blanks, as (start, end) in bytes.
fn number_span(text: &str, with_fraction: bool) -> Option<(usize, usize)> {
    let bytes = text.as_bytes();
    let digits = |mut i: usize| {
        while bytes.get(i).is_some_and(u8::is_ascii_digit) {
            i += 1;
        }
        i
    };
    let start = bytes.iter().position(|c| !matches!(c, b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c))?;
    let unsigned = start + usize::from(matches!(bytes[start], b'+' | b'-'));
    if with_fraction {
        // `strtod` reads an infinity and a NaN too, in any case: a wipe tower of a filament without a diameter writes `Einf`.
        let word = |name: &str| bytes[unsigned..].get(..name.len()).is_some_and(|text| text.eq_ignore_ascii_case(name.as_bytes()));
        if let Some(name) = ["infinity", "inf", "nan"].into_iter().find(|name| word(name)) {
            return Some((start, unsigned + name.len()));
        }
    }
    let mut end = digits(unsigned);
    let mut num_digits = end - unsigned;
    if with_fraction && bytes.get(end) == Some(&b'.') {
        let fraction_end = digits(end + 1);
        num_digits += fraction_end - end - 1;
        if num_digits > 0 {
            end = fraction_end;
        }
    }
    if num_digits == 0 {
        return None;
    }
    if with_fraction && matches!(bytes.get(end), Some(b'e' | b'E')) {
        let exponent = end + 1 + usize::from(matches!(bytes.get(end + 1), Some(b'+' | b'-')));
        let exponent_end = digits(exponent);
        if exponent_end > exponent {
            end = exponent_end;
        }
    }
    Some((start, end))
}

/// `std::stod`: nothing when it throws.
pub fn stod(text: &str) -> Option<f64> {
    let (start, end) = number_span(text, true)?;
    text[start..end].parse().ok()
}

/// `std::stoi`: nothing when it throws.
pub fn stoi(text: &str) -> Option<i32> {
    let (start, end) = number_span(text, false)?;
    text[start..end].parse().ok()
}

/// `atof`
pub fn atof(text: &str) -> f64 {
    stod(text).unwrap_or(0.0)
}

/// `atoi`
pub fn atoi(text: &str) -> i32 {
    stoi(text).unwrap_or(0)
}

/// `strtod`: the value and how many bytes of the text it takes, (0, 0) without a number.
pub fn strtod(text: &str) -> (f64, usize) {
    number_span(text, true).and_then(|(start, end)| Some((text[start..end].parse().ok()?, end))).unwrap_or((0., 0))
}

/// `strtol(text, &end, 0)`: the value, octal after a `0` and hexadecimal after a `0x`, and how many bytes of the text it
/// takes, (0, 0) without a number.
pub fn strtol_base_0(text: &str) -> (i64, usize) {
    let bytes = text.as_bytes();
    let Some(start) = bytes.iter().position(|c| !matches!(c, b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c)) else { return (0, 0) };
    let mut begin = start + usize::from(matches!(bytes[start], b'+' | b'-'));
    let is_hex = |i: usize| bytes.get(i).is_some_and(u8::is_ascii_hexdigit);
    let radix = match (bytes.get(begin), bytes.get(begin + 1)) {
        (Some(b'0'), Some(b'x' | b'X')) if is_hex(begin + 2) => {
            begin += 2;
            16
        }
        (Some(b'0'), _) => 8,
        _ => 10,
    };
    let mut end = begin;
    let mut value = 0i64;
    while let Some(digit) = bytes.get(end).and_then(|c| (*c as char).to_digit(radix)) {
        value = value.saturating_mul(radix as i64).saturating_add(digit as i64);
        end += 1;
    }
    if end == begin {
        return (0, 0);
    }
    (if bytes[start] == b'-' { -value } else { value }, end)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strtod_reads_an_infinity() {
        assert_eq!(strtod("inf F600"), (f64::INFINITY, 3));
        assert_eq!(atof(" -Infinity"), f64::NEG_INFINITY);
        assert!(atof("nan").is_nan());
        assert_eq!(atof("in 3"), 0.0);
        assert_eq!(atoi("inf"), 0);
    }
}
