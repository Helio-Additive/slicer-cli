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
