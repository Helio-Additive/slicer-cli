//! Format/ExternalMixedFilament.hpp and .cpp: the mixed filaments of a third-party 3MF project that keeps all of its mixes in one
//! `mixed_filament_definitions` setting.
//!
//! Rows are ';' separated, each row being "a,b,enabled,custom,mix_b_percent[,legacy][,tagged tokens...]". The source addresses a mix
//! as virtual filament id (num_physical + 1 + index among the enabled, non-deleted rows).

use std::collections::BTreeMap;

use crate::geometry::geometry::c_atof;
use crate::placeholder_parser::strtol10;

/// ExternalMixedFilament.hpp:13-20
#[derive(Clone, Debug, Default)]
pub struct ExternalMixedFilamentInfo {
    /// `filament_colour` of the physical slots
    pub physical_colours: Vec<String>,
    /// `filament_type` of the physical slots, may be shorter
    pub physical_types: Vec<String>,
    /// raw `mixed_filament_definitions`
    pub definitions: String,
}

impl ExternalMixedFilamentInfo {
    pub fn empty(&self) -> bool {
        self.definitions.is_empty() || self.physical_colours.len() < 2
    }
}

/// ExternalMixedFilament.hpp:22-26
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ExternalMixedSlot {
    /// 1-based physical filament ids, distinct
    pub components: Vec<u32>,
    /// percentages aligned with components, each > 0, sum = 100
    pub ratios: Vec<i32>,
}

// Distribution modes of the source format; 1 (same-layer pointillism) is folded into the other two.
const K_MODE_LAYER_CYCLE: i32 = 0;
const K_MODE_POINTILLISM: i32 = 1;
const K_MODE_SIMPLE: i32 = 2;

/// ExternalMixedFilament.cpp:21-33
struct ExternalMixedRow {
    a: u32,
    b: u32,
    enabled: bool,
    deleted: bool,
    mix_b: i32,
    mode: i32,
    ids: String,
    weights: String,
    pattern: String,
    lossy: bool,
}

impl Default for ExternalMixedRow {
    fn default() -> Self {
        Self {
            a: 0,
            b: 0,
            enabled: true,
            deleted: false,
            mix_b: 50,
            mode: K_MODE_SIMPLE,
            ids: String::new(),
            weights: String::new(),
            pattern: String::new(),
            lossy: false,
        }
    }
}

/// ExternalMixedFilament.cpp:35-43, `std::isspace` of the C locale
fn trim_copy(s: &str) -> &str {
    s.trim_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r'])
}

/// ExternalMixedFilament.cpp:45-56
fn parse_int_token(tok: &str) -> Option<i32> {
    let t = trim_copy(tok);
    if t.is_empty() {
        return None;
    }
    let (v, end) = strtol10(t.as_bytes());
    (end == t.len()).then_some(v as i32)
}

/// `unsigned(std::strtoul(s, nullptr, 10))`
fn strtoul10(s: &str) -> u64 {
    let s = trim_copy(s);
    let (negative, digits) = match s.as_bytes().first() {
        Some(b'-') => (true, &s[1..]),
        Some(b'+') => (false, &s[1..]),
        _ => (false, s),
    };
    let mut value = 0u64;
    for digit in digits.bytes().take_while(u8::is_ascii_digit) {
        match value.checked_mul(10).and_then(|v| v.checked_add(u64::from(digit - b'0'))) {
            Some(v) => value = v,
            None => return u64::MAX,
        }
    }
    if negative { value.wrapping_neg() } else { value }
}

/// ExternalMixedFilament.cpp:58-83. "123" lists single-digit ids, "1/10/12" lists multi-digit ids. Duplicates are dropped.
fn decode_component_ids(s: &str) -> Vec<u32> {
    let mut ids: Vec<u32> = Vec::new();
    let mut push = |id: u64| {
        if id >= 1 && !ids.contains(&(id as u32)) {
            ids.push(id as u32);
        }
    };
    if s.contains('/') {
        s.split('/').filter(|token| !token.is_empty()).for_each(|token| push(strtoul10(token)));
    } else {
        s.bytes().filter(|c| (b'1'..=b'9').contains(c)).for_each(|c| push(u64::from(c - b'0')));
    }
    ids
}

/// ExternalMixedFilament.cpp:85-98
fn parse_weight_tokens(s: &str) -> Vec<i32> {
    s.split(|c: char| !c.is_ascii_digit()).filter(|token| !token.is_empty()).map(|token| (strtol10(token.as_bytes()).0 as i32).max(0)).collect()
}

/// The end of the digits that start at `from`.
fn end_of_digits(s: &[u8], from: usize) -> usize {
    from + s[from..].iter().take_while(|c| c.is_ascii_digit()).count()
}

/// ExternalMixedFilament.cpp:100-120. Pattern tokens: '1'..'9' one per char, "[NN]" for multi-digit ids. ',' only separates per-perimeter
/// groups, which are flattened here.
fn tokenize_pattern(pattern: &str) -> Vec<String> {
    let bytes = pattern.as_bytes();
    let mut tokens = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        let c = bytes[i];
        if (b'1'..=b'9').contains(&c) {
            tokens.push(char::from(c).to_string());
        } else if c == b'[' {
            let j = end_of_digits(bytes, i + 1);
            if j > i + 1 && bytes.get(j) == Some(&b']') {
                tokens.push(pattern[i + 1..j].to_owned());
                i = j;
            }
        }
        i += 1;
    }
    tokens
}

/// ExternalMixedFilament.cpp:122-140. A pattern group only holds '1'..'9' and "[NN]"; anything else is an unknown tag.
fn is_pattern_token(tok: &str) -> bool {
    let bytes = tok.as_bytes();
    if bytes.is_empty() {
        return false;
    }
    let mut i = 0;
    while i < bytes.len() {
        if !(b'1'..=b'9').contains(&bytes[i]) {
            if bytes[i] != b'[' {
                return false;
            }
            let j = end_of_digits(bytes, i + 1);
            if j == i + 1 || bytes.get(j) != Some(&b']') {
                return false;
            }
            i = j;
        }
        i += 1;
    }
    true
}

/// ExternalMixedFilament.cpp:142-150. '1' / '2' stand for component a / b, any other token is a direct physical id.
fn pattern_token_to_physical(token: &str, row: &ExternalMixedRow) -> u32 {
    match token {
        "1" => row.a,
        "2" => row.b,
        _ => strtoul10(token) as u32,
    }
}

/// `while (std::getline(stream, token, delimiter))`: nothing follows a delimiter at the end.
fn getlines(s: &str, delimiter: char) -> impl Iterator<Item = &str> {
    s.strip_suffix(delimiter).unwrap_or(s).split(delimiter).take(if s.is_empty() { 0 } else { usize::MAX })
}

/// ExternalMixedFilament.cpp:152-243
fn parse_row(row_str: &str) -> Option<ExternalMixedRow> {
    let tokens: Vec<&str> = getlines(row_str, ',').map(trim_copy).collect();
    if tokens.len() < 4 {
        return None;
    }

    let mut values = [0, 0, 1, 1, 50];
    if tokens.len() == 4 {
        // Legacy: a,b,enabled,mix
        for (value, token) in [0, 1, 2, 4].into_iter().zip(&tokens) {
            values[value] = parse_int_token(token)?;
        }
    } else {
        for (value, token) in values.iter_mut().zip(&tokens) {
            *value = parse_int_token(token)?;
        }
    }
    if values[0] <= 0 || values[1] <= 0 {
        return None;
    }

    let mut row = ExternalMixedRow {
        a: values[0] as u32,
        b: values[1] as u32,
        enabled: values[2] != 0,
        mix_b: values[4].clamp(0, 100),
        ..Default::default()
    };

    let mut token_idx = 5;
    let mut pattern_tokens: Vec<&str> = Vec::new();
    if let Some(&legacy) = tokens.get(5) {
        // tokens[5] is either the legacy pointillism flag, a legacy pattern, or the first tagged token.
        if legacy == "0" || legacy == "1" {
            token_idx = 6;
        } else if is_pattern_token(legacy) {
            pattern_tokens.push(legacy);
            token_idx = 6;
        }
    }

    for &tok in tokens.iter().skip(token_idx).filter(|tok| !tok.is_empty()) {
        let bytes = tok.as_bytes();
        let second = bytes.get(1).copied();
        match bytes[0].to_ascii_lowercase() {
            b'g' => row.ids = tok[1..].to_owned(),
            b'w' => row.weights = tok[1..].to_owned(),
            b'm' => {
                if let Some(mode) = parse_int_token(&tok[1..]) {
                    row.mode = mode.clamp(K_MODE_LAYER_CYCLE, K_MODE_SIMPLE);
                }
            }
            b'd' => {
                if let Some(deleted) = parse_int_token(&tok[1..]) {
                    row.deleted = deleted != 0;
                }
            }
            b'z' => {
                if parse_int_token(&tok[1..]).is_some_and(|sublayers| sublayers > 0) {
                    row.lossy = true;
                }
            }
            b'x' if bytes.len() >= 3 && matches!(second, Some(b'a' | b'b' | b'A' | b'B')) => {
                if c_atof(&tok[2..]) != 0. {
                    row.lossy = true;
                }
            }
            b'r' => {
                // Z gradient: "r<flag>/<start>/<end>".
                if second.is_some_and(|flag| flag != b'0') {
                    row.lossy = true;
                }
            }
            // Row identity / UI state only.
            b'o' | b'u' => {}
            b'c' if bytes.len() >= 3 && matches!(second, Some(b'm' | b'M')) => {}
            _ if is_pattern_token(tok) => pattern_tokens.push(tok),
            _ => row.lossy = true,
        }
    }

    row.pattern = pattern_tokens.join(",");

    if row.mode == K_MODE_POINTILLISM {
        row.mode = if decode_component_ids(&row.ids).len() >= 3 { K_MODE_LAYER_CYCLE } else { K_MODE_SIMPLE };
        row.lossy = true;
    }
    Some(row)
}

/// ExternalMixedFilament.cpp:245-257. Mirrors the source's own load-time checks: such rows never become a virtual filament.
fn row_references_valid(row: &ExternalMixedRow, num_physical: usize) -> bool {
    if row.a as usize > num_physical || row.b as usize > num_physical || row.a == row.b {
        return false;
    }
    decode_component_ids(&row.ids).into_iter().all(|id| id as usize <= num_physical)
        && tokenize_pattern(&row.pattern).iter().all(|token| token == "1" || token == "2" || strtoul10(token) <= num_physical as u64)
}

/// `std::max_element`: the first of the largest.
fn max_element<T: PartialOrd>(values: &[T]) -> usize {
    (1..values.len()).fold(0, |best, i| if values[best] < values[i] { i } else { best })
}

/// ExternalMixedFilament.cpp:259-292. Largest remainder rounding to 100, then lifts zero entries to 1 since our ratios must be positive.
fn to_percentages(weights: &[f64]) -> Vec<i32> {
    let sum = weights.iter().fold(0., |sum, w| sum + w);
    let mut out = vec![0; weights.len()];
    if weights.is_empty() || sum <= 0. {
        return out;
    }

    let mut remainders = vec![0.; weights.len()];
    let mut assigned = 0;
    for (i, weight) in weights.iter().enumerate() {
        let exact = 100. * weight / sum;
        out[i] = exact.floor() as i32;
        remainders[i] = exact - f64::from(out[i]);
        assigned += out[i];
    }
    for _ in assigned..100 {
        let best = max_element(&remainders);
        out[best] += 1;
        remainders[best] = -1.;
    }
    for i in 0..out.len() {
        if out[i] > 0 {
            continue;
        }
        let largest = max_element(&out);
        if out[largest] <= 1 {
            break;
        }
        out[largest] -= 1;
        out[i] = 1;
    }
    out
}

/// ExternalMixedFilament.cpp:294-304
fn make_slot(weighted: &[(u32, f64)]) -> ExternalMixedSlot {
    let (components, weights): (Vec<u32>, Vec<f64>) = weighted.iter().copied().unzip();
    ExternalMixedSlot { components, ratios: to_percentages(&weights) }
}

/// ExternalMixedFilament.cpp:306-339. Same precedence as the source's per-layer resolver: manual pattern, then multi-color weights, then the
/// plain two-component blend.
fn convert_row(row: &ExternalMixedRow, num_physical: usize) -> ExternalMixedSlot {
    let mut counts: BTreeMap<u32, f64> = BTreeMap::new();
    for token in tokenize_pattern(&row.pattern) {
        let id = pattern_token_to_physical(&token, row);
        if id >= 1 && id as usize <= num_physical {
            *counts.entry(id).or_default() += 1.;
        }
    }
    if counts.len() >= 2 {
        return make_slot(&counts.into_iter().collect::<Vec<_>>());
    }

    let ids = decode_component_ids(&row.ids);
    if row.mode != K_MODE_SIMPLE && ids.len() >= 3 {
        let mut weights = parse_weight_tokens(&row.weights);
        if weights.len() != ids.len() {
            weights = vec![1; ids.len()];
        }
        let mut weighted: Vec<(u32, f64)> = ids.iter().zip(weights).filter(|(_, weight)| *weight > 0).map(|(id, weight)| (*id, f64::from(weight))).collect();
        if weighted.is_empty() {
            weighted = ids.iter().map(|id| (*id, 1.)).collect();
        }
        if weighted.len() >= 2 {
            return make_slot(&weighted);
        }
    }

    make_slot(&[(row.a, f64::from(100 - row.mix_b)), (row.b, f64::from(row.mix_b))])
}

/// ExternalMixedFilament.cpp:343-377. Converts the definitions into mixed slots in the order of their virtual filament ids. Rows the source
/// never exposes as a filament (deleted, disabled, malformed) are dropped, so slot i of the result is the source's virtual filament
/// num_physical + 1 + i.
pub fn parse_external_mixed_definitions(definitions: &str, num_physical: usize) -> Vec<ExternalMixedSlot> {
    if num_physical < 2 {
        return Vec::new();
    }
    getlines(definitions, ';')
        .filter(|row| !trim_copy(row).is_empty())
        .filter_map(parse_row)
        .filter(|row| row_references_valid(row, num_physical) && !row.deleted && row.enabled)
        .map(|row| convert_row(&row, num_physical))
        .collect()
}
