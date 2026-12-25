//! MixedFilament.cpp / MixedFilament.hpp: filaments that are mixed from two or more physical ones, layer by layer. A mixed
//! filament has an id after the physical filaments ("virtual filament").
//!
//! Left out is what only the screens of the app call: the colour a mixed filament is shown with
//! (`compute_mixed_filament_display_color`, `blend_color`, `refresh_display_colors`, the previews of the cadence), editing the
//! list (`remove_physical_filament`, `add_custom_filament`, `add_batch_custom_filaments`, `cleanup_deleted_entries`,
//! `serialize_custom_entries`, `build_mixed_deletion_painting_remap`, `compute_redundant_filaments`), and the values of the bias
//! control (`apparent_mix_b_percent`, `bias_ui_value_from_surface_offsets`, `surface_offset_pair_from_signed_bias`).

use crate::config_access::ConfigAccess;
use libslic3r::config::ConfigOptionResolver;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

/// MixedFilament.hpp:24-28 `enum DistributionMode`
pub const LAYER_CYCLE: i32 = 0;
pub const SAME_LAYER_POINTILLISME: i32 = 1;
pub const SIMPLE: i32 = 2;

/// `MixedFilament::k_default_gradient_dominant`, the ratio of the dominant component.
pub const DEFAULT_GRADIENT_DOMINANT: f32 = 0.8;
/// `MixedFilament::k_default_gradient_minority`, the ratio of the other one.
pub const DEFAULT_GRADIENT_MINORITY: f32 = 0.2;
/// `MixedFilament::k_min_gradient_difference`, the smallest difference of a valid gradient.
const MIN_GRADIENT_DIFFERENCE: f32 = 0.05;

/// `MixedFilamentManager::kMaxPhysicalFilaments`
const MAX_PHYSICAL_FILAMENTS: usize = 64;

/// Runtime state for mixed filament auto-generation feature. The app sets it from its own configuration
/// (`auto_generate_gradients`); a command line leaves it off.
static MIXED_FILAMENT_AUTO_GENERATE_ENABLED: AtomicBool = AtomicBool::new(false);

/// MixedFilament.hpp:22-95 `struct MixedFilament`, without the colour it is shown with.
#[derive(Debug, Clone, PartialEq)]
pub struct MixedFilament {
    pub component_a: u32,
    pub component_b: u32,
    pub stable_id: u64,
    pub ratio_a: i32,
    pub ratio_b: i32,
    pub mix_b_percent: i32,
    pub manual_pattern: String,
    pub gradient_component_ids: String,
    pub gradient_component_weights: String,
    pub pointillism_all_filaments: bool,
    pub distribution_mode: i32,
    pub local_z_max_sublayers: i32,
    pub gradient_enabled: bool,
    pub gradient_start: f32,
    pub gradient_end: f32,
    pub component_a_surface_offset: f32,
    pub component_b_surface_offset: f32,
    pub enabled: bool,
    pub deleted: bool,
    pub custom: bool,
    pub origin_auto: bool,
    pub ui_mode: i32,
}

impl Default for MixedFilament {
    fn default() -> Self {
        MixedFilament {
            component_a: 1,
            component_b: 2,
            stable_id: 0,
            ratio_a: 1,
            ratio_b: 1,
            mix_b_percent: 50,
            manual_pattern: String::new(),
            gradient_component_ids: String::new(),
            gradient_component_weights: String::new(),
            pointillism_all_filaments: false,
            distribution_mode: SIMPLE,
            local_z_max_sublayers: 0,
            gradient_enabled: false,
            gradient_start: DEFAULT_GRADIENT_DOMINANT,
            gradient_end: DEFAULT_GRADIENT_MINORITY,
            component_a_surface_offset: 0.,
            component_b_surface_offset: 0.,
            enabled: true,
            deleted: false,
            custom: false,
            origin_auto: false,
            ui_mode: -1,
        }
    }
}

/// MixedFilament.cpp:37-42
fn canonical_pair_key(a: u32, b: u32) -> u64 {
    (u64::from(a.min(b)) << 32) | u64::from(a.max(b))
}

/// MixedFilament.cpp:228-231
fn clamp_surface_offset(v: f32) -> f32 {
    v.clamp(-2., 2.)
}

/// MixedFilament.cpp:233-243 `MixedFilamentManager::canonical_signed_bias_value`
pub fn canonical_signed_bias_value(component_a_surface_offset: f32, component_b_surface_offset: f32) -> f32 {
    let offset_a = clamp_surface_offset(component_a_surface_offset);
    let offset_b = clamp_surface_offset(component_b_surface_offset);
    if f64::from(offset_b.abs()) > EPSILON {
        return offset_b;
    }
    if f64::from(offset_a.abs()) > EPSILON {
        return if offset_a >= 0. { -offset_a.abs() } else { offset_a.abs() };
    }
    0.
}

/// MixedFilament.cpp:257-262
fn safe_ratio_from_height(h: f32, unit: f32) -> i32 {
    if unit <= 1e-6 {
        return 1;
    }
    ((h / unit).round() as i32).max(0)
}

/// MixedFilament.cpp:264-274. Returns the heights of the two components.
pub(crate) fn compute_gradient_heights(mf: &MixedFilament, lower_bound: f32, upper_bound: f32) -> (f32, f32) {
    let mix_b = mf.mix_b_percent.clamp(0, 100);
    let pct_b = mix_b as f32 / 100.;
    let pct_a = 1. - pct_b;
    let lo = lower_bound.max(0.01);
    let hi = upper_bound.max(lo);
    (pct_a.mul_add(hi - lo, lo), pct_b.mul_add(hi - lo, lo))
}

/// `std::gcd`
pub(crate) fn gcd(a: i32, b: i32) -> i32 {
    let (mut a, mut b) = (a.abs(), b.abs());
    while b != 0 {
        (a, b) = (b, a % b);
    }
    a
}

/// MixedFilament.cpp:276-291 `MixedFilamentManager::normalize_ratio_pair`
pub fn normalize_ratio_pair(a: &mut i32, b: &mut i32) {
    *a = (*a).max(0);
    *b = (*b).max(0);
    if *a == 0 && *b == 0 {
        *a = 1;
        return;
    }
    if *a > 0 && *b > 0 {
        let g = gcd(*a, *b);
        if g > 1 {
            *a /= g;
            *b /= g;
        }
    }
}

/// MixedFilament.cpp:293-329
fn compute_gradient_ratios(mf: &mut MixedFilament, gradient_mode: i32, lower_bound: f32, upper_bound: f32) {
    if gradient_mode == 1 {
        // Height-weighted mode:
        // map blend to [lower, upper], then convert relative heights to an integer cadence.
        let (h_a, h_b) = compute_gradient_heights(mf, lower_bound, upper_bound);
        // Use lower-bound as quantization unit so this mode differs clearly from layer-cycle mode.
        let unit = h_a.min(h_b).max(0.01);
        mf.ratio_a = safe_ratio_from_height(h_a, unit).max(1);
        mf.ratio_b = safe_ratio_from_height(h_b, unit).max(1);
    } else {
        // Layer-cycle mode:
        // derive a gradual integer cadence directly from the blend ratio
        // by fixing the minority side to one layer and scaling the majority.
        let mix_b = mf.mix_b_percent.clamp(0, 100);
        if mix_b <= 0 {
            mf.ratio_a = 1;
            mf.ratio_b = 0;
        } else if mix_b >= 100 {
            mf.ratio_a = 0;
            mf.ratio_b = 1;
        } else {
            let pct_b = mix_b;
            let pct_a = 100 - pct_b;
            let b_is_major = pct_b >= pct_a;
            let major_pct = if b_is_major { pct_b } else { pct_a };
            let minor_pct = if b_is_major { pct_a } else { pct_b };
            let major_layers = ((f64::from(major_pct) / f64::from(minor_pct.max(1))).round() as i32).max(1);
            mf.ratio_a = if b_is_major { 1 } else { major_layers };
            mf.ratio_b = if b_is_major { major_layers } else { 1 };
        }
    }
    normalize_ratio_pair(&mut mf.ratio_a, &mut mf.ratio_b);
}

/// MixedFilament.cpp:331-337 `MixedFilamentManager::safe_mod`
pub fn safe_mod(x: i32, m: i32) -> i32 {
    if m <= 0 {
        0
    } else {
        x.rem_euclid(m)
    }
}

/// MixedFilament.cpp:339-347
fn dithering_phase_step(cycle: i32) -> i32 {
    if cycle <= 1 {
        return 0;
    }
    let mut step = cycle / 2 + 1;
    while gcd(step, cycle) != 1 {
        step += 1;
    }
    step % cycle
}

/// MixedFilament.cpp:349-371
fn use_component_b_advanced_dither(layer_index: i32, ratio_a: i32, ratio_b: i32) -> bool {
    let ratio_a = ratio_a.max(0);
    let ratio_b = ratio_b.max(0);
    let cycle = ratio_a + ratio_b;
    if cycle <= 0 || ratio_b <= 0 {
        return false;
    }
    if ratio_a <= 0 {
        return true;
    }

    // Base ordered pattern: as evenly distributed as possible for ratio_b/cycle.
    let pos = safe_mod(layer_index, cycle);
    let cycle_idx = (layer_index - pos) / cycle;

    // Rotate each cycle to avoid visible long-period vertical striping.
    let phase = safe_mod(cycle_idx * dithering_phase_step(cycle), cycle);
    let p = safe_mod(pos + phase, cycle);

    let b_before = (p * ratio_b) / cycle;
    let b_after = ((p + 1) * ratio_b) / cycle;
    b_after > b_before
}

/// `std::isspace` of the "C" locale.
fn is_space(c: char) -> bool {
    matches!(c, ' ' | '\t' | '\n' | '\x0b' | '\x0c' | '\r')
}

fn trim(s: &str) -> &str {
    s.trim_matches(is_space)
}

/// The digits of a whole number with an optional sign, which is all that `std::stoi` and `std::stoull` consume.
fn sign_and_digits(s: &str) -> Option<(bool, &str)> {
    let (negative, digits) = match s.as_bytes().first()? {
        b'-' => (true, &s[1..]),
        b'+' => (false, &s[1..]),
        _ => (false, s),
    };
    (!digits.is_empty() && digits.bytes().all(|c| c.is_ascii_digit())).then_some((negative, digits))
}

/// `parse_int_token` of `parse_row_definition`
fn parse_int_token(tok: &str) -> Option<i32> {
    let t = trim(tok);
    sign_and_digits(t)?;
    t.parse::<i32>().ok()
}

/// `parse_uint64_token` of `parse_row_definition`: `strtoull` takes a minus sign and negates the number.
fn parse_uint64_token(tok: &str) -> Option<u64> {
    let (negative, digits) = sign_and_digits(trim(tok))?;
    let v = digits.parse::<u64>().ok()?;
    Some(if negative { v.wrapping_neg() } else { v })
}

/// `parse_float_token` of `parse_row_definition` (`fast_float::from_chars`, which reports a number that is too large as an
/// error and gives 0 for one that is too small)
fn parse_float_token(tok: &str) -> Option<f32> {
    let t = trim(tok);
    let t = match t.strip_prefix('+') {
        Some(rest) if rest.is_empty() || rest.starts_with(['-', '+']) => return None,
        Some(rest) => rest,
        None => t,
    };
    t.parse::<f32>().ok().filter(|value| value.is_finite())
}

/// `strtoul(token, &end, 10)` with everything consumed and no overflow
fn parse_filament_number(token: &str) -> Option<u64> {
    let digits = token.trim_start_matches(is_space);
    let (negative, digits) = sign_and_digits(digits)?;
    let v = digits.parse::<u64>().ok()?;
    Some(if negative { v.wrapping_neg() } else { v })
}

/// The row of a definition that `parse_row_definition` reads: a filament without its ids and ratios.
struct RowDefinition {
    mf: MixedFilament,
    mix_b_percent: i32,
}

/// MixedFilament.cpp:373-636 `static bool parse_row_definition(const std::string &row, ...)`
fn parse_row_definition(row: &str) -> Option<RowDefinition> {
    // `std::getline(ss, token, ',')`: no empty token after a comma at the end
    let mut tokens: Vec<&str> = row.split(',').map(trim).collect();
    if row.ends_with(',') || row.is_empty() {
        tokens.pop();
    }
    if tokens.len() < 4 {
        return None;
    }

    let mut values = [0, 0, 1, 1, 50];
    if tokens.len() == 4 {
        // Legacy: a,b,enabled,mix
        for (token, i) in tokens.iter().zip([0, 1, 2, 4]) {
            values[i] = parse_int_token(token)?;
        }
    } else {
        // Current: a,b,enabled,custom,mix[,pointillism_all[,pattern]]
        for (token, value) in tokens.iter().zip(&mut values) {
            *value = parse_int_token(token)?;
        }
    }
    if values[0] <= 0 || values[1] <= 0 {
        return None;
    }

    let custom = tokens.len() == 4 || values[3] != 0;
    let mut mf = MixedFilament {
        component_a: values[0] as u32,
        component_b: values[1] as u32,
        enabled: values[2] != 0,
        custom,
        origin_auto: !custom,
        ..MixedFilament::default()
    };
    let mix_b_percent = values[4].clamp(0, 100);

    let mut token_idx = 5;
    if let Some(&legacy) = tokens.get(5) {
        // Backward compatibility:
        // - old: token[5] is pointillism flag ("0"/"1")
        // - old: token[5] is pattern ("12", "1212", ...)
        // - new: token[5] may be metadata token ("g..." / "m...")
        if legacy == "0" || legacy == "1" {
            token_idx = 6;
        } else if legacy.is_empty() || legacy.starts_with(['g', 'G', 'm', 'M', 'r', 'R']) {
            token_idx = 5;
        } else {
            mf.manual_pattern = legacy.to_string();
            token_idx = 6;
        }
    }

    let mut pattern_tokens: Vec<&str> = Vec::new();
    let legacy_pattern = mf.manual_pattern.clone();
    if !legacy_pattern.is_empty() {
        pattern_tokens.push(&legacy_pattern);
    }
    for &tok in tokens.iter().skip(token_idx) {
        let Some(first) = tok.chars().next() else { continue };
        let rest = &tok[first.len_utf8()..];
        match first.to_ascii_lowercase() {
            'g' => mf.gradient_component_ids = rest.to_string(),
            'w' => mf.gradient_component_weights = rest.to_string(),
            'm' => {
                if let Some(mode) = parse_int_token(rest) {
                    mf.distribution_mode = mode.clamp(LAYER_CYCLE, SIMPLE);
                }
            }
            'z' => {
                if let Some(max_sublayers) = parse_int_token(rest) {
                    mf.local_z_max_sublayers = max_sublayers.max(0);
                }
            }
            'x' if tok.len() >= 3 && rest.starts_with(['a', 'A', 'b', 'B']) => {
                if let Some(offset) = parse_float_token(&rest[1..]) {
                    if rest.starts_with(['a', 'A']) {
                        mf.component_a_surface_offset = clamp_surface_offset(offset);
                    } else {
                        mf.component_b_surface_offset = clamp_surface_offset(offset);
                    }
                }
            }
            'd' => {
                if let Some(deleted) = parse_int_token(rest) {
                    mf.deleted = deleted != 0;
                }
            }
            'o' => {
                if let Some(origin_auto) = parse_int_token(rest) {
                    mf.origin_auto = origin_auto != 0;
                }
            }
            'u' => {
                if let Some(stable_id) = parse_uint64_token(rest) {
                    mf.stable_id = stable_id;
                }
            }
            'c' if tok.len() >= 3 && rest.starts_with(['m', 'M']) => {
                if let Some(v) = parse_int_token(&rest[1..]) {
                    mf.ui_mode = v.clamp(-1, 3);
                }
            }
            'r' => {
                let mut body = rest.splitn(3, '/');
                if let (Some(flag), Some(start), Some(end)) = (body.next(), body.next(), body.next()) {
                    if let (Some(flag), Some(start), Some(end)) = (parse_int_token(flag), parse_float_token(start), parse_float_token(end)) {
                        mf.gradient_enabled = flag != 0;
                        if start > 0. && start < 1. {
                            mf.gradient_start = start;
                        }
                        if end > 0. && end < 1. {
                            mf.gradient_end = end;
                        }
                    }
                }
            }
            _ => pattern_tokens.push(tok),
        }
    }
    if !pattern_tokens.is_empty() {
        mf.manual_pattern = pattern_tokens.join(",");
    }

    mf.pointillism_all_filaments = false;
    mf.distribution_mode = normalize_distribution_mode_without_pointillism(mf.distribution_mode, &mf.gradient_component_ids);

    // Validate gradient parameters if gradient is enabled
    if mf.gradient_enabled {
        // Ensure start and end are in valid range (0.01 to 0.99)
        mf.gradient_start = mf.gradient_start.clamp(0.01, 0.99);
        mf.gradient_end = mf.gradient_end.clamp(0.01, 0.99);
        // Ensure start and end are not too close (need meaningful gradient)
        if (mf.gradient_start - mf.gradient_end).abs() < MIN_GRADIENT_DIFFERENCE {
            // Gradient range too small, disable gradient mode
            mf.gradient_enabled = false;
        }
    }
    Some(RowDefinition { mf, mix_b_percent })
}

/// MixedFilament.cpp:660-668
fn flatten_manual_pattern_groups(pattern: &str) -> String {
    pattern.chars().filter(|&c| c != ',').collect()
}

/// MixedFilament.cpp:673-694 and `MixedFilamentManager::split_pattern_group_to_tokens`: the filaments of one group (no comma),
/// each '1'-'9' or a number in square brackets
pub fn split_pattern_group_to_tokens(group: &str) -> Vec<String> {
    let group = group.as_bytes();
    let mut tokens = Vec::new();
    let mut i = 0;
    while i < group.len() {
        let c = group[i];
        if (b'1'..=b'9').contains(&c) {
            tokens.push(char::from(c).to_string());
        } else if c == b'[' {
            let digits = group[i + 1..].iter().take_while(|c| c.is_ascii_digit()).count();
            let j = i + 1 + digits;
            if digits > 0 && group.get(j) == Some(&b']') {
                tokens.push(String::from_utf8_lossy(&group[i + 1..j]).into_owned());
                i = j;
            }
        }
        i += 1;
    }
    tokens
}

/// MixedFilament.cpp:696-726
fn mixed_filament_references_exceed_physical(gradient_component_ids: &str, manual_pattern: &str, n: usize) -> bool {
    if decode_gradient_component_ids(gradient_component_ids, 0).iter().any(|&id| id as usize > n) {
        return true;
    }
    split_pattern_groups(&normalize_manual_pattern(manual_pattern))
        .iter()
        .flat_map(|group| split_pattern_group_to_tokens(group))
        .filter(|token| token != "1" && token != "2")
        .any(|token| parse_filament_number(&token).is_some_and(|val| val > n as u64))
}

/// MixedFilament.cpp:733-751 `MixedFilamentManager::physical_filament_from_token`
pub fn physical_filament_from_token(token: &str, mf: &MixedFilament, num_physical: usize) -> u32 {
    let physical = |id: u32| if id >= 1 && id as usize <= num_physical { id } else { 0 };
    match token {
        "1" => physical(mf.component_a),
        "2" => physical(mf.component_b),
        _ => parse_filament_number(token).filter(|&id| id >= 1 && id <= num_physical as u64).map_or(0, |id| id as u32),
    }
}

/// MixedFilament.cpp:638-658 and 753-770 `MixedFilamentManager::split_pattern_groups`
pub fn split_pattern_groups(pattern: &str) -> Vec<String> {
    pattern.split(',').filter(|group| !group.is_empty()).map(str::to_string).collect()
}

/// MixedFilament.cpp:772-789
fn mix_percent_from_normalized_pattern(pattern: &str) -> i32 {
    let groups = split_pattern_groups(pattern);
    if groups.is_empty() {
        return 50;
    }
    let mut blend_b = 0.0;
    for group in &groups {
        let tokens = split_pattern_group_to_tokens(group);
        if tokens.is_empty() {
            continue;
        }
        let count_b = tokens.iter().filter(|token| *token == "2").count();
        blend_b += count_b as f64 / tokens.len() as f64;
    }
    ((100.0 * blend_b / groups.len() as f64).round() as i32).clamp(0, 100)
}

/// MixedFilament.cpp:791-796 `MixedFilamentManager::normalize_gradient_component_ids`
fn normalize_gradient_component_ids(components: &str) -> String {
    // Decode (no validation cap during normalization), then re-encode to canonical form.
    encode_gradient_component_ids(&decode_gradient_component_ids(components, MAX_PHYSICAL_FILAMENTS))
}

/// MixedFilament.cpp:798-817 `MixedFilamentManager::encode_gradient_component_ids`
fn encode_gradient_component_ids(ids: &[u32]) -> String {
    let extended = ids.iter().any(|&id| id > 9);
    // Single extended ID: use leading '/' to disambiguate from legacy format
    if extended && ids.len() == 1 {
        return format!("/{}", ids[0]);
    }
    let ids: Vec<String> = ids.iter().map(u32::to_string).collect();
    ids.join(if extended { "/" } else { "" })
}

/// `unsigned(std::strtoul(token, nullptr, 10))`: the number at the start of the token, 0 without one
fn leading_number(token: &str) -> u32 {
    let token = token.trim_start_matches(is_space);
    let (negative, digits) = match token.as_bytes().first() {
        Some(b'-') => (true, &token[1..]),
        Some(b'+') => (false, &token[1..]),
        _ => (false, token),
    };
    let end = digits.bytes().take_while(u8::is_ascii_digit).count();
    if end == 0 {
        return 0;
    }
    match digits[..end].parse::<u64>() {
        Ok(v) => (if negative { v.wrapping_neg() } else { v }) as u32,
        Err(_) => u64::MAX as u32,
    }
}

/// MixedFilament.cpp:819-864 `MixedFilamentManager::decode_gradient_component_ids`
pub fn decode_gradient_component_ids(components: &str, num_physical: usize) -> Vec<u32> {
    let mut ids: Vec<u32> = Vec::new();
    let mut insert = |id: u32| {
        if id >= 1 && (num_physical == 0 || id as usize <= num_physical) && !ids.contains(&id) {
            ids.push(id);
        }
    };
    if components.contains('/') {
        // Extended format: /-separated decimal IDs
        components.split('/').filter(|token| !token.is_empty()).for_each(|token| insert(leading_number(token)));
    } else {
        // Legacy format: concatenated single-digit chars
        components.bytes().filter(|c| (b'1'..=b'9').contains(c)).for_each(|c| insert(u32::from(c - b'0')));
    }
    ids
}

/// MixedFilament.cpp:893-901
fn normalize_distribution_mode_without_pointillism(distribution_mode: i32, gradient_component_ids: &str) -> i32 {
    let clamped_mode = distribution_mode.clamp(LAYER_CYCLE, SIMPLE);
    if clamped_mode != SAME_LAYER_POINTILLISME {
        return clamped_mode;
    }
    let gradient_count = decode_gradient_component_ids(gradient_component_ids, 0).len();
    if gradient_count >= 3 {
        LAYER_CYCLE
    } else {
        SIMPLE
    }
}

/// MixedFilament.cpp:903-907
fn disable_pointillism_mode(mf: &mut MixedFilament) {
    mf.pointillism_all_filaments = false;
    mf.distribution_mode = normalize_distribution_mode_without_pointillism(mf.distribution_mode, &mf.gradient_component_ids);
}

/// MixedFilament.cpp:909-926. `atoi` of a number that does not fit is not defined; here it is the largest one.
fn parse_gradient_weight_tokens(weights: &str) -> Vec<i32> {
    weights.split(|c: char| !c.is_ascii_digit()).filter(|token| !token.is_empty()).map(|token| token.parse().unwrap_or(i32::MAX)).collect()
}

/// MixedFilament.cpp:928-964
pub(crate) fn normalize_weight_vector_to_percent(weights: &[i32]) -> Vec<i32> {
    let mut out = vec![0; weights.len()];
    let sum: i32 = weights.iter().map(|&w| w.max(0)).sum();
    if sum <= 0 {
        return out;
    }
    let mut remainders = vec![0.; weights.len()];
    let mut assigned = 0;
    for (i, &w) in weights.iter().enumerate() {
        let exact = 100.0 * f64::from(w.max(0)) / f64::from(sum);
        out[i] = exact.floor() as i32;
        remainders[i] = exact - f64::from(out[i]);
        assigned += out[i];
    }
    for _ in 0..(100 - assigned).max(0) {
        let mut best_idx = 0;
        let mut best_rem = -1.0;
        for (i, &rem) in remainders.iter().enumerate() {
            if weights[i] > 0 && rem > best_rem {
                best_rem = rem;
                best_idx = i;
            }
        }
        out[best_idx] += 1;
        remainders[best_idx] = 0.0;
    }
    out
}

/// MixedFilament.cpp:966-987
fn normalize_gradient_component_weights(weights: &str, expected_components: usize) -> String {
    let normalized: Vec<String> = decode_gradient_component_weights(weights, expected_components).iter().map(i32::to_string).collect();
    normalized.join("/")
}

/// MixedFilament.cpp:989-1001
pub fn decode_gradient_component_weights(weights: &str, expected_components: usize) -> Vec<i32> {
    if expected_components == 0 {
        return Vec::new();
    }
    let parsed = parse_gradient_weight_tokens(weights);
    if parsed.len() != expected_components {
        return Vec::new();
    }
    let normalized = normalize_weight_vector_to_percent(&parsed);
    if normalized.iter().sum::<i32>() > 0 {
        normalized
    } else {
        Vec::new()
    }
}

/// MixedFilament.cpp:1003-1069
pub fn build_weighted_gradient_sequence(ids: &[u32], weights: &[i32]) -> Vec<u32> {
    if ids.is_empty() {
        return Vec::new();
    }
    let mut filtered: Vec<(u32, i32)> =
        ids.iter().enumerate().map(|(i, &id)| (id, weights.get(i).map_or(0, |&w| w.max(0)))).filter(|&(_, w)| w > 0).collect();
    if filtered.is_empty() {
        filtered = ids.iter().map(|&id| (id, 1)).collect();
    }

    let g = filtered.iter().fold(0, |g, &(_, c)| gcd(g, c.max(1)));
    if g > 1 {
        for (_, c) in &mut filtered {
            *c = (*c / g).max(1);
        }
    }

    let mut cycle: i32 = filtered.iter().map(|&(_, c)| c).sum();
    const MAX_CYCLE: i32 = 48;
    if cycle > MAX_CYCLE {
        let scale = f64::from(MAX_CYCLE) / f64::from(cycle);
        for (_, c) in &mut filtered {
            *c = ((f64::from(*c) * scale).round() as i32).max(1);
        }
        cycle = filtered.iter().map(|&(_, c)| c).sum();
        while cycle > MAX_CYCLE {
            // `std::max_element`: the first of the largest
            let largest = (1..filtered.len()).fold(0, |best, i| if filtered[i].1 > filtered[best].1 { i } else { best });
            if filtered[largest].1 <= 1 {
                break;
            }
            filtered[largest].1 -= 1;
            cycle -= 1;
        }
    }

    let mut sequence = Vec::with_capacity(cycle.max(0) as usize);
    let mut emitted = vec![0; filtered.len()];
    for pos in 0..cycle {
        let mut best_idx = 0;
        let mut best_score = -1e9;
        for (i, &(_, count)) in filtered.iter().enumerate() {
            let target = f64::from((pos + 1) * count) / f64::from(cycle);
            let score = target - f64::from(emitted[i]);
            if score > best_score {
                best_score = score;
                best_idx = i;
            }
        }
        emitted[best_idx] += 1;
        sequence.push(filtered[best_idx].0);
    }
    sequence
}

/// MixedFilament.cpp:1493-1511 `MixedFilamentManager::mixed_filament_reference_nozzle_mm`
pub fn mixed_filament_reference_nozzle_mm(component_a: u32, component_b: u32, nozzle_diameters: &[f64]) -> f64 {
    let samples: Vec<f64> = [component_a, component_b]
        .iter()
        .filter(|&&id| id >= 1 && id as usize <= nozzle_diameters.len())
        .map(|&id| nozzle_diameters[id as usize - 1].max(0.05))
        .collect();
    if samples.is_empty() {
        return 0.4;
    }
    samples.iter().fold(0.0, |sum, sample| sum + sample) / samples.len() as f64
}

/// MixedFilament.cpp:2238-2295 `MixedFilamentManager::normalize_manual_pattern`: empty for a pattern that is not valid
pub fn normalize_manual_pattern(pattern: &str) -> String {
    let bytes = pattern.as_bytes();
    let mut normalized = String::with_capacity(pattern.len());
    let mut group_has_content = false;
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            c @ b'1'..=b'9' => {
                normalized.push(char::from(c));
                group_has_content = true;
            }
            b',' => {
                if !group_has_content {
                    return String::new();
                }
                normalized.push(',');
                group_has_content = false;
            }
            b'[' => {
                let digits = bytes[i + 1..].iter().take_while(|c| c.is_ascii_digit()).count();
                let j = i + 1 + digits;
                if digits == 0 || bytes.get(j) != Some(&b']') {
                    return String::new();
                }
                let number = &pattern[i + 1..j];
                if digits > 2 || (digits > 1 && number.starts_with('0')) || number == "0" {
                    return String::new();
                }
                if digits == 1 {
                    normalized.push_str(number);
                } else {
                    normalized.push('[');
                    normalized.push_str(number);
                    normalized.push(']');
                }
                group_has_content = true;
                i = j;
            }
            _ => return String::new(),
        }
        i += 1;
    }
    if group_has_content {
        normalized
    } else {
        String::new()
    }
}

/// MixedFilament.cpp:2957-2961 `MixedFilamentManager::max_component_surface_offset_mm`
pub fn max_component_surface_offset_mm(reference_width_mm: f32) -> f32 {
    reference_width_mm.abs().max(0.05).clamp(0.01, 0.35)
}

/// MixedFilament.cpp:2323-2333: every layer from the first to the last
pub fn fill_continuous_layer_range(sorted_layers: &[i32]) -> Vec<i32> {
    match (sorted_layers.first(), sorted_layers.last()) {
        (Some(&first), Some(&last)) => (first..=last).collect(),
        _ => Vec::new(),
    }
}

/// MixedFilament.hpp:151-335 `class MixedFilamentManager`
#[derive(Debug, Clone, PartialEq)]
pub struct MixedFilamentManager {
    m_mixed: Vec<MixedFilament>,
    m_gradient_mode: i32,
    m_height_lower_bound: f32,
    m_height_upper_bound: f32,
    m_advanced_dithering: bool,
    m_next_stable_id: u64,
}

impl Default for MixedFilamentManager {
    fn default() -> Self {
        MixedFilamentManager {
            m_mixed: Vec::new(),
            m_gradient_mode: 0,
            m_height_lower_bound: 0.04,
            m_height_upper_bound: 0.16,
            m_advanced_dithering: false,
            m_next_stable_id: 1,
        }
    }
}

impl MixedFilamentManager {
    /// MixedFilament.cpp:1687-1700
    fn allocate_stable_id(&mut self) -> u64 {
        let stable_id = self.m_next_stable_id.max(1);
        self.m_next_stable_id = stable_id.wrapping_add(1);
        stable_id
    }

    /// MixedFilament.cpp:1702-1709
    fn normalize_stable_id(&mut self, stable_id: u64) -> u64 {
        if stable_id == 0 {
            return self.allocate_stable_id();
        }
        if stable_id >= self.m_next_stable_id {
            self.m_next_stable_id = stable_id.wrapping_add(1);
        }
        stable_id
    }

    /// MixedFilament.cpp:1711-1714
    pub fn set_auto_generate_enabled(enabled: bool) {
        MIXED_FILAMENT_AUTO_GENERATE_ENABLED.store(enabled, Ordering::Relaxed);
    }

    /// MixedFilament.cpp:1716-1719
    pub fn auto_generate_enabled() -> bool {
        MIXED_FILAMENT_AUTO_GENERATE_ENABLED.load(Ordering::Relaxed)
    }

    /// MixedFilament.cpp:1721-1785. Of the colours only their number counts here.
    pub fn auto_generate(&mut self, n: usize) {
        // Keep a copy of the old list so we can preserve user-modified ratios and
        // enabled flags and custom rows.
        let old = std::mem::take(&mut self.m_mixed);
        let mut custom_rows: Vec<MixedFilament> = Vec::with_capacity(old.len());
        let mut old_auto_rows: HashMap<u64, &MixedFilament> = HashMap::new();
        for prev in &old {
            if !prev.custom {
                old_auto_rows.entry(canonical_pair_key(prev.component_a, prev.component_b)).or_insert(prev);
                continue;
            }
            if prev.component_a == 0 || prev.component_b == 0 || prev.component_a as usize > n || prev.component_b as usize > n || prev.component_a == prev.component_b {
                continue;
            }
            custom_rows.push(MixedFilament { stable_id: self.normalize_stable_id(prev.stable_id), ..prev.clone() });
        }

        if n >= 2 && Self::auto_generate_enabled() {
            // Generate all C(N,2) pairwise combinations.
            for i in 0..n as u32 {
                for j in i + 1..n as u32 {
                    let mut mf = MixedFilament { component_a: i + 1, component_b: j + 1, origin_auto: true, ..MixedFilament::default() };
                    if let Some(prev) = old_auto_rows.get(&canonical_pair_key(mf.component_a, mf.component_b)) {
                        mf.deleted = prev.deleted;
                        mf.enabled = prev.enabled && !prev.deleted;
                        mf.stable_id = prev.stable_id;
                    }
                    mf.stable_id = self.normalize_stable_id(mf.stable_id);
                    self.m_mixed.push(mf);
                }
            }
        }
        self.m_mixed.append(&mut custom_rows);
    }

    /// MixedFilament.cpp:2227-2230
    pub fn clear_custom_entries(&mut self) {
        self.m_mixed.retain(|mf| !mf.custom);
    }

    /// MixedFilament.cpp:2302-2321
    pub fn apply_gradient_settings(&mut self, gradient_mode: i32, lower_bound: f32, upper_bound: f32, advanced_dithering: bool) {
        self.m_gradient_mode = i32::from(gradient_mode != 0);
        self.m_height_lower_bound = lower_bound.max(0.01);
        self.m_height_upper_bound = upper_bound.max(self.m_height_lower_bound);
        self.m_advanced_dithering = advanced_dithering;

        for mf in &mut self.m_mixed {
            disable_pointillism_mode(mf);
            if !mf.custom {
                mf.ratio_a = 1;
                mf.ratio_b = 1;
                continue;
            }
            compute_gradient_ratios(mf, self.m_gradient_mode, self.m_height_lower_bound, self.m_height_upper_bound);
        }
    }

    /// MixedFilament.cpp:2335-2373
    pub fn serialize_custom_entries(&mut self) -> String {
        use libslic3r::locales_utils::float_to_string_decimal_point;
        // MixedFilament.cpp:245-255 `format_surface_offset_token`
        let surface_offset = |value: f32| {
            let out = float_to_string_decimal_point(f64::from(clamp_surface_offset(value)), 4);
            let out = out.trim_end_matches('0').trim_end_matches('.');
            if out == "-0" || out.is_empty() { "0".to_owned() } else { out.to_owned() }
        };
        let mut rows = Vec::with_capacity(self.m_mixed.len());
        for i in 0..self.m_mixed.len() {
            disable_pointillism_mode(&mut self.m_mixed[i]);
            self.m_mixed[i].stable_id = self.normalize_stable_id(self.m_mixed[i].stable_id);
            let mf = &self.m_mixed[i];
            let ids = normalize_gradient_component_ids(&mf.gradient_component_ids);
            let weights = normalize_gradient_component_weights(&mf.gradient_component_weights, decode_gradient_component_ids(&ids, 0).len());
            let mut row = format!(
                "{},{},{},{},{},{},g{ids},w{weights},m{},z{},xa{},xb{},d{},o{},u{}",
                mf.component_a,
                mf.component_b,
                u8::from(mf.enabled),
                u8::from(mf.custom),
                mf.mix_b_percent.clamp(0, 100),
                u8::from(mf.pointillism_all_filaments),
                mf.distribution_mode.clamp(LAYER_CYCLE, SIMPLE),
                mf.local_z_max_sublayers.max(0),
                surface_offset(mf.component_a_surface_offset),
                surface_offset(mf.component_b_surface_offset),
                u8::from(mf.deleted),
                u8::from(mf.origin_auto),
                mf.stable_id,
            );
            if mf.ui_mode >= 0 {
                row += &format!(",cm{}", mf.ui_mode);
            }
            if mf.gradient_enabled {
                let text = |value: f32| float_to_string_decimal_point(f64::from(value), 4);
                row += &format!(",r1/{}/{}", text(mf.gradient_start), text(mf.gradient_end));
            }
            let pattern = normalize_manual_pattern(&mf.manual_pattern);
            if !pattern.is_empty() {
                row += &format!(",{pattern}");
            }
            rows.push(row);
        }
        rows.join(";")
    }

    /// MixedFilament.cpp:2375-2588. `n` is the number of colours, the physical filaments.
    pub fn load_custom_entries(&mut self, serialized: &str, n: usize) {
        if serialized.is_empty() || n < 2 {
            return;
        }
        let auto_rows: Vec<MixedFilament> = self.m_mixed.iter().filter(|mf| !mf.custom).cloned().collect();
        let pair_key = |mf: &MixedFilament| canonical_pair_key(mf.component_a, mf.component_b);

        let mut rebuilt: Vec<MixedFilament> = Vec::with_capacity(self.m_mixed.len() + 8);
        let mut consumed_auto_pairs: HashSet<u64> = HashSet::new();
        let mut used_stable_ids: HashSet<u64> = HashSet::new();
        let mut dedupe_stable_id = |this: &mut Self, stable_id: u64| {
            let stable_id = this.normalize_stable_id(stable_id);
            if used_stable_ids.insert(stable_id) {
                return stable_id;
            }
            let replacement = this.allocate_stable_id();
            used_stable_ids.insert(replacement);
            replacement
        };

        for row in serialized.split(';').filter(|row| !row.is_empty()) {
            let Some(RowDefinition { mf: read, mix_b_percent }) = parse_row_definition(row) else { continue };
            let (a, b) = (read.component_a, read.component_b);
            if a as usize > n || b as usize > n || a == b {
                continue;
            }
            if mixed_filament_references_exceed_physical(&read.gradient_component_ids, &read.manual_pattern, n) {
                continue;
            }

            let mut mf = read.clone();
            if !read.custom {
                let key = canonical_pair_key(a, b);
                if consumed_auto_pairs.contains(&key) {
                    continue;
                }
                let Some(auto_row) = auto_rows.iter().find(|mf| pair_key(mf) == key) else { continue };
                consumed_auto_pairs.insert(key);
                mf.component_a = a.min(b);
                mf.component_b = a.max(b);
                mf.stable_id = if read.stable_id != 0 { read.stable_id } else { auto_row.stable_id };
                mf.ratio_a = auto_row.ratio_a;
                mf.ratio_b = auto_row.ratio_b;
                mf.origin_auto = true;
            }
            mf.stable_id = dedupe_stable_id(self, mf.stable_id);
            mf.gradient_component_ids = normalize_gradient_component_ids(&read.gradient_component_ids);
            mf.gradient_component_weights = normalize_gradient_component_weights(
                &read.gradient_component_weights,
                decode_gradient_component_ids(&mf.gradient_component_ids, 0).len(),
            );
            mf.manual_pattern = normalize_manual_pattern(&read.manual_pattern);
            mf.mix_b_percent = if mf.manual_pattern.is_empty() { mix_b_percent } else { mix_percent_from_normalized_pattern(&mf.manual_pattern) };
            if mf.deleted {
                mf.enabled = false;
            }
            disable_pointillism_mode(&mut mf);
            rebuilt.push(mf);
        }

        // Keep any newly generated auto rows that were not present in serialized
        // definitions and append them at the end to preserve existing virtual IDs.
        for mut mf in auto_rows {
            if consumed_auto_pairs.contains(&pair_key(&mf)) {
                continue;
            }
            (mf.component_a, mf.component_b) = (mf.component_a.min(mf.component_b), mf.component_a.max(mf.component_b));
            mf.stable_id = dedupe_stable_id(self, mf.stable_id);
            mf.origin_auto = true;
            rebuilt.push(mf);
        }
        self.m_mixed = rebuilt;
    }

    /// MixedFilament.hpp:223-226
    pub fn is_mixed(&self, filament_id: u32, num_physical: usize) -> bool {
        self.mixed_index_from_filament_id(filament_id, num_physical).is_some()
    }

    /// MixedFilament.cpp:2590-2660. The last argument of the C++, the object, is not read there.
    pub fn resolve(
        &self,
        filament_id: u32,
        num_physical: usize,
        layer_index: i32,
        layer_print_z: f32,
        layer_height: f32,
        force_height_weighted: bool,
    ) -> u32 {
        let Some(mf) = self.mixed_filament_from_id(filament_id, num_physical) else { return filament_id };

        // Manual pattern takes precedence when provided.
        // Tokens: '1'=>component_a, '2'=>component_b, '3'..'9'=>direct IDs,
        // with '/' delimited multi-digit tokens (e.g. /12/).
        if !mf.manual_pattern.is_empty() {
            let tokens = split_pattern_group_to_tokens(&flatten_manual_pattern_groups(&mf.manual_pattern));
            if let Some(token) = tokens.get(safe_mod(layer_index, tokens.len() as i32) as usize) {
                let resolved = physical_filament_from_token(token, mf, num_physical);
                if resolved >= 1 && resolved as usize <= num_physical {
                    return resolved;
                }
            }
            return mf.component_a;
        }

        let use_simple_mode = mf.distribution_mode == SIMPLE;
        let gradient_ids = decode_gradient_component_ids(&mf.gradient_component_ids, num_physical);
        if !use_simple_mode && gradient_ids.len() >= 3 {
            let mut gradient_weights = decode_gradient_component_weights(&mf.gradient_component_weights, gradient_ids.len());
            if gradient_weights.is_empty() {
                gradient_weights = vec![1; gradient_ids.len()];
            }
            let gradient_sequence = build_weighted_gradient_sequence(&gradient_ids, &gradient_weights);
            if !gradient_sequence.is_empty() {
                return gradient_sequence[safe_mod(layer_index, gradient_sequence.len() as i32) as usize];
            }
        }

        // Height-weighted cadence can be forced by the local-Z planner. The
        // regular gradient height mode keeps historical behavior (custom rows).
        if force_height_weighted || (self.m_gradient_mode == 1 && mf.custom) {
            let (h_a, h_b) = compute_gradient_heights(mf, self.m_height_lower_bound, self.m_height_upper_bound);
            let cycle_h = (h_a + h_b).max(0.01);
            let z_anchor = if layer_height > 1e-6 { (-0.5f32).mul_add(layer_height, layer_print_z).max(0.) } else { layer_print_z.max(0.) };
            let mut phase = z_anchor % cycle_h;
            if phase < 0. {
                phase += cycle_h;
            }
            return if phase < h_a { mf.component_a } else { mf.component_b };
        }

        let cycle = mf.ratio_a + mf.ratio_b;
        if cycle <= 0 {
            return mf.component_a;
        }
        let component_b = if self.m_gradient_mode == 0 && self.m_advanced_dithering && mf.custom {
            use_component_b_advanced_dither(layer_index, mf.ratio_a, mf.ratio_b)
        } else {
            safe_mod(layer_index, cycle) >= mf.ratio_a
        };
        if component_b {
            mf.component_b
        } else {
            mf.component_a
        }
    }

    /// MixedFilament.cpp:2662-2694
    #[allow(clippy::too_many_arguments)]
    pub fn resolve_perimeter(
        &self,
        filament_id: u32,
        num_physical: usize,
        layer_index: i32,
        perimeter_index: i32,
        layer_print_z: f32,
        layer_height: f32,
        force_height_weighted: bool,
    ) -> u32 {
        let Some(mf) = self.mixed_filament_from_id(filament_id, num_physical) else { return filament_id };
        let pattern_groups = split_pattern_groups(&mf.manual_pattern);
        if let Some(last) = pattern_groups.len().checked_sub(1) {
            let tokens = split_pattern_group_to_tokens(&pattern_groups[(perimeter_index.max(0) as usize).min(last)]);
            if let Some(token) = tokens.get(safe_mod(layer_index, tokens.len() as i32) as usize) {
                let resolved = physical_filament_from_token(token, mf, num_physical);
                if resolved >= 1 && resolved as usize <= num_physical {
                    return resolved;
                }
            }
        }
        self.resolve(filament_id, num_physical, layer_index, layer_print_z, layer_height, force_height_weighted)
    }

    /// MixedFilament.cpp:2696-2731
    #[allow(clippy::too_many_arguments)]
    pub fn effective_painted_region_filament_id(
        &self,
        filament_id: u32,
        num_physical: usize,
        layer_index: i32,
        layer_print_z: f32,
        layer_height: f32,
        layer_height_a: f32,
        layer_height_b: f32,
        base_layer_height: f32,
    ) -> u32 {
        let Some(mf) = self.mixed_filament_from_id(filament_id, num_physical) else { return filament_id };
        if mf.distribution_mode == SAME_LAYER_POINTILLISME || normalize_manual_pattern(&mf.manual_pattern).contains(',') {
            return filament_id;
        }
        if !mf.custom && (layer_height_a > 0. || layer_height_b > 0.) {
            return self.layer_height_cycle(mf, layer_index, layer_height_a, layer_height_b, base_layer_height);
        }
        self.resolve(filament_id, num_physical, layer_index, layer_print_z, layer_height, false)
    }

    /// The cycle of an automatic row over the two layer heights of the components (MixedFilament.cpp:2718-2727 and
    /// GCode/ToolOrdering.cpp:57-68)
    pub(crate) fn layer_height_cycle(&self, mf: &MixedFilament, layer_index: i32, layer_height_a: f32, layer_height_b: f32, base_layer_height: f32) -> u32 {
        let safe_base = base_layer_height.max(0.01);
        let ratio = |height: f32| (((if height > 0. { height } else { safe_base }) / safe_base).round() as i32).max(1);
        let ratio_a = ratio(layer_height_a);
        if safe_mod(layer_index, ratio_a + ratio(layer_height_b)) < ratio_a {
            mf.component_a
        } else {
            mf.component_b
        }
    }

    /// MixedFilament.cpp:2733-2763
    pub fn component_surface_offset(
        &self,
        filament_id: u32,
        num_physical: usize,
        layer_index: i32,
        layer_print_z: f32,
        layer_height: f32,
        force_height_weighted: bool,
    ) -> f32 {
        let Some(mixed_row) = self.mixed_filament_from_id(filament_id, num_physical) else { return 0. };
        if mixed_row.distribution_mode == SAME_LAYER_POINTILLISME || normalize_manual_pattern(&mixed_row.manual_pattern).contains(',') {
            return 0.;
        }
        let resolved = self.resolve(filament_id, num_physical, layer_index, layer_print_z, layer_height, force_height_weighted);
        let signed_bias = canonical_signed_bias_value(mixed_row.component_a_surface_offset, mixed_row.component_b_surface_offset);
        if f64::from(signed_bias) > EPSILON && resolved == mixed_row.component_b {
            return signed_bias;
        }
        if f64::from(signed_bias) < -EPSILON && resolved == mixed_row.component_a {
            return -signed_bias;
        }
        0.
    }

    /// MixedFilament.cpp:2765-2805
    pub fn ordered_perimeter_extruders(
        &self,
        filament_id: u32,
        num_physical: usize,
        layer_index: i32,
        layer_print_z: f32,
        layer_height: f32,
        force_height_weighted: bool,
    ) -> Vec<u32> {
        let Some(mf) = self.mixed_filament_from_id(filament_id, num_physical) else { return vec![filament_id] };
        let mut ordered: Vec<u32> = Vec::new();
        for group_idx in 0..split_pattern_groups(&mf.manual_pattern).len() {
            let resolved = self.resolve_perimeter(
                filament_id,
                num_physical,
                layer_index,
                group_idx as i32,
                layer_print_z,
                layer_height,
                force_height_weighted,
            );
            if resolved >= 1 && resolved as usize <= num_physical && !ordered.contains(&resolved) {
                ordered.push(resolved);
            }
        }
        if ordered.is_empty() {
            ordered.push(self.resolve(filament_id, num_physical, layer_index, layer_print_z, layer_height, force_height_weighted));
        }
        ordered
    }

    /// MixedFilament.cpp:2807-2822: the row of a virtual filament, counted over the rows in use
    pub fn mixed_index_from_filament_id(&self, filament_id: u32, num_physical: usize) -> Option<usize> {
        let enabled_virtual_idx = (filament_id as usize).checked_sub(num_physical + 1)?;
        self.m_mixed.iter().enumerate().filter(|(_, mf)| mf.enabled && !mf.deleted).nth(enabled_virtual_idx).map(|(i, _)| i)
    }

    /// MixedFilament.cpp:2824-2828
    pub fn mixed_filament_from_id(&self, filament_id: u32, num_physical: usize) -> Option<&MixedFilament> {
        self.mixed_index_from_filament_id(filament_id, num_physical).map(|i| &self.m_mixed[i])
    }

    /// MixedFilament.hpp:305
    pub fn mixed_filaments(&self) -> &[MixedFilament] {
        &self.m_mixed
    }

    /// MixedFilament.cpp:3016-3023
    pub fn enabled_count(&self) -> usize {
        self.m_mixed.iter().filter(|mf| mf.enabled && !mf.deleted).count()
    }

    /// MixedFilament.hpp:310
    pub fn total_filaments(&self, num_physical: usize) -> usize {
        num_physical + self.enabled_count()
    }

    /// The bounds of the heights of a sublayer (`m_height_lower_bound`, `m_height_upper_bound`)
    pub fn height_bounds(&self) -> (f32, f32) {
        (self.m_height_lower_bound, self.m_height_upper_bound)
    }
}

/// PrintApply.cpp:1393-1454, the part of `Print::apply` that fills `Print::m_mixed_filament_mgr` from the full configuration
pub fn mixed_filament_manager_from_config(config: &DynamicPrintConfig) -> MixedFilamentManager {
    let num_extruders = config.floats("filament_diameter").len();
    let mixed_height_lower = (config.float("mixed_filament_height_lower_bound") as f32).max(0.01);
    let mixed_height_upper = (config.float("mixed_filament_height_upper_bound") as f32).max(mixed_height_lower);
    let mut manager = MixedFilamentManager::default();
    manager.auto_generate(num_extruders);
    manager.load_custom_entries(config.string("mixed_filament_definitions"), num_extruders);
    manager.apply_gradient_settings(
        i32::from(config.boolean("mixed_filament_gradient_mode")),
        mixed_height_lower,
        mixed_height_upper,
        config.boolean("mixed_filament_advanced_dithering"),
    );
    manager
}

/// `Print::mixed_filament_manager()`: the manager of a configuration. The last ones are kept, because every step of a slice
/// asks for it.
pub fn mixed_filament_manager(config: &DynamicPrintConfig) -> Arc<MixedFilamentManager> {
    type Key = (String, usize, bool, bool, u64, u64, bool);
    static KEPT: Mutex<Vec<(Key, Arc<MixedFilamentManager>)>> = Mutex::new(Vec::new());
    let key: Key = (
        config.string("mixed_filament_definitions").to_string(),
        config.floats("filament_diameter").len(),
        config.boolean("mixed_filament_gradient_mode"),
        config.boolean("mixed_filament_advanced_dithering"),
        config.float("mixed_filament_height_lower_bound").to_bits(),
        config.float("mixed_filament_height_upper_bound").to_bits(),
        MixedFilamentManager::auto_generate_enabled(),
    );
    let mut kept = KEPT.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    if let Some((_, manager)) = kept.iter().find(|(kept_key, _)| *kept_key == key) {
        return manager.clone();
    }
    let manager = Arc::new(mixed_filament_manager_from_config(config));
    if kept.len() >= 8 {
        kept.remove(0);
    }
    kept.push((key, manager.clone()));
    manager
}

/// bbs_3mf.cpp:619-653 `max_supported_filament_id_from_project_config`: the highest filament an object of a project may
/// name, mixed ones included.
pub fn max_supported_filament_id_from_project_config(config: &DynamicPrintConfig) -> i32 {
    let strings = |key: &str| if config.option(key).is_some() { config.strings(key).len() } else { 0 };
    // bbs_3mf.cpp:607-617 `physical_filament_count_from_project_config`
    let physical_count = ["filament_colour", "default_filament_colour", "filament_settings_id", "filament_ids"]
        .into_iter()
        .map(strings)
        .find(|&count| count > 0)
        .unwrap_or_else(|| if config.option("nozzle_diameter").is_some() { config.floats("nozzle_diameter").len() } else { 0 });
    if physical_count == 0 {
        return i32::MAX;
    }
    let definitions = if config.option("mixed_filament_definitions").is_some() { config.string("mixed_filament_definitions") } else { "" };
    if physical_count < 2 || definitions.is_empty() {
        return physical_count as i32;
    }
    let mut mixed_mgr = MixedFilamentManager::default();
    mixed_mgr.auto_generate(physical_count);
    mixed_mgr.load_custom_entries(definitions, physical_count);
    mixed_mgr.total_filaments(physical_count) as i32
}
