//! PrintObjectSlice.cpp:1223-1589 and 2027-2189: how a layer that a mixed filament prints is divided into passes of their own
//! height, and which filament prints each.

use crate::mixed_filament::MixedFilament;
use libslic3r::libslic3r::EPSILON;

/// `const double lo = std::max<double>(0.01, lower_bound); const double hi = std::max<double>(lo, upper_bound);`
fn bounds(lower_bound: f64, upper_bound: f64) -> (f64, f64) {
    let lo = lower_bound.max(0.01);
    (lo, upper_bound.max(lo))
}

/// `size_t(std::max<double>(least, std::ceil((base_height - EPSILON) / hi)))`
fn fewest_passes(base_height: f64, hi: f64, least: f64) -> usize {
    ((base_height - EPSILON) / hi).ceil().max(least) as usize
}

/// `size_t(std::max<double>(least, std::floor((base_height + EPSILON) / lo)))`
fn most_passes(base_height: f64, lo: f64, least: f64) -> usize {
    ((base_height + EPSILON) / lo).floor().max(least) as usize
}

/// PrintObjectSlice.cpp:1223-1262
fn fit_pass_heights_to_interval(passes: &mut [f64], base_height: f64, lo: f64, hi: f64) -> bool {
    let Some(&last) = passes.last().filter(|_| base_height > EPSILON) else { return false };

    let sum = passes.iter().fold(0.0, |sum, h| sum + h);
    let mut delta = base_height - sum;

    let within = |h: f64| h >= lo - EPSILON && h <= hi + EPSILON;
    if delta.abs() > EPSILON {
        if within(last + delta) {
            passes[passes.len() - 1] += delta;
            delta = 0.0;
        } else if delta > 0.0 {
            for h in passes.iter_mut().rev() {
                if delta <= EPSILON {
                    break;
                }
                let room = hi - *h;
                if room <= EPSILON {
                    continue;
                }
                let take = room.min(delta);
                *h += take;
                delta -= take;
            }
        } else {
            for h in passes.iter_mut().rev() {
                if delta >= -EPSILON {
                    break;
                }
                let room = *h - lo;
                if room <= EPSILON {
                    continue;
                }
                let take = room.min(-delta);
                *h -= take;
                delta += take;
            }
        }
    }

    delta.abs() <= 1e-6 && passes.iter().all(|&h| within(h))
}

/// PrintObjectSlice.cpp:1264-1277
pub fn sanitize_local_z_pass_heights(passes: &mut [f64], base_height: f64, lower_bound: f64, upper_bound: f64) -> bool {
    if passes.is_empty() || base_height <= EPSILON {
        return false;
    }
    let (lo, hi) = bounds(lower_bound, upper_bound);
    for h in passes.iter_mut() {
        *h = if h.is_finite() { h.clamp(lo, hi) } else { lo };
    }
    fit_pass_heights_to_interval(passes, base_height, lo, hi)
}

/// PrintObjectSlice.cpp:1279-1322, with `max_passes_limit` 0 for none
pub fn build_uniform_local_z_pass_heights(base_height: f64, lo: f64, hi: f64, max_passes_limit: usize) -> Vec<f64> {
    if base_height <= EPSILON {
        return Vec::new();
    }

    let min_passes = fewest_passes(base_height, hi, 1.0);
    let max_passes = most_passes(base_height, lo, 1.0);
    let mut pass_count = min_passes;

    if max_passes >= min_passes {
        let target_step: f64 = 0.5 * (lo + hi);
        let target_passes = (base_height / target_step.max(EPSILON)).round().max(1.0) as usize;
        pass_count = target_passes.clamp(min_passes, max_passes);
    }
    if max_passes_limit > 0 {
        pass_count = pass_count.min(max_passes_limit);
    }
    if pass_count == 1 && base_height >= 2.0 * lo - EPSILON && max_passes >= 2 {
        pass_count = 2;
    }
    if pass_count <= 1 {
        return vec![base_height];
    }

    let mut out = vec![base_height / pass_count as f64; pass_count];
    // Keep the accumulated numeric error at the very top of the interval.
    let accumulated = out[..pass_count - 1].iter().fold(0.0, |sum, h| sum + h);
    out[pass_count - 1] = (base_height - accumulated).max(EPSILON);
    out
}

/// PrintObjectSlice.cpp:1324-1344
fn build_uniform_local_z_pass_heights_exact(base_height: f64, lower_bound: f64, upper_bound: f64, pass_count: usize) -> Vec<f64> {
    if base_height <= EPSILON || pass_count == 0 {
        return Vec::new();
    }
    let (lo, hi) = bounds(lower_bound, upper_bound);
    if pass_count == 1 {
        return vec![base_height];
    }
    let count = pass_count as f64;
    if count * lo > base_height + EPSILON || count * hi < base_height - EPSILON {
        return Vec::new();
    }
    let mut out = vec![base_height / count; pass_count];
    if fit_pass_heights_to_interval(&mut out, base_height, lo, hi) {
        out
    } else {
        Vec::new()
    }
}

/// PrintObjectSlice.cpp:1346-1356: the heights of component a and b
pub fn compute_local_z_gradient_component_heights(mix_b_percent: i32, lower_bound: f64, upper_bound: f64) -> (f64, f64) {
    let pct_b = mix_b_percent.clamp(0, 100) as f64 / 100.0;
    let pct_a = 1.0 - pct_b;
    let (lo, hi) = bounds(lower_bound, upper_bound);
    if crate::pin_e8f1aa0!("LOCAL_Z") {
        // Preserve the requested ratio at the target cycle height. The pass planner
        // applies the height bounds later; adding lo to each component biases the mix toward 50/50.
        return (pct_a * (lo + hi), pct_b * (lo + hi));
    }
    (pct_a.mul_add(hi - lo, lo), pct_b.mul_add(hi - lo, lo))
}

/// PrintObjectSlice.cpp:1358-1386
pub fn choose_local_z_start_with_component_a(pass_heights: &[f64], expected_h_a: f64, expected_h_b: f64, cadence_index: i32) -> bool {
    let (mut err_ab, mut err_ba) = (0.0, 0.0);
    for (pass_i, &pass_height) in pass_heights.iter().enumerate() {
        let (expected_ab, expected_ba) = if pass_i % 2 == 0 { (expected_h_a, expected_h_b) } else { (expected_h_b, expected_h_a) };
        err_ab += (pass_height - expected_ab).abs();
        err_ba += (pass_height - expected_ba).abs();
    }
    if crate::pin_e8f1aa0!("LOCAL_Z") {
        // PrintObjectSlice.cpp:1383-1395. Match component fractions, since fitting to the nominal layer can change
        // the absolute pass heights. Absolute errors can tie and swap unequal components.
        let total_height = pass_heights.iter().fold(0.0, |sum, height| sum + height);
        let even_height = pass_heights.iter().step_by(2).fold(0.0, |sum, height| sum + height);
        let ratio_a = expected_h_a / f64::max(EPSILON, expected_h_a + expected_h_b);
        let ratio_even = even_height / f64::max(EPSILON, total_height);
        err_ab = (ratio_even - ratio_a).abs();
        err_ba = ((1.0 - ratio_even) - ratio_a).abs();
    }

    if err_ab + 1e-6 < err_ba {
        return true;
    }
    if err_ba + 1e-6 < err_ab {
        return false;
    }

    // When the requested component heights are equal (for example 50/50), either A/B or B/A is numerically identical. Preserve
    // the existing row cadence so equal-split layers keep the normal local-Z A/B/A/B sequence instead of flipping AB|BA between
    // nominal layers.
    if (expected_h_a - expected_h_b).abs() <= 1e-6 {
        return cadence_index % 2 == 0;
    }
    expected_h_a >= expected_h_b
}

/// PrintObjectSlice.cpp:1388-1506
pub fn build_local_z_alternating_pass_heights(
    base_height: f64,
    lower_bound: f64,
    upper_bound: f64,
    gradient_h_a: f64,
    gradient_h_b: f64,
    max_passes_limit: usize,
) -> Vec<f64> {
    if base_height <= EPSILON {
        return Vec::new();
    }
    let (lo, hi) = bounds(lower_bound, upper_bound);
    if base_height < 2.0 * lo - EPSILON {
        return vec![base_height];
    }

    let cycle_h = (gradient_h_a + gradient_h_b).max(EPSILON);
    let ratio_a = (gradient_h_a / cycle_h).clamp(0.0, 1.0);

    let mut min_passes = fewest_passes(base_height, hi, 2.0);
    min_passes += min_passes % 2;
    let mut max_passes = most_passes(base_height, lo, 2.0);
    max_passes -= max_passes % 2;
    if max_passes_limit > 0 {
        let capped_limit = max_passes_limit.max(2);
        max_passes = max_passes.min(capped_limit - capped_limit % 2);
    }
    if max_passes < 2 {
        return build_uniform_local_z_pass_heights(base_height, lo, hi, max_passes_limit);
    }
    min_passes = min_passes.min(max_passes).max(2);
    min_passes += min_passes % 2;
    if min_passes > max_passes {
        return build_uniform_local_z_pass_heights(base_height, lo, hi, max_passes_limit);
    }

    let target_step: f64 = 0.5 * (lo + hi);
    let mut target_passes = (base_height / target_step.max(EPSILON)).round().max(2.0) as usize;
    if target_passes % 2 != 0 {
        let round_up = if target_passes < max_passes { target_passes + 1 } else { max_passes };
        let round_down = if target_passes > min_passes { target_passes - 1 } else { min_passes };
        target_passes = if round_up > max_passes {
            round_down
        } else if round_down < min_passes {
            round_up
        } else {
            // The distances are unsigned numbers in the C++.
            let up_dist = round_up.wrapping_sub(target_passes);
            let down_dist = target_passes.wrapping_sub(round_down);
            if up_dist <= down_dist {
                round_up
            } else {
                round_down
            }
        };
    }
    target_passes = target_passes.clamp(min_passes, max_passes);

    struct Best {
        passes: Vec<f64>,
        ratio_error: f64,
        pass_distance: usize,
        max_height: f64,
        pass_count: usize,
    }
    let mut best: Option<Best> = None;

    for pass_count in (min_passes..=max_passes).step_by(2) {
        let pair_count = pass_count / 2;
        let pair_h = base_height / pair_count as f64;

        let h_a_min = lo.max(pair_h - hi);
        let h_a_max = hi.min(pair_h - lo);
        if h_a_min > h_a_max + EPSILON {
            continue;
        }

        let h_a = clamp(pair_h * ratio_a, h_a_min, h_a_max);
        let h_b = pair_h - h_a;

        let mut out = [h_a, h_b].repeat(pair_count);
        if !fit_pass_heights_to_interval(&mut out, base_height, lo, hi) {
            continue;
        }

        let ratio_actual = if h_a + h_b > EPSILON { h_a / (h_a + h_b) } else { 0.5 };
        let ratio_error = (ratio_actual - ratio_a).abs();
        let pass_distance = pass_count.abs_diff(target_passes);
        let max_height = h_a.max(h_b);

        let better = best.as_ref().is_none_or(|best| {
            let similar_ratio = (ratio_error - best.ratio_error).abs() <= 1e-6;
            let similar_distance = similar_ratio && pass_distance == best.pass_distance;
            let similar_max_height = similar_distance && (max_height - best.max_height).abs() <= 1e-6;
            ratio_error + 1e-6 < best.ratio_error
                || (similar_ratio && pass_distance < best.pass_distance)
                || (similar_distance && max_height + 1e-6 < best.max_height)
                || (similar_max_height && pass_count > best.pass_count)
        });
        if better {
            best = Some(Best { passes: out, ratio_error, pass_distance, max_height, pass_count });
        }
    }

    match best {
        Some(best) => best.passes,
        None => build_uniform_local_z_pass_heights(base_height, lo, hi, max_passes_limit),
    }
}

/// `std::clamp`, which takes bounds that are the wrong way round by less than EPSILON.
fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo
    } else if hi < v {
        hi
    } else {
        v
    }
}

/// PrintObjectSlice.cpp:1508-1537
pub fn build_local_z_two_pass_heights(base_height: f64, lower_bound: f64, upper_bound: f64, gradient_h_a: f64, gradient_h_b: f64) -> Vec<f64> {
    if base_height <= EPSILON {
        return Vec::new();
    }
    let (lo, hi) = bounds(lower_bound, upper_bound);
    if base_height < 2.0 * lo - EPSILON || base_height > 2.0 * hi + EPSILON {
        return vec![base_height];
    }

    let cycle_h = (gradient_h_a + gradient_h_b).max(EPSILON);
    let ratio_a = (gradient_h_a / cycle_h).clamp(0.0, 1.0);

    let h_a_min = lo.max(base_height - hi);
    let h_a_max = hi.min(base_height - lo);
    if h_a_min > h_a_max + EPSILON {
        return vec![base_height];
    }

    let h_a = clamp(base_height * ratio_a, h_a_min, h_a_max);
    let mut out = vec![h_a, base_height - h_a];
    if !fit_pass_heights_to_interval(&mut out, base_height, lo, hi) {
        return vec![base_height];
    }
    out
}

/// PrintObjectSlice.cpp:1539-1589, with `max_passes_limit` 0: its callers set none
pub fn build_local_z_pass_heights(base_height: f64, lower_bound: f64, upper_bound: f64, preferred_a: f64, preferred_b: f64) -> Vec<f64> {
    if base_height <= EPSILON {
        return Vec::new();
    }
    let (lo, hi) = bounds(lower_bound, upper_bound);

    let cadence_unit: Vec<f64> = [preferred_a, preferred_b].into_iter().filter(|&h| h > EPSILON).map(|h| h.clamp(lo, hi)).collect();
    if !cadence_unit.is_empty() {
        let mut out = Vec::new();
        let mut z_used = 0.0;
        let mut idx = 0;
        while z_used + cadence_unit[idx] < base_height - EPSILON && out.len() < 100000 {
            out.push(cadence_unit[idx]);
            z_used += cadence_unit[idx];
            idx = (idx + 1) % cadence_unit.len();
        }

        let remainder = base_height - z_used;
        if remainder > EPSILON {
            out.push(remainder);
        }
        if fit_pass_heights_to_interval(&mut out, base_height, lo, hi) {
            return out;
        }
    }
    build_uniform_local_z_pass_heights(base_height, lo, hi, 0)
}

/// PrintObjectSlice.cpp:2027-2110
pub fn build_local_z_direct_multicolor_pass_heights(
    mf: &MixedFilament,
    component_weights: &[i32],
    base_height: f64,
    lower_bound: f64,
    upper_bound: f64,
    component_count: usize,
) -> Vec<f64> {
    if base_height <= EPSILON || component_count == 0 {
        return Vec::new();
    }
    let (lo, hi) = bounds(lower_bound, upper_bound);
    let min_passes = fewest_passes(base_height, hi, 1.0);
    let max_passes = most_passes(base_height, lo, 1.0);

    let mut positive_weights: Vec<i32> = component_weights.iter().copied().filter(|&weight| weight > 0).collect();
    if positive_weights.is_empty() {
        positive_weights = vec![1; component_count];
    }

    let total_weight = positive_weights.iter().sum::<i32>().max(1);
    let component_targets: Vec<f64> = positive_weights.iter().map(|&weight| base_height * weight as f64 / total_weight as f64).collect();
    let ideal_passes: usize = component_targets.iter().map(|&target| fewest_passes(target, hi, 1.0)).sum();

    let mut pass_limit = max_passes;
    if mf.local_z_max_sublayers >= 2 {
        pass_limit = pass_limit.min(mf.local_z_max_sublayers as usize);
    }
    pass_limit = pass_limit.max(min_passes);

    let desired_passes = component_targets.len().max(ideal_passes).clamp(min_passes, pass_limit);

    let mut bins = component_targets;
    while bins.len() > desired_passes {
        bins.sort_by(f64::total_cmp);
        let merged = bins[0] + bins[1];
        bins.drain(..2);
        bins.push(merged);
    }

    while bins.len() < desired_passes {
        // `std::max_element`: the first of the largest
        let Some(largest) = (0..bins.len()).reduce(|best, i| if bins[best] < bins[i] { i } else { best }) else { break };
        let value = bins[largest];
        if value < 2.0 * lo - EPSILON {
            break;
        }
        let first = clamp(value * 0.5, lo, value - lo);
        let second = value - first;
        if first < lo - EPSILON || second < lo - EPSILON {
            break;
        }
        bins[largest] = first;
        bins.push(second);
    }

    if bins.is_empty() {
        return build_uniform_local_z_pass_heights(base_height, lo, hi, desired_passes);
    }

    bins.sort_by(|a, b| b.total_cmp(a));
    for value in &mut bins {
        *value = value.clamp(lo, hi);
    }
    if fit_pass_heights_to_interval(&mut bins, base_height, lo, hi) {
        return bins;
    }

    (min_passes..=desired_passes)
        .rev()
        .map(|pass_count| build_uniform_local_z_pass_heights_exact(base_height, lower_bound, upper_bound, pass_count))
        .find(|exact| !exact.is_empty())
        .unwrap_or_else(|| build_uniform_local_z_pass_heights(base_height, lo, hi, desired_passes))
}

/// PrintObjectSlice.cpp:2112-2189: the filament of each pass. `carry_error_mm` is what each component is short of after the
/// layers before.
pub fn build_local_z_direct_multicolor_sequence(
    component_ids: &[u32],
    component_weights: &[i32],
    pass_heights: &[f64],
    carry_error_mm: &mut Vec<f64>,
) -> Vec<u32> {
    if component_ids.is_empty() || pass_heights.is_empty() {
        return Vec::new();
    }

    let mut filtered: Vec<(u32, i32)> = component_ids
        .iter()
        .enumerate()
        .map(|(idx, &id)| (id, component_weights.get(idx).map_or(0, |&weight| weight.max(0))))
        .filter(|&(_, weight)| weight > 0)
        .collect();
    if filtered.is_empty() {
        filtered = component_ids.iter().map(|&id| (id, 1)).collect();
    }

    if carry_error_mm.len() != filtered.len() {
        *carry_error_mm = vec![0.0; filtered.len()];
    }

    let total_height = pass_heights.iter().fold(0.0, |sum, h| sum + h);
    let total_weight = filtered.iter().map(|&(_, weight)| weight).sum::<i32>().max(1);
    let desired_heights: Vec<f64> = filtered
        .iter()
        .zip(&*carry_error_mm)
        .map(|(&(_, weight), carry)| total_height * weight as f64 / total_weight as f64 + carry)
        .collect();

    let mut assigned_heights = vec![0.0; filtered.len()];
    let mut sequence = Vec::with_capacity(pass_heights.len());
    let mut previous_choice = None;
    for &pass_height in pass_heights {
        let mut best_idx = 0;
        let mut best_score = f64::NEG_INFINITY;
        let mut best_need = f64::NEG_INFINITY;
        for idx in 0..filtered.len() {
            let remaining_need = desired_heights[idx] - assigned_heights[idx];
            let score = if previous_choice == Some(idx) { (-0.35f64).mul_add(pass_height, remaining_need) } else { remaining_need };

            if score > best_score + 1e-9
                || ((score - best_score).abs() <= 1e-9
                    && (remaining_need > best_need + 1e-9
                        || ((remaining_need - best_need).abs() <= 1e-9 && filtered[idx].0 < filtered[best_idx].0)))
            {
                best_idx = idx;
                best_score = score;
                best_need = remaining_need;
            }
        }

        assigned_heights[best_idx] += pass_height;
        previous_choice = Some(best_idx);
        sequence.push(filtered[best_idx].0);
    }

    for (idx, carry) in carry_error_mm.iter_mut().enumerate() {
        *carry = desired_heights[idx] - assigned_heights[idx];
    }
    let error_sum = carry_error_mm.iter().fold(0.0, |sum, carry| sum + carry);
    if error_sum.abs() > 1e-9 {
        let correction = error_sum / carry_error_mm.len() as f64;
        for value in carry_error_mm.iter_mut() {
            *value -= correction;
        }
    }
    sequence
}
