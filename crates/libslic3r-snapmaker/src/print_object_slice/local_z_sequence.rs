//! PrintObjectSlice.cpp:1620-1813 and 1886-2025: which filaments the passes of a mixed filament alternate between. The C++ has
//! these functions beside those of MixedFilament.cpp, and they do not give the same: the weights stay as they were written, and
//! a cycle that is too long is shortened in another way.

use super::mm_segmentation::local_z_eligible_mixed_row;
use crate::c_str::atoi;
use crate::mixed_filament::{decode_gradient_component_ids, gcd, MixedFilament, SIMPLE};

/// PrintObjectSlice.cpp:1620-1651 `static std::vector<int> decode_gradient_component_weights(const MixedFilament &mf, size_t
/// expected_components)`, and 1 for each component where it has no weights.
fn gradient_component_weights(mf: &MixedFilament, expected_components: usize) -> Vec<i32> {
    let weights: Vec<i32> = mf
        .gradient_component_weights
        .split(|c: char| !c.is_ascii_digit())
        .filter(|token| !token.is_empty())
        .map(atoi)
        .collect();
    if weights.len() == expected_components && weights.iter().any(|&weight| weight > 0) {
        weights
    } else {
        vec![1; expected_components]
    }
}

/// PrintObjectSlice.cpp:1653-1737
fn reduce_weight_counts_to_cycle_limit(counts: &mut Vec<i32>, cycle_limit: usize) {
    let total: i32 = counts.iter().sum();
    if cycle_limit == 0 || total <= 0 || total as usize <= cycle_limit {
        return;
    }

    let mut positive_indices: Vec<usize> = (0..counts.len()).filter(|&i| counts[i] > 0).collect();
    let mut reduced = vec![0; counts.len()];
    if cycle_limit < positive_indices.len() {
        positive_indices.sort_by_key(|&i| (std::cmp::Reverse(counts[i]), i));
        for &i in &positive_indices[..cycle_limit] {
            reduced[i] = 1;
        }
        *counts = reduced;
        return;
    }

    for &idx in &positive_indices {
        reduced[idx] = 1;
    }
    let remaining_slots = cycle_limit - positive_indices.len();
    let extra_counts: Vec<i32> = counts.iter().map(|&count| (count - 1).max(0)).collect();
    let total_extras: i32 = extra_counts.iter().sum();
    if remaining_slots == 0 || total_extras <= 0 {
        *counts = reduced;
        return;
    }

    positive_indices.retain(|&idx| extra_counts[idx] != 0);
    let mut remainders = vec![-1.0; counts.len()];
    let mut assigned_slots = 0;
    for &idx in &positive_indices {
        let exact = remaining_slots as f64 * extra_counts[idx] as f64 / total_extras as f64;
        let assigned = exact.floor();
        reduced[idx] += assigned as i32;
        assigned_slots += assigned as usize;
        remainders[idx] = exact - assigned;
    }

    for _ in 0..remaining_slots.saturating_sub(assigned_slots) {
        let mut best: Option<usize> = None;
        let mut best_remainder = -1.0;
        let mut best_extra = -1;
        for &idx in &positive_indices {
            let similar = (remainders[idx] - best_remainder).abs() <= 1e-9;
            if remainders[idx] > best_remainder
                || (similar && extra_counts[idx] > best_extra)
                || (similar && extra_counts[idx] == best_extra && best.is_none_or(|best| idx < best))
            {
                best = Some(idx);
                best_remainder = remainders[idx];
                best_extra = extra_counts[idx];
            }
        }
        let Some(best) = best else { break };
        reduced[best] += 1;
        remainders[best] = -1.0;
    }
    *counts = reduced;
}

/// PrintObjectSlice.cpp:1739-1813, with `max_cycle_limit` 0 for none
fn build_weighted_gradient_sequence(weights: &[i32], max_cycle_limit: usize) -> Vec<usize> {
    let mut counts: Vec<i32> = weights.iter().map(|&weight| weight.max(0)).collect();
    if counts.iter().all(|&count| count == 0) {
        counts.fill(1);
    }

    let g = counts.iter().filter(|&&count| count > 0).fold(0, |g, &count| gcd(g, count));
    if g > 1 {
        for count in &mut counts {
            *count /= g;
        }
    }

    const MAX_CYCLE: usize = 48;
    let effective_cycle_limit = if max_cycle_limit > 0 { MAX_CYCLE.min(max_cycle_limit) } else { MAX_CYCLE };
    reduce_weight_counts_to_cycle_limit(&mut counts, effective_cycle_limit);

    let total: i32 = counts.iter().sum();
    let mut emitted = vec![0; counts.len()];
    (0..total)
        .map(|pos| {
            let mut best_idx = 0;
            let mut best_score = -1e9;
            for (i, &count) in counts.iter().enumerate().filter(|&(_, &count)| count > 0) {
                let target = (pos + 1) as f64 * count as f64 / total as f64;
                let score = target - emitted[i] as f64;
                if score > best_score {
                    best_score = score;
                    best_idx = i;
                }
            }
            emitted[best_idx] += 1;
            best_idx
        })
        .collect()
}

/// PrintObjectSlice.cpp:1897-1918: the components of a mixed filament of three or more, and their weights
pub fn local_z_direct_multicolor_row(mf: &MixedFilament, num_physical: usize) -> Option<(Vec<u32>, Vec<i32>)> {
    if !local_z_eligible_mixed_row(mf) {
        return None;
    }
    let ids = decode_gradient_component_ids(&mf.gradient_component_ids, num_physical);
    if ids.len() < 3 {
        return None;
    }
    let weights = gradient_component_weights(mf, ids.len());
    Some((ids, weights))
}

/// PrintObjectSlice.cpp:1920-1933 `struct LocalZActivePair`: the two filaments the passes of a layer alternate between. It comes
/// from the cycle of pairs of its row where the row has one.
#[derive(Clone, Copy)]
pub struct LocalZActivePair {
    pub component_a: u32,
    pub component_b: u32,
    pub mix_b_percent: i32,
}

impl LocalZActivePair {
    pub fn valid_pair(&self, num_physical: usize) -> bool {
        let physical = 1..=num_physical;
        physical.contains(&(self.component_a as usize)) && physical.contains(&(self.component_b as usize)) && self.component_a != self.component_b
    }
}

/// PrintObjectSlice.cpp:1954-1975
fn local_z_pair_option(component_a: u32, component_b: u32, weight_a: i32, weight_b: i32) -> LocalZActivePair {
    let pair_total = (weight_a + weight_b).max(1);
    let mix_b_percent = ((100.0 * weight_b as f64 / pair_total as f64).round() as i32).clamp(1, 99);
    LocalZActivePair { component_a, component_b, mix_b_percent }
}

/// PrintObjectSlice.cpp:1977-2025: the pairs a mixed filament of three or more components goes through, one per layer
pub fn build_local_z_pair_cycle_for_row(mf: &MixedFilament, num_physical: usize) -> Vec<LocalZActivePair> {
    if !mf.enabled || num_physical == 0 || mf.distribution_mode == SIMPLE {
        return Vec::new();
    }
    let ids = decode_gradient_component_ids(&mf.gradient_component_ids, num_physical);
    if ids.len() < 3 {
        return Vec::new();
    }
    let weights = gradient_component_weights(mf, ids.len());

    let pairs: &[(usize, usize)] = if ids.len() >= 4 { &[(0, 1), (2, 3)] } else { &[(0, 1), (0, 2), (1, 2)] };
    let pair_weights: Vec<i32> = pairs.iter().map(|&(a, b)| (weights[a] + weights[b]).max(1)).collect();

    let max_pair_layers = if mf.local_z_max_sublayers >= 2 { (mf.local_z_max_sublayers as usize / 2).max(1) } else { 0 };
    build_weighted_gradient_sequence(&pair_weights, max_pair_layers)
        .into_iter()
        .map(|pair| {
            let (a, b) = pairs[pair];
            local_z_pair_option(ids[a], ids[b], weights[a], weights[b])
        })
        .collect()
}
