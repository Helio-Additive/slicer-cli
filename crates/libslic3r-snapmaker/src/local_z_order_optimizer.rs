//! LocalZOrderOptimizer.hpp, and the order of the Local-Z passes of a layer: which filament comes next and which passes it
//! prints. The C++ has that order twice, where the prime tower is planned (Print.cpp:281-501) and where the passes are
//! written (GCode.cpp:6434-6716); both come to the same order, and here they share it.
//!
//! The C++ falls back to the order by height when no pass can go on. That cannot be: the first pass of a chain that is not
//! printed yet waits for nothing, and a pass without a filament is not in the list.

use crate::libslic3r::std_sort;
use crate::print_object_slice::local_z_plan::SubLayerPlan;
use libslic3r::libslic3r::EPSILON;

/// `LocalZWipeTowerPassRef` (Print.cpp:68-73) and `LocalZPassRef` (GCode.cpp:6287-6290)
pub struct PassRef<'p> {
    pub layer_to_print_idx: usize,
    pub plan: &'p SubLayerPlan,
    pub extruders: Vec<u32>,
}

/// GCode.cpp:6594-6597 `struct ScheduledPhase`: the passes one filament prints before the next tool change
#[derive(Debug, PartialEq)]
pub struct ScheduledPhase {
    pub extruder_id: u32,
    /// The height the tool change is given
    pub print_z: f64,
    /// The places of the passes in the list
    pub passes: Vec<usize>,
}

/// LocalZOrderOptimizer.hpp:17-39. The filaments are all different.
fn order_bucket_extruders(mut extruders: Vec<u32>, current_extruder: Option<u32>, preferred_last_extruder: Option<u32>) -> Vec<u32> {
    if let Some(current) = extruders.iter().position(|&id| Some(id) == current_extruder) {
        extruders.rotate_left(current);
    }
    if let Some(preferred) = extruders.iter().position(|&id| Some(id) == preferred_last_extruder).filter(|&preferred| preferred > 0) {
        extruders[preferred..].rotate_left(1);
    }
    extruders
}

/// The order the passes are listed in (Print.cpp:272-279, GCode.cpp:6337-6345).
pub fn sort_passes<'p, T>(passes: &mut [T], pass_of: impl Fn(&T) -> &PassRef<'p>) {
    passes.sort_by(|lhs, rhs| {
        let (lhs, rhs) = (pass_of(lhs), pass_of(rhs));
        let by_place = || (lhs.layer_to_print_idx, lhs.plan.pass_index).cmp(&(rhs.layer_to_print_idx, rhs.plan.pass_index));
        lhs.plan.print_z.total_cmp(&rhs.plan.print_z).then_with(by_place)
    });
}

/// The sorted passes in the order they are printed, after `start_extruder`.
pub fn schedule(passes: &[PassRef], start_extruder: Option<u32>) -> Vec<ScheduledPhase> {
    if passes.iter().all(|pass| pass.plan.dependency_group != 0) {
        schedule_chains(passes, start_extruder)
    } else {
        schedule_by_height(passes, start_extruder)
    }
}

/// `collect_toolchanges_legacy` (Print.cpp:281-332) and `emit_local_z_legacy` (GCode.cpp:6434-6510): the passes of one height
/// together, whatever object they belong to
fn schedule_by_height(passes: &[PassRef], start_extruder: Option<u32>) -> Vec<ScheduledPhase> {
    let group_end = |first: usize| {
        let same_height = |pass: &&PassRef| (passes[first].plan.print_z - pass.plan.print_z).abs() <= EPSILON;
        first + passes[first..].iter().take_while(same_height).count()
    };
    let extruders_of = |group: &[PassRef]| {
        let mut extruders: Vec<u32> = Vec::new();
        for &extruder_id in group.iter().flat_map(|pass| &pass.extruders) {
            if !extruders.contains(&extruder_id) {
                extruders.push(extruder_id);
            }
        }
        extruders
    };

    let mut phases = Vec::new();
    let mut active_extruder = start_extruder;
    let mut first = 0;
    while first < passes.len() {
        let end = group_end(first);
        let group_extruders = extruders_of(&passes[first..end]);
        let next_extruders = if end < passes.len() { extruders_of(&passes[end..group_end(end)]) } else { Vec::new() };
        let preferred_last_extruder = group_extruders.iter().copied().find(|id| next_extruders.contains(id));

        for extruder_id in order_bucket_extruders(group_extruders, active_extruder, preferred_last_extruder) {
            phases.push(ScheduledPhase {
                extruder_id,
                print_z: passes[first].plan.print_z,
                passes: (first..end).filter(|&pass| passes[pass].extruders.contains(&extruder_id)).collect(),
            });
            active_extruder = Some(extruder_id);
        }
        first = end;
    }
    phases
}

/// The passes of one mixed filament of one object are a chain, each printed after the one below it. The chains go on side by
/// side, with as few tool changes as that allows (Print.cpp:334-501, GCode.cpp:6520-6703).
fn schedule_chains(passes: &[PassRef], start_extruder: Option<u32>) -> Vec<ScheduledPhase> {
    let mut chains: Vec<((usize, usize), Vec<usize>)> = Vec::new();
    for (idx, pass) in passes.iter().enumerate() {
        let key = (pass.layer_to_print_idx, pass.plan.dependency_group);
        match chains.iter_mut().find(|(chain_key, _)| *chain_key == key) {
            Some((_, chain)) => chain.push(idx),
            None => chains.push((key, vec![idx])),
        }
    }
    let mut waits_for = vec![None; passes.len()];
    for (_, chain) in &mut chains {
        chain.sort_by_key(|&idx| passes[idx].plan.dependency_order);
        for pair in chain.windows(2) {
            waits_for[pair[1]] = Some(pair[0]);
        }
    }

    let mut remaining: Vec<Vec<u32>> = passes.iter().map(|pass| pass.extruders.clone()).collect();
    let mut active_extruder = start_extruder;
    let mut phases = Vec::new();
    loop {
        let ready: Vec<usize> = (0..passes.len())
            .filter(|&idx| !remaining[idx].is_empty() && waits_for[idx].is_none_or(|below: usize| remaining[below].is_empty()))
            .collect();
        let Some(extruder_id) = choose_ready_extruder(&remaining, &ready, active_extruder) else { return phases };

        let mut phase: Vec<usize> = ready.into_iter().filter(|&idx| remaining[idx].contains(&extruder_id)).collect();
        std_sort(&mut phase, |&lhs, &rhs| {
            let (lhs, rhs) = (&passes[lhs], &passes[rhs]);
            if (lhs.plan.print_z - rhs.plan.print_z).abs() > EPSILON {
                return lhs.plan.print_z < rhs.plan.print_z;
            }
            (lhs.layer_to_print_idx, lhs.plan.pass_index) < (rhs.layer_to_print_idx, rhs.plan.pass_index)
        });
        for &idx in &phase {
            remaining[idx].retain(|&id| id != extruder_id);
        }
        phases.push(ScheduledPhase { extruder_id, print_z: passes[phase[0]].plan.print_z, passes: phase });
        active_extruder = Some(extruder_id);
    }
}

/// GCode.cpp:6585-6630 `choose_ready_extruder`: the active filament if a pass is ready for it, else the one most of the ready
/// passes wait for, then the one most of all passes wait for, then the first.
fn choose_ready_extruder(remaining: &[Vec<u32>], ready: &[usize], active_extruder: Option<u32>) -> Option<u32> {
    let ready_count = |id: u32| ready.iter().filter(|&&idx| remaining[idx].contains(&id)).count();
    if let Some(active) = active_extruder.filter(|&active| ready_count(active) > 0) {
        return Some(active);
    }
    let future_count = |id: u32| remaining.iter().filter(|extruders| extruders.contains(&id)).count();
    ready.iter().flat_map(|&idx| &remaining[idx]).copied().max_by_key(|&id| (ready_count(id), future_count(id), std::cmp::Reverse(id)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plan(pass_index: usize, print_z: f64, dependency: (usize, usize)) -> SubLayerPlan {
        SubLayerPlan {
            pass_index,
            z_lo: 0.,
            print_z,
            flow_height: 0.1,
            dependency_group: dependency.0,
            dependency_order: dependency.1,
            painted_masks_by_extruder: Vec::new(),
        }
    }

    fn order(passes: &[(SubLayerPlan, &[u32])], start_extruder: Option<u32>) -> Vec<(u32, Vec<usize>)> {
        let mut refs: Vec<PassRef> =
            passes.iter().map(|(plan, extruders)| PassRef { layer_to_print_idx: 0, plan, extruders: extruders.to_vec() }).collect();
        sort_passes(&mut refs, |pass| pass);
        schedule(&refs, start_extruder).into_iter().map(|phase| (phase.extruder_id, phase.passes)).collect()
    }

    #[test]
    fn bucket_starts_with_the_current_and_ends_with_the_preferred_extruder() {
        assert_eq!(order_bucket_extruders(vec![0, 1, 2], Some(1), None), [1, 2, 0]);
        assert_eq!(order_bucket_extruders(vec![0, 1, 2], None, Some(1)), [0, 2, 1]);
        assert_eq!(order_bucket_extruders(vec![0, 1, 2], Some(1), Some(1)), [1, 2, 0]);
        assert_eq!(order_bucket_extruders(vec![0, 1, 2], Some(3), Some(3)), [0, 1, 2]);
    }

    #[test]
    fn passes_without_chains_go_by_height() {
        let passes = [(plan(0, 0.3, (0, 0)), &[0, 1][..]), (plan(1, 0.4, (0, 1)), &[0, 1][..])];
        assert_eq!(order(&passes, Some(1)), [(1, vec![0]), (0, vec![0]), (0, vec![1]), (1, vec![1])]);
    }

    #[test]
    fn chains_share_the_tool_changes() {
        // Two mixed filaments: 0 then 1, and 1 then 2.
        let passes = [
            (plan(0, 0.3, (1, 0)), &[0][..]),
            (plan(1, 0.3, (2, 0)), &[1][..]),
            (plan(2, 0.4, (1, 1)), &[1][..]),
            (plan(3, 0.4, (2, 1)), &[2][..]),
        ];
        assert_eq!(order(&passes, Some(2)), [(1, vec![1]), (0, vec![0]), (1, vec![2]), (2, vec![3])]);
        assert_eq!(order(&passes, Some(0)), [(0, vec![0]), (1, vec![1, 2]), (2, vec![3])]);
    }
}
