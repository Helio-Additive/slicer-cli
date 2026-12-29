//! OrcaSlicer's `IMEXHelpers.cpp`: printers with two or more independent carriages (IDEX and its kin). What the slice, its
//! checks and the G-code ask for; the ghosts, the pickers and the legend of the desktop app are not here.

use crate::g_code::MAXIMUM_EXTRUDER_NUMBER;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::geometry::Vec2d;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::c_str::stoi;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::{BTreeMap, BTreeSet};

/// IMEXHelpers.cpp:63-70 `int imex_physical_heater_for(bool is_imex, const ConfigOptionInts& pem, int logical_id)`
pub fn imex_physical_heater_for(is_imex: bool, pem: &[i32], logical_id: i32) -> i32 {
    if !is_imex || logical_id < 0 || logical_id >= pem.len() as i32 {
        return logical_id;
    }
    pem[logical_id as usize]
}

/// IMEXHelpers.hpp:29 `kImexPrimaryMode`: no parallel printing is in effect.
pub const IMEX_PRIMARY_MODE: &str = "primary";

/// IMEXHelpers.cpp:50-61 `int imex_pem_tool_for(int filament_id, const std::string& parallel_mode, const ConfigOptionInts& pem)`
pub fn imex_pem_tool_for(filament_id: i32, parallel_mode: &str, pem: &[i32]) -> i32 {
    let imex_parallel = !parallel_mode.is_empty() && parallel_mode != IMEX_PRIMARY_MODE;
    if !imex_parallel || filament_id < 0 || filament_id >= pem.len() as i32 {
        return -1;
    }
    pem[filament_id as usize]
}

/// IMEXHelpers.cpp:72-77 `bool imex_suppresses_bare_toolchange(const std::string& parallel_mode, unsigned int toolchange_count)`
pub fn imex_suppresses_bare_toolchange(parallel_mode: &str, toolchange_count: u32) -> bool {
    toolchange_count <= 1 && !parallel_mode.is_empty() && parallel_mode != IMEX_PRIMARY_MODE
}

/// Whether a mode prints with more than one carriage at once.
pub fn is_parallel_mode(parallel_mode: &str) -> bool {
    !parallel_mode.is_empty() && parallel_mode != IMEX_PRIMARY_MODE
}

/// IMEXHelpers.hpp `enum class ImexRole`: Primary prints the sliced paths, Copy and Mirror repeat them in a zone of their own,
/// Span shares the Primary's zone and prints further colors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImexRole {
    Primary,
    Copy,
    Mirror,
    Span,
}

/// IMEXHelpers.cpp:34-39: every whitespace byte of the token goes.
fn strip_whitespace(token: &str) -> String {
    token.chars().filter(|c| !matches!(c, ' ' | '\t' | '\n' | '\r' | '\x0b' | '\x0c')).collect()
}

/// `std::getline(ss, token, ',')` with the whitespace gone and the empty tokens skipped.
fn tokens(list: &str) -> impl Iterator<Item = String> + '_ {
    list.split(',').map(strip_whitespace).filter(|token| !token.is_empty())
}

/// IMEXHelpers.cpp:294-301 `ImexRole imex_role_from_suffix(const std::string& suffix)`
fn imex_role_from_suffix(suffix: &str) -> ImexRole {
    match suffix {
        "P" => ImexRole::Primary,
        "M" => ImexRole::Mirror,
        "S" => ImexRole::Span,
        _ => ImexRole::Copy,
    }
}

/// IMEXHelpers.cpp:303-328 `parse_imex_active_tools(const std::string& active_tools_for_mode)`: the physical tools of a mode
/// with their roles. A bare token is Copy here; the rule that it is the Primary lives in [`imex_primary_tool_for_mode`].
pub fn parse_imex_active_tools(active_tools_for_mode: &str) -> Vec<(i32, ImexRole)> {
    let mut out = Vec::new();
    for token in tokens(active_tools_for_mode) {
        let (index, role) = match token.split_once(':') {
            Some((index, suffix)) => (index, imex_role_from_suffix(suffix)),
            None => (token.as_str(), ImexRole::Copy),
        };
        match stoi(index) {
            Some(phys) if phys >= 0 && phys < MAXIMUM_EXTRUDER_NUMBER as i32 => out.push((phys, role)),
            _ => {}
        }
    }
    out
}

/// IMEXHelpers.cpp:398-433 `int imex_primary_tool_for_mode(const std::string& active_tools_for_mode)`
pub fn imex_primary_tool_for_mode(active_tools_for_mode: &str) -> i32 {
    let mut first_bare = -1;
    for token in tokens(active_tools_for_mode) {
        let (index, suffix) = match token.split_once(':') {
            Some((index, suffix)) => (index, Some(suffix)),
            None => (token.as_str(), None),
        };
        let Some(idx) = stoi(index).filter(|&idx| idx >= 0) else { continue };
        match suffix {
            // Backwards-compat: a bare index is Primary.
            None => {
                if first_bare < 0 {
                    first_bare = idx;
                }
            }
            Some(suffix) if imex_role_from_suffix(suffix) == ImexRole::Primary => return idx,
            Some(_) => {}
        }
    }
    first_bare
}

/// IMEXHelpers.cpp:435-460 `std::map<int,int> parse_imex_head_filament_map(const std::string& s)`: the filament, counted from
/// 1, the plate gives a physical head.
pub fn parse_imex_head_filament_map(s: &str) -> BTreeMap<i32, i32> {
    let mut result = BTreeMap::new();
    for token in tokens(s) {
        let Some((phys, slot)) = token.split_once(':') else { continue };
        let (Some(phys), Some(slot)) = (stoi(phys), stoi(slot)) else { continue };
        let max = MAXIMUM_EXTRUDER_NUMBER as i32;
        if phys >= 0 && phys < max && slot >= 1 && slot <= max {
            result.insert(phys, slot);
        }
    }
    result
}

/// IMEXHelpers.cpp:187-198 `int first_filament_for_physical_head(const ConfigOptionInts& pem, int physical)`
fn first_filament_for_physical_head(pem: &[i32], physical: i32) -> i32 {
    if pem.is_empty() {
        return if physical == 0 { 0 } else { -1 }; // degenerate: treat as identity on head 0
    }
    pem.iter().position(|&head| head == physical).map_or(-1, |i| i as i32)
}

/// IMEXHelpers.cpp:537-558 `int resolve_filament_for_head(const std::map<int,int>& plate_map, const ConfigOptionInts& pem, int physical)`
pub fn resolve_filament_for_head(plate_map: &BTreeMap<i32, i32>, pem: &[i32], physical: i32) -> i32 {
    if let Some(&slot) = plate_map.get(&physical) {
        let zero_based = slot - 1;
        if zero_based >= 0 && zero_based < pem.len() as i32 {
            return zero_based;
        }
    }
    first_filament_for_physical_head(pem, physical)
}

/// IMEXHelpers.cpp:519-535 `imex_secondary_logical_slots(..)`
pub fn imex_secondary_logical_slots(active_physicals: &[i32], primary_physical: i32, plate_head_filament_map: &BTreeMap<i32, i32>, pem: &[i32]) -> Vec<i32> {
    let mut out = Vec::new();
    for &phys in active_physicals {
        if phys == primary_physical {
            continue;
        }
        let logical = resolve_filament_for_head(plate_head_filament_map, pem, phys);
        if logical >= 0 && !out.contains(&logical) {
            out.push(logical);
        }
    }
    out
}

/// `physical_extruder_map.values[logical]` where there is one, -1 where the map ends before it: `get_at()` would give the head
/// of the first slot.
pub fn physical_head_of(pem: &[i32], logical: u32) -> i32 {
    pem.get(logical as usize).copied().unwrap_or(-1)
}

/// IMEXHelpers.hpp `struct ImexMode`: a row of the printer's table of modes.
#[derive(Clone, Debug, Default)]
pub struct ImexMode {
    pub index: i32,
    pub active_tools: String,
    pub gcode: String,
}

/// IMEXHelpers.cpp:642-656 `ImexMode find_imex_mode(const ConfigBase& cfg, const std::string& name)`: a sibling list too short
/// for the row gives an empty text.
pub fn find_imex_mode(config: &DynamicPrintConfig, name: &str) -> Option<ImexMode> {
    let i = config.strings("imex_mode_names").iter().position(|mode| mode == name)?;
    let sibling = |key: &str| config.strings(key).get(i).cloned().unwrap_or_default();
    Some(ImexMode { index: i as i32, active_tools: sibling("imex_mode_active_tools"), gcode: sibling("imex_mode_gcodes") })
}

/// IMEXHelpers.hpp `struct ImexRouting`: where the filaments of a plate go in a parallel mode.
#[derive(Default)]
pub struct ImexRouting {
    pub active_tools: String,
    pub primary_phys: i32,
    pub routed_heads: BTreeSet<i32>,
    /// A declared primary, a populated map, and no used filament that reaches the primary.
    pub primary_unrouted: bool,
}

/// IMEXHelpers.cpp:472-517 `imex_resolve_routing(..)`, for a parallel mode. The used filaments are counted from 0 here.
pub fn imex_resolve_routing(config: &DynamicPrintConfig, parallel_mode: &str, used_filaments: &[u32], pem: &[i32]) -> ImexRouting {
    let active_tools = find_imex_mode(config, parallel_mode).map(|mode| mode.active_tools).unwrap_or_default();
    let primary_phys = imex_primary_tool_for_mode(&active_tools);
    let routed_heads: BTreeSet<i32> = used_filaments.iter().filter_map(|&slot| pem.get(slot as usize).copied()).collect();
    let primary_unrouted = primary_phys >= 0 && !pem.is_empty() && !routed_heads.contains(&primary_phys);
    ImexRouting { active_tools, primary_phys, routed_heads, primary_unrouted }
}

/// IMEXHelpers.cpp:79-185 `std::string imex_multicolor_block_reason(..)`: why the colors of a plate cannot be printed in its
/// parallel mode, empty where they can.
pub fn imex_multicolor_block_reason(parallel_mode: &str, active_tools: &str, tools_per_gantry: i32, used_filaments: &[u32], pem: &[i32]) -> String {
    // Not an IMEX parallel print -> nothing to validate here. Single-color prints have no toolchanges to constrain.
    if !is_parallel_mode(parallel_mode) || used_filaments.len() <= 1 {
        return String::new();
    }

    // MMU lane sharing detection: two or more used filaments routed to the same
    // physical head means a mid-print MMU swap on that head, which IMEX parallel
    // modes can't slave to the secondary gantry.
    let mut seen_physicals = BTreeSet::new();
    for phys in used_filaments.iter().filter_map(|&filament| pem.get(filament as usize)) {
        if !seen_physicals.insert(phys) {
            return "Multi-color prints in IDEX/IQEX parallel modes require each filament to have its own dedicated physical extruder. Two or more \
                    of the active filaments are routed to the same physical head via the printer's physical extruder map (an MMU/AFC manifold), \
                    which the slaved gantry cannot follow."
                .to_string();
        }
    }

    // Determine which physical head is the primary in this mode.
    let primary_physical = imex_primary_tool_for_mode(active_tools);
    if primary_physical < 0 {
        return "The active IDEX/IQEX mode does not define a primary tool, so multi-color printing cannot be scheduled. Open the printer \
                settings IDEX/IQEX Modes editor and assign a Primary role to one tool."
            .to_string();
    }

    // Walk the active tools once: collect the set of distinct gantries spanned by
    // the mode and check for an explicit Span marker on the primary's gantry.
    let tpg = tools_per_gantry.max(1);
    let primary_gantry = primary_physical / tpg;
    let tools = parse_imex_active_tools(active_tools);
    let active_gantries: BTreeSet<i32> = tools.iter().map(|(phys, _)| phys / tpg).collect();
    // Only the primary and its Span partners print the plate's colors; every other active head replays them.
    let mut color_heads = BTreeSet::from([primary_physical]);
    let spans = tools.iter().filter(|(phys, role)| phys / tpg == primary_gantry && *role == ImexRole::Span).map(|(phys, _)| *phys);
    let mut span_on_primary_gantry = false;
    for phys in spans {
        span_on_primary_gantry = true;
        color_heads.insert(phys);
    }

    // Single-gantry mode: there is no parallel printing happening, just a regular multi-tool single-gantry print.
    if active_gantries.len() < 2 {
        return "Multi-color in this mode isn't a parallel-print scenario \u{2014} all of the active tools sit on a single gantry, so there's \
                no second gantry being copied or mirrored to. Switch the plate to Primary mode for multi-color printing on a single gantry, or \
                define an IDEX/IQEX mode that includes tools on a second gantry."
            .to_string();
    }

    // Dual-gantry mode but no Span tool on the primary's gantry
    if !span_on_primary_gantry {
        return "Multi-color prints in IDEX/IQEX parallel modes require a Span tool on the primary's gantry \u{2014} without one, the mode \
                doesn't declare a within-gantry multicolor partner. Either reduce the print to a single filament, switch to Primary mode, or \
                open the printer settings IDEX/IQEX Modes editor and mark a tool on the primary's gantry as Span."
            .to_string();
    }
    for &filament in used_filaments {
        let phys = if pem.is_empty() { filament as i32 } else { physical_head_of(pem, filament) };
        if color_heads.contains(&phys) {
            continue;
        }
        let tools = color_heads.iter().map(|head| format!("T{}", head + 1)).collect::<Vec<_>>().join("/");
        let filament = filament + 1;
        // Filaments and heads are both numbered from 1 as the sidebar shows them; the map decides
        // which head a filament is on, so with MMU lanes the two numbers differ.
        if phys < 0 {
            return format!(
                "In this Span mode, colors are printed only by {tools}, but filament {filament} isn't routed to any tool. Use filaments routed \
                 to {tools}, or switch this plate to Primary mode."
            );
        }
        return format!(
            "In this Span mode, colors are printed only by {tools}, but filament {filament} is routed to T{}. Use filaments routed to {tools}, or \
             switch this plate to Primary mode.",
            phys + 1
        );
    }
    String::new()
}

/// IMEXHelpers.hpp `struct ImexGantryGroup`, what the zones read of it: the tool that stands for a gantry whose tools share one
/// zone.
pub struct ImexGantryGroup {
    pub representative_phys: i32,
    /// collapse this gantry to one ghost/zone
    pub aggregate: bool,
}

/// IMEXHelpers.cpp:344-396 `group_imex_active_tools_by_gantry(..)`: the gantries with an active tool, by their index.
pub fn group_imex_active_tools_by_gantry(active_tools: &str, tools_per_gantry: i32) -> BTreeMap<i32, ImexGantryGroup> {
    let tpg = tools_per_gantry.max(1);
    let primary = imex_primary_tool_for_mode(active_tools);
    if primary < 0 {
        return BTreeMap::new();
    }
    let primary_gantry = primary / tpg;
    let primary_col = primary % tpg;

    let mut by_gantry: BTreeMap<i32, Vec<(i32, ImexRole)>> = BTreeMap::new();
    let mut span_seen = false;
    for (phys, role) in parse_imex_active_tools(active_tools) {
        let g = phys / tpg;
        by_gantry.entry(g).or_default().push((phys, role));
        span_seen |= g == primary_gantry && role == ImexRole::Span;
    }
    by_gantry
        .into_iter()
        .map(|(g, tools)| {
            // Pick representative: column-paired to primary if active, else lowest phys.
            let paired_phys = g * tpg + primary_col;
            let lowest = tools.iter().min_by_key(|tool| tool.0).expect("a gantry of the map has a tool");
            let &(representative_phys, representative_role) = tools.iter().find(|tool| tool.0 == paired_phys).unwrap_or(lowest);
            // Aggregate iff Span is on primary's gantry, this is a non-primary gantry,
            // it has >=2 tools, and all those tools share the same role
            let same_role = tools.iter().all(|tool| tool.1 == representative_role);
            (g, ImexGantryGroup { representative_phys, aggregate: span_seen && g != primary_gantry && tools.len() >= 2 && same_role })
        })
        .collect()
}

/// IMEXHelpers.cpp:609-618 `Vec2d compute_imex_slice_offset(..)` of a printer whose firmware manages the zones.
pub fn compute_imex_slice_offset(parallel_mode: &str, primary_zone_box: Option<&BoundingBoxf>) -> Vec2d {
    match primary_zone_box {
        Some(zone) if is_parallel_mode(parallel_mode) => zone.center(),
        _ => Vec2d::new(0.0, 0.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_tools_of_a_mode_keep_their_roles() {
        assert_eq!(parse_imex_active_tools(" 0:P, 1:S ,2:M,3,x:C,-1:C"), vec![(0, ImexRole::Primary), (1, ImexRole::Span), (2, ImexRole::Mirror), (3, ImexRole::Copy)]);
        assert_eq!(imex_primary_tool_for_mode("1,0:C"), 1);
        assert_eq!(imex_primary_tool_for_mode("1,0:P"), 0);
        assert_eq!(imex_primary_tool_for_mode(""), -1);
    }

    #[test]
    fn a_head_takes_the_filament_of_the_plate_before_that_of_the_printer() {
        let plate = parse_imex_head_filament_map("1:3, 0:0,2:9");
        assert_eq!(plate, BTreeMap::from([(1, 3), (2, 9)]));
        assert_eq!(resolve_filament_for_head(&plate, &[0, 1, 2], 1), 2);
        assert_eq!(resolve_filament_for_head(&plate, &[0, 1, 2], 2), 2, "a filament past the map falls back to the printer's own");
        assert_eq!(resolve_filament_for_head(&plate, &[], 1), -1);
    }

    #[test]
    fn colors_need_a_span_tool_and_a_second_gantry() {
        let reason = |tools: &str, tpg: i32, used: &[u32]| imex_multicolor_block_reason("copy", tools, tpg, used, &[0, 1, 2, 3]);
        assert_eq!(reason("0:P,1:S,2:C,3:C", 2, &[0, 1]), "");
        assert!(reason("0:P,1:C", 2, &[0, 1]).starts_with("Multi-color in this mode isn't a parallel-print scenario"));
        assert!(reason("0:P,1:C,2:C,3:C", 2, &[0, 1]).starts_with("Multi-color prints in IDEX/IQEX parallel modes require a Span tool"));
        assert!(reason("0:P,1:S,2:C,3:C", 2, &[0, 2]).contains("only by T1/T2, but filament 3 is routed to T3."));
    }
}
