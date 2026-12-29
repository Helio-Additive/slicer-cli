//! OrcaSlicer's `IMEXZones.cpp`: the zones of the bed in a parallel mode of independent carriages. Of the layout only the zone of
//! the primary tool reaches a slice (`Print::update_imex_slice_offset`); the zones of the copies, the strips a carriage must keep
//! out of and the centers of the ghosts are drawn and checked by the desktop app alone.

use crate::imex_helpers::{
    find_imex_mode, group_imex_active_tools_by_gantry, imex_primary_tool_for_mode, is_parallel_mode, parse_imex_active_tools, ImexRole,
};
use crate::print_config::enums::ImexToolLayout;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::config::ConfigEnum;
use libslic3r::geometry::Vec2d;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::{BTreeMap, BTreeSet};

/// IMEXZones.cpp:18-377 `ImexZoneLayout compute_imex_zone_layout(..)`: its `primary_zone_box`.
pub fn primary_zone_box(printer_cfg: &DynamicPrintConfig, active_mode: &str, bed_extents: &BoundingBoxf) -> Option<BoundingBoxf> {
    if !printer_cfg.boolean("is_imex") || !is_parallel_mode(active_mode) {
        return None;
    }

    // Grid dimensions and tool layout from printer config
    let n_cols = printer_cfg.int("imex_tools_per_gantry").max(1);
    let n_rows = printer_cfg.int("imex_gantry_count").max(1);

    // Which corner is T0? flip_x: col 0 is right(max-X); flip_y: row 0 is rear(max-Y)
    let layout = ImexToolLayout::from_int(printer_cfg.int("imex_tool_layout"));
    let flip_x = matches!(layout, ImexToolLayout::FrontRight | ImexToolLayout::RearRight);
    let flip_y = matches!(layout, ImexToolLayout::RearLeft | ImexToolLayout::RearRight);

    // Convert tool index to physical (col=X-index, row=Y-index), col/row 0 = min-X/min-Y
    let tool_to_phys = |idx: i32| {
        let (raw_col, raw_row) = (idx % n_cols, idx / n_cols);
        (if flip_x { n_cols - 1 - raw_col } else { raw_col }, if flip_y { n_rows - 1 - raw_row } else { raw_row })
    };

    if n_cols == 1 && n_rows == 1 {
        return None; // nothing to dim with a single zone
    }

    let active_tools = find_imex_mode(printer_cfg, active_mode).map(|mode| mode.active_tools).unwrap_or_default();

    // Which heads own a zone cell, and in what role. Only Primary / Copy / Mirror land in this map. A Span head shares the
    // primary's zone instead of owning one, and an extra Primary entry beyond the first is ignored.
    let primary = imex_primary_tool_for_mode(&active_tools);
    if primary < 0 || primary >= n_rows * n_cols {
        // No Primary landed inside the grid: this plate has no IMEX zones.
        return None;
    }
    let mut zone_roles = BTreeMap::from([(primary, ImexRole::Primary)]);
    for (phys_idx, role) in parse_imex_active_tools(&active_tools) {
        if phys_idx < n_rows * n_cols && phys_idx != primary && matches!(role, ImexRole::Copy | ImexRole::Mirror) {
            zone_roles.insert(phys_idx, role);
        }
    }
    let (pri_col, pri_row) = tool_to_phys(primary);

    // Per-gantry grouping drives Span-based aggregation: a gantry whose tools share one role is one cell at the primary's column.
    let group_by_gantry = group_imex_active_tools_by_gantry(&active_tools, n_cols);
    let mut all_secondary = BTreeSet::new();
    for &idx in zone_roles.keys().filter(|&&idx| idx != primary) {
        let (c, r) = tool_to_phys(idx);
        match group_by_gantry.get(&(idx / n_cols)) {
            Some(group) if group.aggregate => {
                // Only the representative contributes a cell; its column is the primary's.
                if idx == group.representative_phys {
                    all_secondary.insert((pri_col, r));
                }
            }
            _ => {
                all_secondary.insert((c, r));
            }
        }
    }

    let (x_min, x_max) = (bed_extents.min.x, bed_extents.max.x);
    let (y_min, y_max) = (bed_extents.min.y, bed_extents.max.y);

    // Zone sizing is based on ACTIVE tool count per axis, not total grid dimensions.
    // Inactive tools (absent from zone_roles) donate their bed share to active neighbors.
    let active_cols: BTreeSet<i32> = zone_roles.keys().map(|&idx| tool_to_phys(idx).0).collect();
    let active_rows: BTreeSet<i32> = zone_roles.keys().map(|&idx| tool_to_phys(idx).1).collect();
    let zone_w = (x_max - x_min) / active_cols.len() as f64;
    let zone_h = (y_max - y_min) / active_rows.len() as f64;

    // Zone index of the primary tool
    let pri_col_k = active_cols.iter().position(|&c| c == pri_col).unwrap_or(0) as f64;
    let pri_row_k = active_rows.iter().position(|&r| r == pri_row).unwrap_or(0) as f64;

    // Separation axes: row-sep = secondaries on a different gantry, col-sep = different column
    let has_row_sep = all_secondary.iter().any(|&(_, r)| r != pri_row);
    let has_col_sep = all_secondary.iter().any(|&(c, _)| c != pri_col);

    // Primary zone extent (the clear printable area):
    //   row-sep only -> full bed width x primary row's Y band
    //   col-sep only -> primary col's X band x full bed height
    //   both         -> primary quadrant
    let (x0, x1) = if has_col_sep { (pri_col_k.mul_add(zone_w, x_min), (pri_col_k + 1.0).mul_add(zone_w, x_min)) } else { (x_min, x_max) };
    let (y0, y1) = if has_row_sep { (pri_row_k.mul_add(zone_h, y_min), (pri_row_k + 1.0).mul_add(zone_h, y_min)) } else { (y_min, y_max) };
    Some(BoundingBoxf::new_from_points(Vec2d::new(x0, y0), Vec2d::new(x1, y1)))
}
