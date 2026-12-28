//! PrintObject.cpp 6136-6616 (7aff212): the warning about overhangs that the tree supports did not reach.

use super::PrintObject;
use crate::clipper_calls::{diff_ex, intersection_ex, offset, offset_ex, union_ex, union_ex_polygons};
use crate::clipper_utils::cpp::ClipClipperPolygons;
use crate::config::ConfigEnum;
use crate::extrusion_entity::{is_bridge, ExtrusionPath};
use crate::extrusion_entity_collection::{ExtrusionEntityCollection, ExtrusionEntityType};
use crate::flow::Flow;
use crate::gcode::wipe_tower::cfg_enum;
use crate::geometry::{BoundingBox, ExPolygon, ExPolygons, Polygons};
use crate::libslic3r::{scaled_epsilon, scaling_factor, EPSILON};
use crate::print::faithful as pf;
use crate::print_base::{SlicingNotificationType, StepWarning, WarningLevel};
use crate::print_config::config_def::is_tree;
use crate::print_config::enums::{SupportMaterialStyle, SupportType};
use crate::adaptive_layer_merge::{adaptive_layer_height_range, support_top_z_for_nozzle};
use crate::support::support_parameters::{config_flag_or_false, resolve_support_style, resolved_support_object_xy_distance};
use crate::support::tree_support::{cfg_bool, cfg_int, cx::overlaps_expolygons, get_extents_expolygons, OverhangType};
use crate::Result;

/// Overhang islands below this area are detection noise, or slivers a single branch tip covers anyway.
const MIN_REPORTED_OVERHANG_AREA_MM2: f64 = 3.;
/// A tree branch touches a flat overhang at a few points only, so an island counts as unsupported when there is essentially
/// nothing beneath it, not when the coverage is merely partial.
const MIN_SUPPORTED_OVERHANG_RATIO: f64 = 0.05;
/// How much uncovered overhang has to pile up across the object before the user is worth interrupting.
const MIN_TOTAL_UNCOVERED_AREA_MM2: f64 = 20.;

/// `get_extents(const ExPolygon &)`
fn get_extents(expoly: &ExPolygon) -> BoundingBox {
    BoundingBox::from_points(&expoly.contour.points)
}

/// `area(expolygon) * SCALING_FACTOR * SCALING_FACTOR`
fn area_mm2(expoly: &ExPolygon) -> f64 {
    expoly.area() * scaling_factor() * scaling_factor()
}

/// PrintObject.cpp 6150-6222 `PrintObject::collected_support_areas()`: the parts of a support layer near `roi`.
fn collected_support_areas(support_layer: &pf::SupportLayer, roi: &BoundingBox) -> ExPolygons {
    if !roi.is_defined() {
        return ExPolygons::new();
    }
    let append_overlapping = |dst: &mut ExPolygons, src: &[ExPolygon]| {
        for expoly in src {
            let bbox = get_extents(expoly);
            if bbox.is_defined() && roi.overlap(&bbox) {
                dst.push(expoly.clone());
            }
        }
    };

    // Always union every generated support area that still has geometry.
    let generated = [
        &support_layer.support_islands,
        &support_layer.base_areas,
        &support_layer.roof_areas,
        &support_layer.roof_1st_layer,
        &support_layer.floor_areas,
    ];
    if generated.iter().any(|areas| !areas.is_empty()) {
        let mut areas = ExPolygons::new();
        for src in generated {
            append_overlapping(&mut areas, src);
        }
        // Empty here means "no support near roi", not "no support at all", so the extrusion fallback below must not take over.
        return if areas.is_empty() { areas } else { union_ex(&areas[..]) };
    }

    // No area geometry at all: the generator left only extrusions behind.
    let fills = &support_layer.support_fills;
    if fills.empty() {
        return ExPolygons::new();
    }
    // Cheap rejection before rebuilding polygons: the box of the fill paths, larger by half of the widest spacing.
    let mut fill_points = Vec::new();
    fills.collect_points(&mut fill_points);
    let mut max_half_spacing = 0.;
    walk_fill_spacing(fills, &mut max_half_spacing);
    // `get_extents<true>`: a single vertical or horizontal line has a box too.
    let mut fill_bbox = BoundingBox::new();
    for point in &fill_points {
        fill_bbox.merge_point(*point);
    }
    fill_bbox.offset(max_half_spacing + scaled_epsilon());
    if !fill_bbox.is_defined() || !roi.overlap(&fill_bbox) {
        return ExPolygons::new();
    }
    let mut covered = Polygons::new();
    fills.polygons_covered_by_spacing(&mut covered, scaled_epsilon() as f32);
    let mut areas = ExPolygons::new();
    append_overlapping(&mut areas, &union_ex_polygons(&covered));
    areas
}

/// `walk_fill_spacing` of `collected_support_areas()`
fn walk_fill_spacing(collection: &ExtrusionEntityCollection, max_half_spacing: &mut f64) {
    let path_half_spacing = |path: &ExtrusionPath| {
        let flow = if is_bridge(path.role) { Flow::bridging_flow(path.width, 0.) } else { Flow::new(path.width, path.height, 0.).unwrap() };
        (0.5_f32 * flow.scaled_spacing() as f32) as f64
    };
    for entity in &collection.entities {
        let paths = match entity {
            ExtrusionEntityType::Collection(child) => {
                walk_fill_spacing(child, max_half_spacing);
                continue;
            }
            ExtrusionEntityType::Path(path) => std::slice::from_ref(path),
            ExtrusionEntityType::MultiPath(multi) => &multi.paths[..],
            ExtrusionEntityType::Loop(l) => &l.paths[..],
        };
        for path in paths {
            *max_half_spacing = max_half_spacing.max(path_half_spacing(path));
        }
    }
}

/// One overhang island worth reporting, with everything the passes need from it.
struct Island {
    coverage_area: ExPolygons,
    area_mm2: f64,
    /// Inflated by the support xy distance. Used only to reject support branches that cannot touch it.
    bbox: BoundingBox,
}

#[derive(Default)]
struct LayerWork {
    islands: Vec<Island>,
    /// Union of the island bounding boxes: the only part of the support that can cover this layer.
    roi: BoundingBox,
    /// Range into `support_zs` of the support layers sitting close enough below to count.
    support_begin: usize,
    support_end: usize,
}

impl LayerWork {
    /// `add_island` of pass 1
    fn add_island(&mut self, island: &ExPolygon, island_area: f64, coverage_offset: f32) {
        if island_area < MIN_REPORTED_OVERHANG_AREA_MM2 {
            return;
        }
        let coverage_area = if coverage_offset as f64 > scaled_epsilon() { offset_ex(island, coverage_offset) } else { vec![island.clone()] };
        let coverage_bbox = get_extents_expolygons(&coverage_area);
        if !coverage_bbox.is_defined() {
            return;
        }
        self.islands.push(Island { coverage_area, area_mm2: island_area, bbox: coverage_bbox });
        self.roi.merge(&coverage_bbox);
    }
}

/// PrintObject.cpp 1362-1366, after `_generate_support_material()`: the check of an engine that makes it.
///
/// Gate UNCOVERED_OVERHANGS (faithful). `=0`: nothing is said.
pub(crate) fn check_support_coverage(this: &pf::PrintObject, print: &pf::Print) -> Result<()> {
    if crate::engine::engine().tree_support_coverage_is_checked()
        && cfg_bool(this.config(), "enable_support")
        && is_tree(SupportType::from_int(cfg_enum(this.config(), "support_type")))
        && !print.base.base.get_no_check_flag()
        && crate::faithful_gate("UNCOVERED_OVERHANGS")
    {
        warn_uncovered_overhangs(this, print)?;
    }
    Ok(())
}

/// PrintObject.cpp 6231-6616 `PrintObject::warn_uncovered_overhangs()`: what the generator meant to cover
/// (`Layer::loverhangs_with_type`) against what it produced. The lines for the engine's log are not written.
fn warn_uncovered_overhangs(this: &pf::PrintObject, print: &pf::Print) -> Result<()> {
    let layers = &this.m_layers;
    let slicing_params = &this.m_slicing_params;
    // draw_circles() marks the support layers it left empty with a zero print_z and height, so only the layers that carry
    // geometry are indexed.
    let support_layers: Vec<&pf::SupportLayer> = this.m_support_layers.iter().filter(|support_layer| !(support_layer.layer.height < EPSILON)).collect();
    let support_zs: Vec<f64> = support_layers.iter().map(|support_layer| support_layer.layer.print_z).collect();

    // Multi-diameter top gaps follow the nozzle printing the overhang. Use the largest one here so every region gets a search
    // window wide enough for its gap and printable layer height.
    let mut search_top_z = slicing_params.gap_support_object;
    let mut search_max_layer_height = slicing_params.max_suport_layer_height.max(slicing_params.layer_height);
    let mut search_min_layer_height = slicing_params.min_layer_height;
    if print.uses_multiple_nozzle_diameters() {
        let mut max_nozzle = 0_f64;
        for region_id in 0..this.num_printing_regions() {
            let region = this.printing_region(region_id);
            let region = region.borrow();
            for key in ["wall_filament", "solid_infill_filament"] {
                max_nozzle = max_nozzle.max(pf::nozzle_diameter_for_filament(print.config(), cfg_int(region.config(), key) as u32) as f64);
            }
        }
        if max_nozzle > EPSILON {
            // A gap the user set is the one the support keeps, see TreeSupport::init_top_z_by_nozzle().
            if search_top_z > EPSILON && !this.support_top_z_fixed() {
                search_top_z = support_top_z_for_nozzle(max_nozzle) as f64;
            }
            let height_range = adaptive_layer_height_range(max_nozzle);
            search_max_layer_height = height_range.max_height;
            search_min_layer_height = height_range.min_height;
        }
    }
    let search_depth = search_top_z + search_max_layer_height + search_min_layer_height;
    let coverage_offset = (resolved_support_object_xy_distance(print.config(), this.config()) / scaling_factor()) as f32;

    // resolve_support_style() matches SupportParameters, including Default / Grid / Snug.
    let resolved_style = resolve_support_style(
        SupportMaterialStyle::from_int(cfg_enum(this.config(), "support_style")),
        SupportType::from_int(cfg_enum(this.config(), "support_type")),
        this.has_variable_layer_heights,
        slicing_params.soluble_interface,
        config_flag_or_false(print.config(), "heat_preserve_mode"),
        config_flag_or_false(print.config(), "enable_support_ring"),
        print.uses_multiple_nozzle_diameters(),
    );
    let hybrid_tree = resolved_style == SupportMaterialStyle::SmsTreeHybrid;

    // Pass 1: pick the islands worth reporting and the support window each layer has to look at.
    let work: Vec<LayerWork> = PrintObject::parallel_for(layers.len(), |layer_idx| {
        let layer = &layers[layer_idx];
        let mut w = LayerWork::default();
        // The island, its box, its area, and whether the band along the wall below is left out of it.
        let mut candidate_islands: Vec<(&ExPolygon, BoundingBox, f64, bool)> = Vec::new();
        let mut candidate_bbox = BoundingBox::new();
        for (island, kind) in &layer.loverhangs_with_type {
            // A difference can only reduce the area, so these islands cannot become reportable.
            let island_area = area_mm2(island);
            if island_area < MIN_REPORTED_OVERHANG_AREA_MM2 {
                continue;
            }
            let bbox = get_extents(island);
            if bbox.is_defined() {
                // A tip keeps the xy gap to the wall below, so that band of the overhang cannot take a branch. Sharp tails keep
                // their outline; hybrid trees lay contacts on big flat / thin plates.
                let is = |flags: u8| kind & flags as i32 != 0;
                let wall_band = !is(OverhangType::SHARP_TAIL.0) && !(hybrid_tree && is(OverhangType::BIG_FLAT.0 | OverhangType::THIN_PLATE.0));
                candidate_islands.push((island, bbox, island_area, wall_band));
                candidate_bbox.merge(&bbox);
            }
        }
        if candidate_islands.is_empty() {
            return Ok(w);
        }

        // Model material in the full search depth leaves no usable Z room and is removed from the requirement.
        let mut model_below = Polygons::new();
        let bottom_z = layer.bottom_z();
        let lowest_z = bottom_z - search_depth;
        let model_bbox = candidate_bbox.inflated(scaled_epsilon());
        for model_layer in layers[..layer_idx].iter().rev() {
            if model_layer.print_z < lowest_z - EPSILON {
                break;
            }
            model_below.extend(model_layer.lslices.clip_clipper_polygons_with_subject_bbox(&model_bbox, false));
        }
        let mut wall_band = Polygons::new();
        if let Some(lower_layer) = layer_idx.checked_sub(1).map(|lower| &layers[lower]) {
            let near = model_bbox.inflated((coverage_offset as i64) as f64 + scaled_epsilon());
            wall_band = offset(&lower_layer.lslices_extrudable.clip_clipper_polygons_with_subject_bbox(&near, false)[..], coverage_offset);
        }

        for (island, bbox, island_area, on_wall_band) in &candidate_islands {
            let near = bbox.inflated(scaled_epsilon());
            let mut model_near = model_below.clip_clipper_polygons_with_subject_bbox(&near, false);
            if *on_wall_band && !wall_band.is_empty() {
                model_near.extend(wall_band.clip_clipper_polygons_with_subject_bbox(&near, false));
            }
            if model_near.is_empty() {
                w.add_island(island, *island_area, coverage_offset);
            } else {
                for island in diff_ex(*island, &model_near[..]) {
                    w.add_island(&island, area_mm2(&island), coverage_offset);
                }
            }
        }
        if w.islands.is_empty() {
            return Ok(w);
        }
        w.support_end = support_zs.partition_point(|z| !(bottom_z + EPSILON < *z));
        w.support_begin = support_zs[..w.support_end].partition_point(|z| *z < bottom_z - search_depth);
        Ok(w)
    })?;

    // Pass 2: union each support layer once, and only the part overlapping the islands that will query it.
    let mut cached_rois: Vec<Option<BoundingBox>> = vec![None; support_zs.len()];
    for w in work.iter().filter(|w| !w.islands.is_empty()) {
        for roi in &mut cached_rois[w.support_begin..w.support_end] {
            roi.get_or_insert_with(BoundingBox::new).merge(&w.roi);
        }
    }
    let support_cache: Vec<ExPolygons> = PrintObject::parallel_for(support_zs.len(), |i| {
        Ok(cached_rois[i].as_ref().map(|roi| collected_support_areas(support_layers[i], roi)).unwrap_or_default())
    })?;

    // Pass 3: the coverage test itself. The places of the uncovered islands of each layer.
    let uncovered_islands: Vec<Vec<usize>> = PrintObject::parallel_for(layers.len(), |layer_idx| {
        let w = &work[layer_idx];
        if w.islands.is_empty() {
            return Ok(Vec::new());
        }
        // Each cached layer is already unioned, so a lone one is used as is and only several of them still have to be merged.
        let cached: Vec<&ExPolygons> = support_cache[w.support_begin..w.support_end].iter().filter(|cached| !cached.is_empty()).collect();
        let merged;
        let support_below: &[ExPolygon] = match cached[..] {
            [] => &[],
            [one] => one,
            _ => {
                let all: ExPolygons = cached.iter().flat_map(|cached| cached.iter().cloned()).collect();
                merged = union_ex(&all[..]);
                &merged
            }
        };
        let support_bboxes: Vec<BoundingBox> = support_below.iter().map(get_extents).collect();
        let is_uncovered = |island: &Island| {
            // Only the branches whose bounding box can touch this island.
            let clip: ExPolygons = support_below
                .iter()
                .zip(&support_bboxes)
                .filter(|(_, bbox)| bbox.is_defined() && island.bbox.overlap(bbox))
                .map(|(expoly, _)| expoly.clone())
                .collect();
            let mut covered_area = 0.;
            if !clip.is_empty() {
                let covered = intersection_ex(&island.coverage_area[..], &clip[..]);
                covered_area = covered.iter().fold(0., |sum, expoly| sum + expoly.area()) * scaling_factor() * scaling_factor();
            }
            covered_area < MIN_SUPPORTED_OVERHANG_RATIO * island.area_mm2
        };
        Ok((0..w.islands.len()).filter(|&island_idx| is_uncovered(&w.islands[island_idx])).collect())
    })?;

    let mut total_uncovered_area = 0.;
    let mut uncovered: Vec<(usize, &Island)> = Vec::new();
    for (layer_idx, places) in uncovered_islands.iter().enumerate() {
        let mut uncovered_area = 0.;
        for &island_idx in places {
            let island = &work[layer_idx].islands[island_idx];
            uncovered_area += island.area_mm2;
            uncovered.push((layer_idx, island));
        }
        total_uncovered_area += uncovered_area;
    }
    if total_uncovered_area < MIN_TOTAL_UNCOVERED_AREA_MM2 {
        return Ok(());
    }

    // Pass 4: one overhang spans many layers. Merge uncovered islands within one support gap in Z whose footprints touch, so the
    // warning counts regions instead of layers.
    let mut parent: Vec<usize> = (0..uncovered.len()).collect();
    fn find_root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    // Sorted by layer, so the scan back stops at the first island out of Z reach.
    for i in 0..uncovered.len() {
        let (layer_i, a) = uncovered[i];
        let reach_z = layers[layer_i].bottom_z() - search_depth - EPSILON;
        for j in (0..i).rev() {
            let (layer_j, b) = uncovered[j];
            if layer_j == layer_i {
                continue;
            }
            if layers[layer_j].print_z < reach_z {
                break;
            }
            let (ri, rj) = (find_root(&mut parent, i), find_root(&mut parent, j));
            if ri != rj && a.bbox.overlap(&b.bbox) && overlaps_expolygons(&a.coverage_area, &b.coverage_area) {
                parent[ri] = rj;
            }
        }
    }
    let regions = (0..parent.len()).filter(|&i| parent[i] == i).count();

    // Name build-plate-only only when the resolved style still walks drop_nodes.
    let classic_tree_drop = resolved_style != SupportMaterialStyle::SmsTreeOrganic;
    let name = &this.model_object(print).name;
    let (message_type, message) = if cfg_bool(this.config(), "support_on_build_plate_only") && classic_tree_drop {
        (
            SlicingNotificationType::SlicingSupportIncompleteOnBuildPlate,
            format!(
                "Unsupported overhangs were detected.\nModel \"{name}\" has {regions} overhang region(s). Because \"Support on build plate only\" is enabled, supports cannot grow down to the build plate. Try turning this option off."
            ),
        )
    } else {
        (
            SlicingNotificationType::SlicingSupportIncomplete,
            format!(
                "Unsupported overhangs were detected.\nModel \"{name}\" has {regions} overhang region(s) that could not get support. Try adjusting the support settings or re-orienting the object."
            ),
        )
    };
    print.m_step_warnings.add(StepWarning {
        message,
        message_type,
        warning_level: WarningLevel::NonCritical,
        step: pf::PrintObjectStep::posSupportMaterial as i32,
        object: Some(this.id()),
    });
    Ok(())
}
