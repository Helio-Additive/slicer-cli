//! OrcaSlicer's MultiMaterialSegmentation.cpp: which filament prints what of the layers of an object painted with several
//! filaments, and where painted fuzzy skin goes.
//!
//! The graph of the colored contours is Bambu Studio's, in `libslic3r::multi_material_segmentation`. The preparation of the
//! slices, the projection of the painted triangles and the cut in depth are Snapmaker Orca's. What is here differs: each island
//! is segmented on its own, the surfaces are projected through the shells tile by tile, and the regions are merged by island.

use crate::clipper_utils::{
    clip_near, diff_ex_by_piece, intersection, intersection_ex, offset2_ex, offset_ex, opening_ex, tile_expolygons, to_polygons, union_ex,
    union_ex_polygons, ApplySafetyOffset, DEFAULT_MITER_LIMIT,
};
use crate::print::get_extruder_id;
use crate::print_region;
use libslic3r::edge_grid::Contour;
use libslic3r::ex_polygon::get_extents;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Point, Polygons};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{scaled_epsilon, scaling_factor};
use libslic3r::multi_material_segmentation::{
    build_graph, colorize_contours, extract_colored_segments, filter_sorted_painted_lines, has_layer_only_one_color,
    remove_multiple_edges_in_vertices, ColoredLine, PaintedLine,
};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::{Coord, Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::multi_material_segmentation::{
    cut_segmented_layers, edge_grids_of, merge_painted_surfaces, preprocess_slices, project_painted_surfaces, project_painted_triangles, scaled,
    scaled_f32,
};
use libslic3r_snapmaker::print::region_config;

/// The arguments of `segmentation_by_painting()` that depend on what is painted.
struct Segmentation<'a> {
    /// What `extract_facets_info` gives: the painted facets by state, after `trafo_sliced() * get_matrix()`.
    painted_submeshes: &'a [(u8, indexed_triangle_set)],
    num_facets_states: usize,
    segmentation_max_width: f32,
    segmentation_interlocking_depth: f32,
    segmentation_interlocking_beam: bool,
    include_top_and_bottom_layers: bool,
}

/// MultiMaterialSegmentation.cpp:2470-2482 `std::vector<std::vector<ExPolygons>> multi_material_segmentation_by_painting(const
/// PrintObject &print_object, const std::function<void()> &throw_on_cancel_callback)`: `[layer][filament]`, the filaments
/// counted from 0.
pub fn multi_material_segmentation_by_painting(print_object: &PrintObject) -> Result<Vec<Vec<ExPolygons>>> {
    let config = print_object.config().engine_options.get();
    segmentation_by_painting(
        print_object,
        &Segmentation {
            painted_submeshes: &print_object.painted_submeshes,
            // apply_mm_segmentation() reads one entry per filament_diameter, and filament_colour can be shorter.
            num_facets_states: print_object.print_config.engine_options.get().floats("filament_diameter").len() + 1,
            segmentation_max_width: config.float("mmu_segmented_region_max_width") as f32,
            segmentation_interlocking_depth: config.float("mmu_segmented_region_interlocking_depth") as f32,
            segmentation_interlocking_beam: config.boolean("interlocking_beam"),
            include_top_and_bottom_layers: true,
        },
    )
}

/// MultiMaterialSegmentation.cpp:2485-2503 `std::vector<std::vector<ExPolygons>> fuzzy_skin_segmentation_by_painting(const
/// PrintObject &print_object, const std::function<void()> &throw_on_cancel_callback)`: what is painted of each layer.
pub fn fuzzy_skin_segmentation_by_painting(print_object: &PrintObject) -> Result<Vec<ExPolygons>> {
    let Some(painted) = &print_object.fuzzy_skin_submesh else {
        return Ok(vec![ExPolygons::new(); print_object.layers().len()]);
    };
    // Because we apply fuzzy skin just on external perimeters, we limit the depth of fuzzy skin
    // by the maximal extrusion width of external perimeters.
    let layer_height = print_object.config().engine_options.get().float("layer_height");
    let mut max_external_perimeter_width = 0f32;
    for region in (0..print_object.num_printing_regions()).filter_map(|region_id| print_object.printing_region(region_id)) {
        let flow = print_region::flow(&print_object.print_config, print_object.config(), region.config(), FlowRole::ExternalPerimeter, layer_height, false)
            .map_err(Error::Slicing)?;
        max_external_perimeter_width = max_external_perimeter_width.max(flow.width() as f32);
    }
    let segmentation = segmentation_by_painting(
        print_object,
        &Segmentation {
            painted_submeshes: &[(1, painted.clone())],
            num_facets_states: 2, // Unpainted facets and facets painted with fuzzy skin.
            segmentation_max_width: max_external_perimeter_width,
            segmentation_interlocking_depth: 0.,
            segmentation_interlocking_beam: false,
            include_top_and_bottom_layers: false,
        },
    )?;
    Ok(segmentation.into_iter().map(|mut states| states.swap_remove(0)).collect())
}

/// MultiMaterialSegmentation.cpp:2187-2467 `segmentation_by_painting()`.
fn segmentation_by_painting(print_object: &PrintObject, segmentation: &Segmentation<'_>) -> Result<Vec<Vec<ExPolygons>>> {
    let layers = print_object.layers();
    let num_facets_states = segmentation.num_facets_states;

    // Merge all regions and remove small holes
    let input_expolygons = preprocess_slices(layers)?;
    let edge_grids = edge_grids_of(layers, &input_expolygons);
    // The layers were sliced in this frame (belt rotation, remap and Z lift included), and it already centers the object.
    let painted_lines =
        project_painted_triangles(layers, Point::new(0, 0), segmentation.painted_submeshes, num_facets_states, &input_expolygons, &edge_grids);

    let mut segmented_regions = PrintObject::parallel_for(layers.len(), |layer_idx| {
        if painted_lines[layer_idx].is_empty() {
            return Ok(vec![ExPolygons::new(); num_facets_states]);
        }
        let contours = edge_grids[layer_idx].contours();
        let post_processed_painted_lines = post_process_painted_lines(contours, painted_lines[layer_idx].clone());
        let color_poly = colorize_contours(contours, &post_processed_painted_lines);
        Ok(segment_islands(layer_idx, &input_expolygons[layer_idx], &color_poly, num_facets_states))
    })?;

    if (segmentation.segmentation_max_width > 0. || segmentation.segmentation_interlocking_depth > 0.) && !segmentation.segmentation_interlocking_beam {
        cut_segmented_layers(
            &input_expolygons,
            &mut segmented_regions,
            scaled(segmentation.segmentation_max_width as f64),
            scaled(segmentation.segmentation_interlocking_depth as f64),
        )?;
    }

    // The first index is extruder number (includes default extruder), and the second one is layer number
    let top_and_bottom_layers = if segmentation.include_top_and_bottom_layers {
        segmentation_top_and_bottom_layers(print_object, &input_expolygons, num_facets_states)?
    } else {
        Vec::new()
    };
    PrintObject::parallel_for(layers.len(), |layer_idx| {
        let top_and_bottom: Vec<&ExPolygons> = top_and_bottom_layers.iter().map(|by_layer| &by_layer[layer_idx]).collect();
        Ok(merge_segmented_layer(&input_expolygons[layer_idx], &segmented_regions[layer_idx], &top_and_bottom, num_facets_states))
    })
}

/// MultiMaterialSegmentation.cpp:715-764 `post_process_painted_lines()`. The sort is a total order: two projections of the same
/// span from facets of different colours tie on every geometric key, and whichever sorts first wins the span in
/// `filter_painted_lines()`. The colour and the end points break such ties.
fn post_process_painted_lines(contours: &[Contour], mut painted_lines: Vec<PaintedLine>) -> Vec<Vec<PaintedLine>> {
    if painted_lines.is_empty() {
        return Vec::new();
    }
    let squared_norm = |v: Point| {
        let (x, y) = (v.x as f64, v.y as f64);
        x * x + y * y
    };
    painted_lines.sort_by(|first, second| {
        (first.contour_idx, first.line_idx).cmp(&(second.contour_idx, second.line_idx)).then_with(|| {
            let start_p = *contours[first.contour_idx].segment_start(first.line_idx);
            let dist = |line: &PaintedLine| squared_norm(line.projected_line.a - start_p);
            let len = |line: &PaintedLine| squared_norm(line.projected_line.b - line.projected_line.a);
            dist(first)
                .total_cmp(&dist(second))
                .then_with(|| len(first).total_cmp(&len(second)))
                .then_with(|| first.color.cmp(&second.color))
                .then_with(|| first.projected_line.a.cmp(&second.projected_line.a))
                .then_with(|| first.projected_line.b.cmp(&second.projected_line.b))
        })
    });
    filter_sorted_painted_lines(contours, &painted_lines)
}

/// MultiMaterialSegmentation.cpp:2383-2434: each island (an ExPolygon with its holes) is segmented on its own, `[state]`. Any
/// point of an island is closer to that island's contours than to any other island's, so its colour regions depend on nothing
/// else; an island in a single colour needs no diagram at all. `color_poly` has a contour and the holes of every island, in
/// their order, without the empty ones.
fn segment_islands(layer_idx: usize, islands: &[ExPolygon], color_poly: &[Vec<ColoredLine>], num_facets_states: usize) -> Vec<ExPolygons> {
    let mut segmented = vec![ExPolygons::new(); num_facets_states];
    let mut first = 0;
    for island in islands {
        let contours = std::iter::once(&island.contour).chain(&island.holes).filter(|contour| !contour.points().is_empty()).count();
        let island_poly = &color_poly[first..first + contours];
        first += contours;
        if island_poly.is_empty() {
            continue;
        }
        if has_layer_only_one_color(island_poly) {
            segmented[island_poly[0][0].color as usize].push(island.clone());
            continue;
        }
        let mut graph = build_graph(layer_idx, island_poly);
        remove_multiple_edges_in_vertices(&mut graph, island_poly);
        graph.remove_nodes_with_one_arc();
        for (dst, contours) in segmented.iter_mut().zip(extract_colored_segments(&graph, num_facets_states - 1)) {
            let faces: ExPolygons = contours.into_iter().map(|contour| ExPolygon { contour, holes: Vec::new() }).collect();
            // The faces of one colour tile it without overlapping; merged here, where an island is small,
            // every later boolean gets a few regions instead of thousands of faces sharing their edges. An
            // island with many holes keeps its faces: merged, each colour would be one region with thousands
            // of holes, and subtracting from that is far slower than from the faces one at a time.
            dst.extend(if island_poly.len() <= 64 && faces.len() > 1 { union_ex(&faces[..]) } else { faces });
        }
    }
    segmented
}

/// MultiMaterialSegmentation.cpp:1228-1238 `double resolve_outer_wall_line_width(const PrintRegionConfig &region_config, const
/// PrintObjectConfig &object_config, const PrintConfig &print_config)`
pub fn resolve_outer_wall_line_width(region_config: &DynamicPrintConfig, object_config: &DynamicPrintConfig, print_config: &DynamicPrintConfig) -> f64 {
    // A filament id of 0 underflows, and get_at() then falls back to the first nozzle.
    let nozzle_diameter = print_config.float_at("nozzle_diameter", (region_config.int("outer_wall_filament_id") - 1) as usize);
    let mut width = region_config.float_or_percent("outer_wall_line_width");
    if width.value == 0. {
        width = object_config.float_or_percent("line_width");
    }
    if !width.percent && width.value <= 0. {
        return Flow::auto_extrusion_width(FlowRole::ExternalPerimeter, nozzle_diameter);
    }
    width.get_abs_value(nozzle_diameter)
}

/// MultiMaterialSegmentation.cpp:1240-1244 `static int color_penetration_layers(const ConfigOptionInt &penetration_layers, const
/// ConfigOptionInt &shell_layers)`: layers a painted top or bottom surface colors; 0 follows the shell layer count.
fn color_penetration_layers(config: &DynamicPrintConfig, penetration_layers: &str, shell_layers: &str) -> i32 {
    let penetration_layers = config.int(penetration_layers);
    if penetration_layers > 0 {
        penetration_layers
    } else {
        config.int(shell_layers)
    }
}

fn top_penetration_layers(config: &DynamicPrintConfig) -> i32 {
    color_penetration_layers(config, "top_color_penetration_layers", "top_shell_layers")
}

fn bottom_penetration_layers(config: &DynamicPrintConfig) -> i32 {
    color_penetration_layers(config, "bottom_color_penetration_layers", "bottom_shell_layers")
}

/// `LayerColorStat` of `segmentation_top_and_bottom_layers()`. Lengths are scaled.
#[derive(Clone, Copy, Default)]
struct LayerColorStat {
    /// Maximum perimeter extrusion width for a queried color.
    extrusion_width: f32,
    /// Minimum radius of a region to be printable. Used to filter regions by morphological opening.
    small_region_threshold: f32,
    /// Maximum number of top layers for a queried color.
    top_penetration_layers: i32,
    /// Maximum number of bottom layers for a queried color.
    bottom_penetration_layers: i32,
    /// BBS: spacing according to width and layer height
    extrusion_spacing: f32,
}

/// MultiMaterialSegmentation.cpp:1417-1443 `layer_color_stat`.
fn layer_color_stat(print_object: &PrintObject, layer: &Layer, color_idx: usize) -> Result<LayerColorStat> {
    let mut out = LayerColorStat::default();
    let print_config = print_object.print_config.engine_options.get();
    for region in layer.regions() {
        let config = region_config(region.region());
        let outer_wall_filament_id = config.int("outer_wall_filament_id");
        // color_idx == 0 means "don't know" extruder aka the underlying extruder.
        // As this region may split existing regions, we collect statistics over all regions for color_idx == 0.
        if color_idx != 0 && outer_wall_filament_id != color_idx as i32 {
            continue;
        }
        //BBS: the extrusion line width is outer wall rather than inner wall
        let outer_wall_line_width = resolve_outer_wall_line_width(config, print_object.config().engine_options.get(), print_config);
        let spacing = Flow::rounded_rectangle_extrusion_spacing(outer_wall_line_width as f32 as f64, layer.height as f32 as f64)
            .map_err(|e| Error::Slicing(e.to_string()))? as f32;
        out.extrusion_width = out.extrusion_width.max(outer_wall_line_width as f32);
        out.top_penetration_layers = out.top_penetration_layers.max(top_penetration_layers(config));
        out.bottom_penetration_layers = out.bottom_penetration_layers.max(bottom_penetration_layers(config));
        let small_region_threshold = if config.float_at("gap_infill_speed", get_extruder_id(print_config, (outer_wall_filament_id - 1) as u32)) > 0. {
            // Gap fill enabled. Enable a single line of 1/2 extrusion width.
            (0.5f32 as f64 * outer_wall_line_width) as f32
        } else {
            // Gap fill disabled. Enable two lines slightly overlapping.
            (outer_wall_line_width + (0.7f32 * spacing) as f64) as f32
        };
        out.small_region_threshold = scaled_f32(small_region_threshold * 0.5f32);
        out.extrusion_spacing = spacing;
    }
    out.extrusion_width = scaled_f32(out.extrusion_width);
    out.extrusion_spacing = scaled_f32(out.extrusion_spacing);
    Ok(out)
}

/// The paint of a layer on other layers, by their index.
type ShellProjections = Vec<(usize, ExPolygons)>;

/// MultiMaterialSegmentation.cpp:1246-1575 `segmentation_top_and_bottom_layers()`: the paint on the top and bottom surfaces and
/// how deep it goes, `[state][layer]`.
fn segmentation_top_and_bottom_layers(print_object: &PrintObject, input_expolygons: &[ExPolygons], num_facets_states: usize) -> Result<Vec<Vec<ExPolygons>>> {
    let num_layers = input_expolygons.len();
    let layers = print_object.layers();

    let mut max_top_layers = 0;
    let mut max_bottom_layers = 0;
    for region in (0..print_object.num_printing_regions()).filter_map(|region_id| print_object.printing_region(region_id)) {
        let config = region_config(region);
        max_top_layers = max_top_layers.max(top_penetration_layers(config));
        max_bottom_layers = max_bottom_layers.max(bottom_penetration_layers(config));
    }

    let raw = project_painted_surfaces(print_object, input_expolygons, num_facets_states, (max_top_layers > 0, max_bottom_layers > 0))?;

    // Each layer only makes the projections of its own surfaces, keyed by the layer they land on; they are gathered per target
    // layer afterwards, in source-layer order.
    let propagated = PrintObject::parallel_for(num_layers * num_facets_states, |idx| {
        let (layer_idx, color_idx) = (idx / num_facets_states, idx % num_facets_states);
        let stat = layer_color_stat(print_object, &layers[layer_idx], color_idx)?;
        // Clean up thin projections. They are not printable anyways.
        let clean = |projected: Option<&Polygons>| match projected {
            Some(projected) if !projected.is_empty() => opening_ex(&union_ex_polygons(projected)[..], stat.small_region_threshold),
            _ => ExPolygons::new(),
        };
        let top = clean(raw[color_idx].top.get(layer_idx));
        // for (int last_idx = int(layer_idx) - 1; last_idx > std::max(int(layer_idx - stat.top_penetration_layers), int(0)); --last_idx)
        let end = (layer_idx as i64 - stat.top_penetration_layers as i64).max(0) as usize;
        let shell_top = project_to_shells(input_expolygons, &top, layer_idx, &(end + 1..layer_idx).rev().collect::<Vec<_>>(), &stat);
        let bottom = clean(raw[color_idx].bottom.get(layer_idx));
        let end = (layer_idx + stat.bottom_penetration_layers.max(0) as usize).min(num_layers);
        let shell_bottom = project_to_shells(input_expolygons, &bottom, layer_idx, &(layer_idx + 1..end).collect::<Vec<_>>(), &stat);
        Ok((top, bottom, shell_top, shell_bottom))
    })?;

    let by_layer = || vec![vec![ExPolygons::new(); num_layers]; num_facets_states];
    let (mut triangles, mut shell_top_by_layer, mut shell_bottom_by_layer) = (by_layer(), by_layer(), by_layer());
    for (idx, (top, mut bottom, shell_top, shell_bottom)) in propagated.into_iter().enumerate() {
        let (layer_idx, color_idx) = (idx / num_facets_states, idx % num_facets_states);
        bottom.extend(top);
        triangles[color_idx][layer_idx] = bottom;
        for (target, projection) in shell_top {
            shell_top_by_layer[color_idx][target].extend(projection);
        }
        for (target, projection) in shell_bottom {
            shell_bottom_by_layer[color_idx][target].extend(projection);
        }
    }

    merge_painted_surfaces(num_layers, num_facets_states, &|color_idx, layer_idx| {
        [&triangles, &shell_top_by_layer, &shell_bottom_by_layer].map(|by_layer| by_layer[color_idx][layer_idx].clone())
    })
}

/// MultiMaterialSegmentation.cpp:1445-1488 `project_to_shells`: projects a painted top or bottom face `ex` of layer `layer_idx`
/// onto the shell layers below or above it (in `shell_layers`, nearest first), one more perimeter in on each, stopping at the
/// first layer where nothing is left. The work is done per tile of `ex`'s ExPolygons on the slices cut to the tile's box grown
/// by the deepest offset of `ex` (three times that with the miter joins).
fn project_to_shells(input_expolygons: &[ExPolygons], ex: &ExPolygons, layer_idx: usize, shell_layers: &[usize], stat: &LayerColorStat) -> ShellProjections {
    let mut offsets = Vec::with_capacity(shell_layers.len());
    let mut offset = 0f32;
    for _ in shell_layers {
        //BBS: offset width should be 2*spacing to avoid too narrow area which has overlap of wall line
        offset -= stat.extrusion_spacing + stat.extrusion_width;
        offsets.push(offset);
    }
    let mut dst = ShellProjections::new();
    if ex.is_empty() || offsets.is_empty() {
        return dst;
    }
    let reach = (DEFAULT_MITER_LIMIT * offset.abs() as f64).ceil() as Coord + (10. * scaled_epsilon()) as Coord;
    // [shell layer]
    let mut shells = vec![ExPolygons::new(); shell_layers.len()];
    for tile in tile_expolygons(ex, 16) {
        let bbox = tile.bbox.inflated(reach as f64);
        let tile_ex: ExPolygons = tile.members.iter().map(|&i| ex[i].clone()).collect();
        let mut layer_slices_trimmed = clip_near(&input_expolygons[layer_idx][..], &bbox);
        for (i, &shell_layer) in shell_layers.iter().enumerate() {
            if layer_slices_trimmed.is_empty() {
                break;
            }
            let trimmed = intersection_ex(&layer_slices_trimmed[..], &clip_near(&input_expolygons[shell_layer][..], &bbox)[..]);
            shells[i].extend(opening_ex(&intersection_ex(&tile_ex[..], &offset_ex(&trimmed[..], offsets[i])[..])[..], stat.small_region_threshold));
            layer_slices_trimmed = to_polygons(&trimmed);
        }
    }
    for (&shell_layer, shell) in shell_layers.iter().zip(shells) {
        if shell.is_empty() {
            break;
        }
        dst.push((shell_layer, shell));
    }
    dst
}

/// MultiMaterialSegmentation.cpp:1938-1995 `class IslandLocator`: finds the islands (layer ExPolygons) a region piece overlaps. A
/// top or bottom region is projected from the neighbouring layers and may reach past the island it belongs to, or over
/// several islands.
struct IslandLocator<'a> {
    m_islands: &'a [ExPolygon],
    m_bboxes: Vec<BoundingBox>,
    m_extent: BoundingBox,
    m_cell_w: Coord,
    m_cell_h: Coord,
    m_grid: Vec<Vec<usize>>,
}

impl<'a> IslandLocator<'a> {
    const GRID: Coord = 64;

    fn new(islands: &'a [ExPolygon]) -> Self {
        let m_bboxes: Vec<BoundingBox> = islands.iter().map(|island| island.contour.bounding_box()).collect();
        let mut m_extent = BoundingBox::new();
        m_bboxes.iter().for_each(|bbox| m_extent.merge(bbox));
        let mut out = IslandLocator { m_islands: islands, m_bboxes, m_extent, m_cell_w: 1, m_cell_h: 1, m_grid: Vec::new() };
        if !out.m_extent.is_defined() {
            return out;
        }
        let size = out.m_extent.size();
        out.m_cell_w = (size.x / Self::GRID + 1).max(1);
        out.m_cell_h = (size.y / Self::GRID + 1).max(1);
        let mut m_grid = vec![Vec::new(); (Self::GRID * Self::GRID) as usize];
        for (i, bbox) in out.m_bboxes.iter().enumerate() {
            out.cells(bbox).for_each(|cell| m_grid[cell].push(i));
        }
        out.m_grid = m_grid;
        out
    }

    fn find(&self, piece: &ExPolygon) -> Vec<usize> {
        let bbox = piece.contour.bounding_box();
        if !self.m_extent.is_defined() || !self.m_extent.overlap(&bbox) {
            return Vec::new();
        }
        let mut out: Vec<usize> = self.cells(&bbox).flat_map(|cell| &self.m_grid[cell]).copied().filter(|&i| self.m_bboxes[i].overlap(&bbox)).collect();
        out.sort_unstable();
        out.dedup();
        if out.len() > 1 {
            out.retain(|&i| {
                let island = &self.m_bboxes[i];
                let common = BoundingBox::from_points(&[
                    Point::new(island.min.x.max(bbox.min.x), island.min.y.max(bbox.min.y)),
                    Point::new(island.max.x.min(bbox.max.x), island.max.y.min(bbox.max.y)),
                ])
                .inflated(scaled_epsilon());
                !intersection(&clip_near(piece, &common)[..], &clip_near(&self.m_islands[i], &common)[..]).is_empty()
            });
        }
        out
    }

    fn cells(&self, bb: &BoundingBox) -> impl Iterator<Item = usize> {
        let x = |x: Coord| ((x - self.m_extent.min.x) / self.m_cell_w).clamp(0, Self::GRID - 1);
        let y = |y: Coord| ((y - self.m_extent.min.y) / self.m_cell_h).clamp(0, Self::GRID - 1);
        let (x0, x1, y0, y1) = (x(bb.min.x), x(bb.max.x), y(bb.min.y), y(bb.max.y));
        (y0..=y1).flat_map(move |y| (x0..=x1).map(move |x| (y * Self::GRID + x) as usize))
    }
}

/// `root` of `merge_segmented_layers()`.
fn root(parent: &[usize], mut i: usize) -> usize {
    while parent[i] != i {
        i = parent[i];
    }
    i
}

/// MultiMaterialSegmentation.cpp:1998-2100 `merge_segmented_layers()`, for one layer: `[filament]`, counted from 0.
/// `top_and_bottom` is `[state]` or empty. Every region of a layer is merged together with the regions of the islands it
/// overlaps, and the islands are further apart than the dimple removal reaches.
fn merge_segmented_layer(
    islands: &[ExPolygon],
    segmented_regions: &[ExPolygons],
    top_and_bottom: &[&ExPolygons],
    num_facets_states: usize,
) -> Vec<ExPolygons> {
    // Group the islands joined by a region overlapping several of them; the last group takes the regions lying
    // outside every island.
    let locator = IslandLocator::new(islands);
    let mut parent: Vec<usize> = (0..islands.len() + 1).collect();
    // Islands of every piece: side regions of colours 1.., then top/bottom regions of colours 0..
    let side_pieces = || (1..num_facets_states).flat_map(|extruder_id| segmented_regions[extruder_id].iter().map(move |piece| (extruder_id, piece)));
    let top_pieces = || top_and_bottom.iter().enumerate().flat_map(|(color_idx, pieces)| pieces.iter().map(move |piece| (color_idx, piece)));
    let mut piece_island = Vec::new();
    for (_, piece) in side_pieces().chain(top_pieces()) {
        let overlapped = locator.find(piece);
        let first = overlapped.first().copied().unwrap_or(islands.len());
        for island in overlapped {
            let to = root(&parent, first);
            let from = root(&parent, island);
            parent[from] = to;
        }
        piece_island.push(first);
    }
    let mut bucket_of = vec![usize::MAX; parent.len()];
    let mut num_buckets = 0;
    for i in 0..parent.len() {
        let bucket = &mut bucket_of[root(&parent, i)];
        if *bucket == usize::MAX {
            *bucket = num_buckets;
            num_buckets += 1;
        }
    }

    // [bucket][colour]
    let mut merged = vec![vec![ExPolygons::new(); num_facets_states]; num_buckets];
    let mut tops = merged.clone();
    let mut piece_bucket = piece_island.iter().map(|&island| bucket_of[root(&parent, island)]);
    for (extruder_id, piece) in side_pieces() {
        merged[piece_bucket.next().expect("the island of a piece")][extruder_id].push(piece.clone());
    }
    for (color_idx, piece) in top_pieces() {
        tops[piece_bucket.next().expect("the island of a piece")][color_idx].push(piece.clone());
    }

    // Side regions minus the top/bottom regions of every colour.
    for (merged, tops) in merged.iter_mut().zip(&tops) {
        let tops_all: Polygons = tops.iter().flat_map(|top| to_polygons(top)).collect();
        if tops_all.is_empty() {
            continue;
        }
        for side in merged.iter_mut().filter(|side| !side.is_empty()) {
            *side = diff_ex_by_piece(side, &tops_all, ApplySafetyOffset::No);
        }
    }

    // Then this colour's top/bottom regions, with the dimples removed (#7235) when the layer has side regions left.
    let mut out = vec![ExPolygons::new(); num_facets_states - 1];
    for extruder_id in 1..num_facets_states {
        let has_top_and_bottom = top_and_bottom.get(extruder_id).is_some_and(|pieces| !pieces.is_empty());
        let was_top_and_bottom_empty = merged.iter().all(|merged| merged[extruder_id].is_empty());
        for (merged, tops) in merged.iter_mut().zip(&mut tops) {
            let mut region = std::mem::take(&mut merged[extruder_id]);
            if has_top_and_bottom {
                region.append(&mut tops[extruder_id]);
                if !was_top_and_bottom_empty && !region.is_empty() {
                    let epsilon = scaled_epsilon() as f32;
                    region = offset2_ex(&union_ex(&region[..])[..], epsilon, -epsilon);
                }
            }
            out[extruder_id - 1].extend(region);
        }
    }
    out
}
