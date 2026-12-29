//! MultiMaterialSegmentation.cpp: which filament prints what of the layers of an object painted with several filaments.
//!
//! The graph of the colored contours (lines 1-1142 and 1480-1827 of the C++) is the same as Bambu Studio's and comes from
//! `libslic3r::multi_material_segmentation`. What is here differs: the unpainted color keeps its own areas (state 0 of
//! `num_facets_states`), and negative volumes have no branch of their own.

use crate::clipper_utils::{diff, diff_ex, intersection_ex, offset2_ex, offset_ex, opening_ex, union_2, union_ex, union_ex_polygons};
use crate::config_access::ConfigAccess;
use crate::print::region_config;
use libslic3r::edge_grid::EdgeGrid;
use libslic3r::ex_polygon::remove_small_and_small_holes;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::polygon::remove_small;
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Line, Point, Polygons};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{scaled_epsilon, scaling_factor, PointRound, EPSILON};
use libslic3r::multi_material_segmentation::{
    build_graph, colorize_contours, expolygons_to_edge_grid_contours, extract_colored_segments, has_layer_only_one_color, is_equal,
    is_less, painted_line_box_overlaps, post_process_painted_lines, remove_multiple_edges_in_vertices, PaintedLine, PaintedLineVisitor,
};
use libslic3r::model::SINKING_Z_THRESHOLD;
use libslic3r::mutable_polygon::remove_duplicates_expolygons;
use libslic3r::normal_utils::{indexed_triangle_set, Vec3f};
use libslic3r::print_object::PrintObject;
use libslic3r::support::tree_support::expolygons_simplify;
use libslic3r::triangle_mesh_slicer::{slice_mesh_at_z_transformed, MeshSlicingParams, SliceMesh, slice_mesh_slabs_trafo, transform_mesh_vertices_for_slicing};
use libslic3r::{Error, Result};

/// `scaled<float>(double)`
pub fn scaled(v: f64) -> f32 {
    (v / scaling_factor()) as f32
}

/// `scaled<float>(float)`
pub fn scaled_f32(v: f32) -> f32 {
    v / scaling_factor() as f32
}

/// `Slic3r::sqr(scale_(0.1f))`: areas below 0.1 mm^2 are dropped.
fn min_area() -> f64 {
    let side = 0.1f32 as f64 / scaling_factor();
    side * side
}

/// The arguments of `segmentation_by_painting()` that depend on what is painted.
struct Segmentation<'a> {
    /// What `extract_facets_info` gives: the painted facets by state, after `trafo() * get_matrix()`.
    painted_submeshes: &'a [(u8, indexed_triangle_set)],
    num_facets_states: usize,
    segmentation_max_width: f32,
    segmentation_interlocking_depth: f32,
    segmentation_interlocking_beam: bool,
    include_top_and_bottom_layers: bool,
}

/// MultiMaterialSegmentation.cpp:2216-2253 `std::vector<std::vector<ExPolygons>> multi_material_segmentation_by_painting(const
/// PrintObject &print_object, const std::function<void()> &throw_on_cancel_callback)`: `[layer][state]`, state 0 for what is
/// not painted, state n for filament n.
pub fn multi_material_segmentation_by_painting(print_object: &PrintObject) -> Result<Vec<Vec<ExPolygons>>> {
    let config = print_object.config().engine_options.get();
    let print_config = print_object.print_config.engine_options.get();
    let num_physical_filaments = print_config.strings("filament_colour").len();
    segmentation_by_painting(
        print_object,
        &Segmentation {
            painted_submeshes: &print_object.painted_submeshes,
            num_facets_states: crate::mixed_filament::mixed_filament_manager(print_config).total_filaments(num_physical_filaments) + 1,
            segmentation_max_width: config.float("mmu_segmented_region_max_width") as f32,
            segmentation_interlocking_depth: config.float("mmu_segmented_region_interlocking_depth") as f32,
            segmentation_interlocking_beam: config.boolean("interlocking_beam"),
            include_top_and_bottom_layers: true,
        },
    )
}

/// MultiMaterialSegmentation.cpp:2256-2274 `std::vector<std::vector<ExPolygons>> fuzzy_skin_segmentation_by_painting(const
/// PrintObject &print_object, const std::function<void()> &throw_on_cancel_callback)`: `[layer][state]`, state 1 for what is
/// painted with fuzzy skin.
pub fn fuzzy_skin_segmentation_by_painting(print_object: &PrintObject) -> Result<Vec<Vec<ExPolygons>>> {
    let Some(painted) = &print_object.fuzzy_skin_submesh else {
        return Ok(vec![vec![ExPolygons::new(); 2]; print_object.layers().len()]);
    };
    // Because we apply fuzzy skin just on external perimeters, we limit the depth of fuzzy skin
    // by the maximal extrusion width of external perimeters.
    let layer_height = print_object.config().engine_options.get().float("layer_height");
    let mut max_external_perimeter_width = 0f32;
    for region in (0..print_object.num_printing_regions()).filter_map(|region_id| print_object.printing_region(region_id)) {
        let flow =
            crate::print_region::flow(&print_object.print_config, print_object.config(), region.config(), FlowRole::ExternalPerimeter, layer_height, false)
                .map_err(Error::Slicing)?;
        max_external_perimeter_width = max_external_perimeter_width.max(flow.width() as f32);
    }
    segmentation_by_painting(
        print_object,
        &Segmentation {
            painted_submeshes: &[(1, painted.clone())],
            num_facets_states: 2, // Unpainted facets and facets painted with fuzzy skin.
            segmentation_max_width: max_external_perimeter_width,
            segmentation_interlocking_depth: 0.,
            segmentation_interlocking_beam: false,
            include_top_and_bottom_layers: false,
        },
    )
}

/// MultiMaterialSegmentation.cpp:1974-2213 `segmentation_by_painting()`.
fn segmentation_by_painting(print_object: &PrintObject, segmentation: &Segmentation<'_>) -> Result<Vec<Vec<ExPolygons>>> {
    let layers = print_object.layers();
    let num_layers = layers.len();
    let num_facets_states = segmentation.num_facets_states;

    // Merge all regions and remove small holes
    let input_expolygons = preprocess_slices(layers)?;
    let edge_grids = edge_grids_of(layers, &input_expolygons);
    let painted_lines = project_painted_triangles(
        layers,
        print_object.painted_center_offset(),
        segmentation.painted_submeshes,
        num_facets_states,
        &input_expolygons,
        &edge_grids,
    );

    let mut segmented_regions = PrintObject::parallel_for(num_layers, |layer_idx| {
        if painted_lines[layer_idx].is_empty() {
            return Ok(vec![ExPolygons::new(); num_facets_states]);
        }
        let contours = edge_grids[layer_idx].contours();
        let post_processed_painted_lines = post_process_painted_lines(contours, painted_lines[layer_idx].clone());
        let color_poly = colorize_contours(contours, &post_processed_painted_lines);
        if has_layer_only_one_color(&color_poly) {
            // If the whole layer is painted using the same color, it is not needed to construct a Voronoi diagram for the segmentation of this layer.
            let mut segmented = vec![ExPolygons::new(); num_facets_states];
            segmented[color_poly[0][0].color as usize] = input_expolygons[layer_idx].clone();
            return Ok(segmented);
        }
        let mut graph = build_graph(layer_idx, &color_poly);
        remove_multiple_edges_in_vertices(&mut graph, &color_poly);
        graph.remove_nodes_with_one_arc();
        let segments = extract_colored_segments(&graph, num_facets_states - 1);
        Ok(segments.into_iter().map(|polygons| polygons.into_iter().map(|contour| ExPolygon { contour, holes: Vec::new() }).collect()).collect())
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
    merge_segmented_layers(&segmented_regions, &top_and_bottom_layers, num_facets_states)
}

/// MultiMaterialSegmentation.cpp:2001-2033: the slices of all the regions of each layer in one, without small parts and holes.
pub fn preprocess_slices(layers: &[Layer]) -> Result<Vec<ExPolygons>> {
    PrintObject::parallel_for(layers.len(), |layer_idx| Ok(preprocess_layer(&layers[layer_idx])))
}

fn preprocess_layer(layer: &Layer) -> ExPolygons {
    let grow = (10. * scaled_epsilon()) as f32;
    let mut ex_polygons = ExPolygons::new();
    for region in layer.regions() {
        for surface in &region.slices.surfaces {
            ex_polygons.extend(offset_ex(&surface.expolygon, grow));
        }
    }
    // All expolygons are expanded by SCALED_EPSILON, merged, and then shrunk again by SCALED_EPSILON
    // to ensure that very close polygons will be merged.
    ex_polygons = union_ex(&ex_polygons[..]);
    // Remove all expolygons and holes with an area less than 0.1mm^2
    remove_small_and_small_holes(&mut ex_polygons, min_area());
    // Occasionally, some input polygons contained self-intersections that caused problems with Voronoi diagrams
    // and consequently with the extraction of colored segments by function extract_colored_segments.
    // Calling simplify_polygons removes these self-intersections.
    // Also, occasionally input polygons contained several points very close together (distance between points is 1 or so).
    // Such close points sometimes caused that the Voronoi diagram has self-intersecting edges around these vertices.
    // This consequently leads to issues with the extraction of colored segments by function extract_colored_segments.
    // Calling expolygons_simplify fixed these issues.
    let simplified = expolygons_simplify(&offset_ex(&ex_polygons[..], -10f32 * scaled_epsilon() as f32), 5. * scaled_epsilon());
    remove_duplicates_expolygons(simplified, (0.01 / scaling_factor()) as i64, std::f64::consts::PI / 6.)
}

/// MultiMaterialSegmentation.cpp:2035-2058.
pub fn edge_grids_of(layers: &[Layer], input_expolygons: &[ExPolygons]) -> Vec<EdgeGrid> {
    let num_layers = layers.len();
    let layer_bboxes: Vec<BoundingBox> = layers
        .iter()
        .zip(input_expolygons)
        .map(|(layer, input)| {
            let mut bbox = libslic3r::layer::get_extents_layer_regions(layer.regions());
            bbox.merge(&libslic3r::ex_polygon::get_extents(input));
            bbox
        })
        .collect();
    (0..num_layers)
        .map(|layer_idx| {
            let mut bbox = layer_bboxes[layer_idx];
            // Projected triangles could, in rare cases (as in GH issue #7299), belongs to polygons printed in the previous or the next layer.
            // Let's merge the bounding box of the current layer with bounding boxes of the previous and the next layer to ensure that
            // every projected triangle will be inside the resulting bounding box.
            if layer_idx > 1 {
                bbox.merge(&layer_bboxes[layer_idx - 1]);
            }
            if layer_idx + 1 < num_layers {
                bbox.merge(&layer_bboxes[layer_idx + 1]);
            }
            // Projected triangles may slightly exceed the input polygons.
            bbox.expand((20. * scaled_epsilon()) as i64);
            let mut grid = EdgeGrid::new();
            grid.set_bbox(bbox);
            grid.create_from_polygons(&expolygons_to_edge_grid_contours(&input_expolygons[layer_idx]), (10. / scaling_factor()) as i64);
            grid
        })
        .collect()
}

/// MultiMaterialSegmentation.cpp:2060-2159 "Projection of painted triangles": the lines of the contours of each layer that
/// the painted triangles touch. `painted_submeshes` are the facets in the frame of the object, whose center, that of the slices,
/// is at `center_offset`.
pub fn project_painted_triangles(
    layers: &[Layer],
    center_offset: Point,
    painted_submeshes: &[(u8, indexed_triangle_set)],
    num_facets_states: usize,
    input_expolygons: &[ExPolygons],
    edge_grids: &[EdgeGrid],
) -> Vec<Vec<PaintedLine>> {
    let mut painted_lines: Vec<Vec<PaintedLine>> = vec![Vec::new(); layers.len()];
    for (extruder_idx, custom_facets) in painted_submeshes {
        if *extruder_idx as usize >= num_facets_states {
            continue;
        }
        for indices in &custom_facets.indices {
            let mut facet: [Vec3f; 3] = std::array::from_fn(|p_idx| custom_facets.vertices[indices[p_idx] as usize]);
            let max_z = facet.iter().fold(f32::MIN, |z, p| z.max(p.z));
            let min_z = facet.iter().fold(f32::MAX, |z, p| z.min(p.z));
            if is_equal(min_z, max_z) {
                continue;
            }

            // Sort the vertices by z-axis for simplification of projected_facet on slices
            facet.sort_by(|p1, p2| p1.z.partial_cmp(&p2.z).expect("the z of a painted facet"));

            // Find lowest slice not below the triangle.
            let upper_bound = |z: f32| layers.partition_point(|layer| !((z as f64) < layer.slice_z));
            let first_layer = upper_bound((min_z as f64 - EPSILON) as f32);
            let end_layer = upper_bound((max_z as f64 + EPSILON) as f32);

            for layer_idx in first_layer..end_layer {
                let slice_z = layers[layer_idx].slice_z;
                let slice_z_f = slice_z as f32;
                if input_expolygons[layer_idx].is_empty() || is_less(slice_z_f, facet[0].z) || is_less(facet[2].z, slice_z_f) {
                    continue;
                }

                // https://kandepet.com/3d-printing-slicing-3d-objects/
                let t = (slice_z_f - facet[0].z) / (facet[2].z - facet[0].z);
                let line_start_f = facet[0] + (facet[2] - facet[0]) * t;
                // BBS: When one side of a triangle coincides with the slice_z.
                let line_end_f = if (is_equal(facet[0].z, facet[1].z) && is_equal(facet[1].z, slice_z_f))
                    || (is_equal(facet[1].z, facet[2].z) && is_equal(facet[1].z, slice_z_f))
                {
                    facet[1]
                } else if facet[1].z as f64 > slice_z {
                    // [P0, P2] and [P0, P1]
                    let t1 = (slice_z_f - facet[0].z) / (facet[1].z - facet[0].z);
                    facet[0] + (facet[1] - facet[0]) * t1
                } else {
                    // [P0, P2] and [P1, P2]
                    let t2 = (slice_z_f - facet[1].z) / (facet[2].z - facet[1].z);
                    facet[1] + (facet[2] - facet[1]) * t2
                };

                let to_point = |v: &Vec3f| {
                    Point::new((v.x as f64 / scaling_factor()).point_round() as i64, (v.y as f64 / scaling_factor()).point_round() as i64)
                };
                let mut line_to_test = Line::new(to_point(&line_start_f), to_point(&line_end_f)).translate(-center_offset);

                // BoundingBoxes for EdgeGrids are computed from printable regions. It is possible that the painted line (line_to_test) could
                // be outside EdgeGrid's BoundingBox, for example, when the negative volume is used on the painted area (GH #7618).
                // To ensure that the painted line is always inside EdgeGrid's BoundingBox, it is clipped by EdgeGrid's BoundingBox in cases
                // when any of the endpoints of the line are outside the EdgeGrid's BoundingBox.
                let mut edge_grid_bbox = *edge_grids[layer_idx].bbox();
                edge_grid_bbox.expand((10. * (EPSILON / scaling_factor())) as i64);
                if !edge_grid_bbox.contains_point(&line_to_test.a) || !edge_grid_bbox.contains_point(&line_to_test.b) {
                    // If the painted line (line_to_test) is entirely outside EdgeGrid's BoundingBox, skip this painted line.
                    let line_bbox = BoundingBox::from_points(&[line_to_test.a, line_to_test.b]);
                    if !painted_line_box_overlaps(&edge_grid_bbox, &line_bbox)
                        || !line_to_test.clip_with_bbox(&edge_grid_bbox)
                    {
                        continue;
                    }
                }

                let grid = &edge_grids[layer_idx];
                let mut visitor = PaintedLineVisitor::new(grid, &mut painted_lines[layer_idx], 16);
                visitor.line_to_test = line_to_test;
                visitor.color = *extruder_idx as i32;
                grid.visit_cells_intersecting_line(line_to_test.a, line_to_test.b, |iy, ix| visitor.visit(iy, ix));
            }
        }
    }
    painted_lines
}

/// MultiMaterialSegmentation.cpp:1160-1184 `cut_segmented_layers()`: the paint goes no deeper than `cut_width` into the
/// object, and `interlocking_depth` in every other layer.
pub fn cut_segmented_layers(
    input_expolygons: &[ExPolygons],
    segmented_regions: &mut Vec<Vec<ExPolygons>>,
    cut_width: f32,
    interlocking_depth: f32,
) -> Result<()> {
    let cut = PrintObject::parallel_for(segmented_regions.len(), |layer_idx| {
        let region_cut_width = if layer_idx % 2 == 0 && interlocking_depth != 0. { interlocking_depth } else { cut_width };
        if region_cut_width <= 0. {
            return Ok(segmented_regions[layer_idx].clone());
        }
        Ok(segmented_regions[layer_idx]
            .iter()
            .map(|ex_polygons| {
                if ex_polygons.is_empty() {
                    return ExPolygons::new();
                }
                diff_ex(&ex_polygons[..], &offset_ex(&input_expolygons[layer_idx][..], -region_cut_width)[..])
            })
            .collect())
    })?;
    *segmented_regions = cut;
    Ok(())
}

/// `LayerColorStat` of `segmentation_top_and_bottom_layers()`. Lengths are scaled.
#[derive(Clone, Copy, Default)]
struct LayerColorStat {
    /// Maximum perimeter extrusion width for a queried color.
    extrusion_width: f32,
    /// Minimum radius of a region to be printable. Used to filter regions by morphological opening.
    small_region_threshold: f32,
    /// Maximum number of top paint penetration layers for a queried color.
    top_color_penetration_layers: i32,
    /// Maximum number of bottom paint penetration layers for a queried color.
    bottom_color_penetration_layers: i32,
    /// BBS: spacing according to width and layer height
    extrusion_spacing: f32,
}

/// MultiMaterialSegmentation.cpp:1318-1350 `layer_color_stat`.
fn layer_color_stat(print_object: &PrintObject, layer: &Layer, color_idx: usize) -> Result<LayerColorStat> {
    let mut out = LayerColorStat::default();
    let nozzle_diameter = print_object.print_config.engine_options.get().float_at("nozzle_diameter", 0);
    let layer_height = layer.height as f32;
    for region in layer.regions() {
        let config = region_config(region.region());
        // color_idx == 0 means "don't know" extruder aka the underlying extruder.
        // As this region may split existing regions, we collect statistics over all regions for color_idx == 0.
        if color_idx != 0 && config.int("wall_filament") != color_idx as i32 {
            continue;
        }
        //BBS: the extrusion line width is outer wall rather than inner wall
        let outer_wall_line_width = config.float_or_percent("outer_wall_line_width").get_abs_value(nozzle_diameter);
        let spacing = Flow::rounded_rectangle_extrusion_spacing(outer_wall_line_width as f32 as f64, layer_height as f64)
            .map_err(Error::Flow)? as f32;
        out.extrusion_width = out.extrusion_width.max(outer_wall_line_width as f32);
        out.top_color_penetration_layers = out.top_color_penetration_layers.max(config.int("top_color_penetration_layers").max(1));
        out.bottom_color_penetration_layers = out.bottom_color_penetration_layers.max(config.int("bottom_color_penetration_layers").max(1));
        let small_region_threshold = if config.float_at("gap_infill_speed", 0) > 0. {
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

/// The painted triangles of one color projected on the top and the bottom surfaces of every layer; no layer at all for a
/// color without a triangle.
#[derive(Clone, Default)]
pub struct Projection {
    pub top: Vec<Polygons>,
    pub bottom: Vec<Polygons>,
}

impl Projection {
    /// MultiMaterialSegmentation.cpp:1259-1276 `merge`: the triangles of one more part.
    fn merge(&mut self, src: Projection) {
        for (src, dst) in [(src.top, &mut self.top), (src.bottom, &mut self.bottom)] {
            if src.iter().all(|polygons| polygons.is_empty()) {
                continue;
            }
            if dst.is_empty() {
                *dst = src;
            } else {
                dst.iter_mut().zip(src).for_each(|(dst, src)| dst.extend(src));
            }
        }
    }
}

/// MultiMaterialSegmentation.cpp:1216-1257: project upwards pointing painted triangles over top surfaces, project downwards
/// pointing painted triangles over bottom surfaces.
fn project_on_surfaces(painted: &indexed_triangle_set, zs: &[f32], volume_trafo: &[f64; 16], (want_top, want_bottom): (bool, bool)) -> Projection {
    let slabs = |zs: &[f32]| slice_mesh_slabs_trafo(painted, zs, volume_trafo, want_top, want_bottom, &|| {});
    let vertices_transformed = transform_mesh_vertices_for_slicing(painted, volume_trafo);
    // is_volume_sinking(painted, volume_trafo)
    if zs.is_empty() || !vertices_transformed.iter().any(|vertex| vertex.z < SINKING_Z_THRESHOLD) {
        let (top, bottom) = slabs(zs);
        return Projection { top, bottom };
    }
    let mut zs_sinking = vec![0f32];
    zs_sinking.extend_from_slice(zs);
    let (mut top, mut bottom) = slabs(&zs_sinking);
    // MeshSlicingParams slicing_params; slicing_params.trafo = volume_trafo; the slicer leaves the junctions of coplanar
    // triangles out where the engine's does.
    let slicing_params = MeshSlicingParams { frame_trafo: Some(*volume_trafo), ..Default::default() };
    let bottom_slice = if libslic3r::faithful_gate("PAINT_SINKING_BOTTOM_SLICER") {
        painted.slice_mesh((zs[0], &slicing_params))
    } else {
        slice_mesh_at_z_transformed(painted, &vertices_transformed, zs[0])
    };
    if want_top {
        top.remove(0);
    }
    if want_bottom {
        bottom.remove(0);
        bottom[0] = union_2(&bottom[0], &bottom_slice);
    }
    Projection { top, bottom }
}

/// MultiMaterialSegmentation.cpp:1218-1330: the painted triangles of every color on the top and the bottom surfaces, `[state]`,
/// those that are `wanted`; without what is too small to print and what another layer covers.
pub fn project_painted_surfaces(
    print_object: &PrintObject,
    input_expolygons: &[ExPolygons],
    num_facets_states: usize,
    wanted: (bool, bool),
) -> Result<Vec<Projection>> {
    let layers = print_object.layers();
    let num_layers = layers.len();
    let zs: Vec<f32> = layers.iter().map(|layer| layer.slice_z as f32).collect();
    let mut raw = vec![Projection::default(); num_facets_states];
    for (i, (state, painted)) in print_object.painted_submeshes_strict.iter().enumerate() {
        let volume_trafo = print_object.painted_strict_trafos.get(i).or(print_object.paint_tb_trafo.as_ref());
        let volume_trafo = volume_trafo.ok_or_else(|| Error::Slicing("a painted part without its place in the object".to_string()))?;
        if (*state as usize) < num_facets_states {
            raw[*state as usize].merge(project_on_surfaces(painted, &zs, volume_trafo, wanted));
        }
    }

    for projection in &mut raw {
        for (layer_idx, top) in projection.top.iter_mut().enumerate() {
            // Filter out polygons less than 0.1mm^2, because they are unprintable and causing dimples on outer primers (#7104)
            remove_small(top, min_area());
            // When the upper surface of an object is occluded, it should no longer be considered the upper surface
            if !top.is_empty() && layer_idx + 1 < num_layers {
                *top = diff(&top[..], &input_expolygons[layer_idx + 1][..]);
            }
        }
        for (layer_idx, bottom) in projection.bottom.iter_mut().enumerate() {
            remove_small(bottom, min_area());
            if !bottom.is_empty() && layer_idx > 0 {
                *bottom = diff(&bottom[..], &input_expolygons[layer_idx - 1][..]);
            }
        }
    }
    Ok(raw)
}

/// MultiMaterialSegmentation.cpp:1197-1492 `segmentation_top_and_bottom_layers()`: the paint on the top and bottom surfaces
/// and how deep it goes, `[state][layer]`.
fn segmentation_top_and_bottom_layers(print_object: &PrintObject, input_expolygons: &[ExPolygons], num_facets_states: usize) -> Result<Vec<Vec<ExPolygons>>> {
    let num_layers = input_expolygons.len();
    let layers = print_object.layers();

    // Maximum number of top / bottom layers accounts for maximum overlap of one thread group into a neighbor thread group.
    let mut granularity = 1;
    for region in (0..print_object.num_printing_regions()).filter_map(|region_id| print_object.printing_region(region_id)) {
        let config = region_config(region);
        // Clamp to >= 1: 0 means "surface layer only"; negatives would wrap to SIZE_MAX.
        let top_penetration = config.int("top_color_penetration_layers").max(1);
        let bottom_penetration = config.int("bottom_color_penetration_layers").max(1);
        granularity = granularity.max(top_penetration.max(bottom_penetration) - 1);
    }
    let granularity = granularity as usize;

    let raw = project_painted_surfaces(print_object, input_expolygons, num_facets_states, (true, true))?;

    // `triangles_by_color_top` and `shell_triangles_by_color_top` of the C++ have two halves, for the even and the odd groups of
    // `granularity` layers, and are appended to in the order of the layers within each half.
    let mut triangles = vec![vec![[ExPolygons::new(), ExPolygons::new()]; num_layers]; num_facets_states];
    let mut shell_top = triangles.clone();
    let mut shell_bottom = triangles.clone();
    let propagated = PrintObject::parallel_for(num_layers * num_facets_states, |idx| {
        let (layer_idx, color_idx) = (idx / num_facets_states, idx % num_facets_states);
        propagate(print_object, &layers[layer_idx], layer_idx, color_idx, &raw[color_idx], input_expolygons)
    })?;
    for (idx, propagated) in propagated.into_iter().enumerate() {
        let (layer_idx, color_idx) = (idx / num_facets_states, idx % num_facets_states);
        // MultiMaterialSegmentation.cpp:1439-1448: the pin before kept the groups apart; this one goes through the layers in order.
        let half = if crate::pin_e8f1aa0!("MM_SEGMENTATION") { 0 } else { (layer_idx / granularity) & 1 };
        triangles[color_idx][layer_idx] = [propagated.bottom, propagated.top];
        for (last_idx, last) in propagated.shell_top {
            shell_top[color_idx][last_idx][half].extend(last);
        }
        for (last_idx, last) in propagated.shell_bottom {
            shell_bottom[color_idx][last_idx][half].extend(last);
        }
    }

    merge_painted_surfaces(num_layers, num_facets_states, &|color_idx, layer_idx| {
        [triangles[color_idx][layer_idx].concat(), shell_top[color_idx][layer_idx].concat(), shell_bottom[color_idx][layer_idx].concat()]
    })
}

/// MultiMaterialSegmentation.cpp:1451-1489: the paint of every color on every layer, `[state][layer]`. `surfaces` gives what one
/// color has on a layer: the painted surfaces of the layer itself, then what reaches it from the top surfaces above and from
/// the bottom surfaces below.
pub fn merge_painted_surfaces(
    num_layers: usize,
    num_facets_states: usize,
    surfaces: &(dyn Fn(usize, usize) -> [ExPolygons; 3] + Sync),
) -> Result<Vec<Vec<ExPolygons>>> {
    let by_layer = PrintObject::parallel_for(num_layers, |layer_idx| {
        let mut merged = Vec::with_capacity(num_facets_states);
        let mut shells = Vec::with_capacity(num_facets_states);
        let mut painted_exploys = ExPolygons::new();
        for color_idx in 0..num_facets_states {
            let [own, shell_top, shell_bottom] = surfaces(color_idx, layer_idx);
            shells.push([shell_top, shell_bottom]);
            let own = union_ex(&own[..]);
            painted_exploys.extend(own.iter().cloned());
            merged.push(own);
        }
        painted_exploys = union_ex(&painted_exploys[..]);

        //BBS: merge the top and bottom shell layers
        for (own, shells) in merged.iter_mut().zip(&shells) {
            let [top_area, bottom_area] = shells.each_ref().map(|shell| diff_ex(&union_ex(&shell[..])[..], &painted_exploys[..]));
            own.extend(top_area);
            own.extend(bottom_area);
            *own = union_ex(&own[..]);
        }
        // Trim one region by the other if some of the regions overlap.
        let mut painted_regions = ExPolygons::new();
        for own in merged.iter_mut().skip(1) {
            *own = diff_ex(&own[..], &painted_regions[..]);
            painted_regions.extend(own.iter().cloned());
        }
        merged[0] = diff_ex(&merged[0][..], &painted_regions[..]);
        Ok(merged)
    })?;
    let mut triangles_by_color_merged = vec![Vec::with_capacity(num_layers); num_facets_states];
    for merged in by_layer {
        for (color_idx, own) in merged.into_iter().enumerate() {
            triangles_by_color_merged[color_idx].push(own);
        }
    }
    Ok(triangles_by_color_merged)
}

/// The paint of one color on the surfaces of one layer, and on the layers (by index) it goes through.
#[derive(Default)]
struct Propagated {
    top: ExPolygons,
    bottom: ExPolygons,
    shell_top: Vec<(usize, ExPolygons)>,
    shell_bottom: Vec<(usize, ExPolygons)>,
}

/// MultiMaterialSegmentation.cpp:1352-1414, for one layer and one color.
fn propagate(print_object: &PrintObject, layer: &Layer, layer_idx: usize, color_idx: usize, raw: &Projection, input_expolygons: &[ExPolygons]) -> Result<Propagated> {
    let stat = layer_color_stat(print_object, layer, color_idx)?;
    let num_layers = input_expolygons.len();
    let mut out = Propagated::default();
    // The paint `painted` on `layer_idx` in each of the layers `through`, until nothing printable is left of it.
    let shells = |painted: &ExPolygons, through: &mut dyn Iterator<Item = usize>| {
        let mut shells = Vec::new();
        let mut offset = 0f32;
        let mut layer_slices_trimmed = input_expolygons[layer_idx].clone();
        for last_idx in through {
            //BBS: offset width should be 2*spacing to avoid too narrow area which has overlap of wall line
            offset -= stat.extrusion_spacing + stat.extrusion_width;
            layer_slices_trimmed = intersection_ex(&layer_slices_trimmed[..], &input_expolygons[last_idx][..]);
            let last = opening_ex(
                &intersection_ex(&painted[..], &offset_ex(&layer_slices_trimmed[..], offset)[..])[..],
                stat.small_region_threshold,
            );
            if last.is_empty() {
                break;
            }
            shells.push((last_idx, last));
        }
        shells
    };
    // Clean up thin projections. They are not printable anyways.
    let clean = |projected: Option<&Polygons>| match projected {
        Some(projected) if !projected.is_empty() => opening_ex(&union_ex_polygons(projected)[..], stat.small_region_threshold),
        _ => ExPolygons::new(),
    };
    out.top = clean(raw.top.get(layer_idx));
    if !out.top.is_empty() {
        // for (int last_idx = int(layer_idx) - 1; last_idx > std::max(int(layer_idx - stat.top_color_penetration_layers), int(0)); --last_idx)
        let end = (layer_idx as i64 - stat.top_color_penetration_layers as i64).max(0) as usize;
        out.shell_top = shells(&out.top, &mut (end + 1..layer_idx).rev());
    }
    out.bottom = clean(raw.bottom.get(layer_idx));
    if !out.bottom.is_empty() {
        out.shell_bottom = shells(&out.bottom, &mut (layer_idx + 1..(layer_idx + stat.bottom_color_penetration_layers as usize).min(num_layers)));
    }
    Ok(out)
}

/// MultiMaterialSegmentation.cpp:1845-1888 `merge_segmented_layers()`; `top_and_bottom_layers` is `[state][layer]` or empty.
fn merge_segmented_layers(
    segmented_regions: &[Vec<ExPolygons>],
    top_and_bottom_layers: &[Vec<ExPolygons>],
    num_facets_states: usize,
) -> Result<Vec<Vec<ExPolygons>>> {
    PrintObject::parallel_for(segmented_regions.len(), |layer_idx| {
        let mut segmented_regions_merged = vec![ExPolygons::new(); num_facets_states];
        for (extruder_id, merged) in segmented_regions_merged.iter_mut().enumerate() {
            if !segmented_regions[layer_idx][extruder_id].is_empty() {
                let mut segmented_regions_trimmed = segmented_regions[layer_idx][extruder_id].clone();
                for top_and_bottom_by_extruder in top_and_bottom_layers {
                    if !top_and_bottom_by_extruder[layer_idx].is_empty() && !segmented_regions_trimmed.is_empty() {
                        segmented_regions_trimmed = diff_ex(&segmented_regions_trimmed[..], &top_and_bottom_by_extruder[layer_idx][..]);
                    }
                }
                *merged = segmented_regions_trimmed;
            }

            if let Some(top_and_bottom) = top_and_bottom_layers.get(extruder_id).map(|layers| &layers[layer_idx]).filter(|painted| !painted.is_empty()) {
                let was_top_and_bottom_empty = merged.is_empty();
                merged.extend(top_and_bottom.iter().cloned());

                // Remove dimples (#7235) appearing after merging side segmentation of the model with tops and bottoms painted layers.
                if !was_top_and_bottom_empty {
                    let epsilon = scaled_epsilon() as f32;
                    *merged = offset2_ex(&union_ex(&merged[..])[..], epsilon, -epsilon);
                }
            }
        }
        Ok(segmented_regions_merged)
    })
}
