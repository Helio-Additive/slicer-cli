//! Fill/Fill.cpp: which surfaces of a layer are filled with which pattern, flow and density, the fills themselves, the
//! lines of the sparse infill the bridges are anchored on, and the ironing.

use crate::adaptive_infill_field::AdaptiveInfillFields;
use crate::clipper_utils::*;
use crate::fill_base::{Fill, FillParams, LockRegionParam};
use crate::infill_pattern::*;
use crate::pellet_single_path::is_single_path;
use crate::print_config::{get_extruder_index, is_bbl_printer, nozzle_diameter_for_filament};
use crate::{layer_region, print_region};
use libslic3r::config::ConfigBase;
use libslic3r::extrusion_entity::{extrusion_entities_append_paths, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionRole};
use libslic3r::fill::fill_adaptive::RegionOctrees;
use libslic3r::fill::lightning::generator::Generator;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{deg2rad, get_extents, ExPolygon, ExPolygons, Polygons, Polylines};
use libslic3r::layer::Layer;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::{PrintObject, PrintObjectStep};
use libslic3r::surface::{Surface, SurfaceType};
use libslic3r::{Coord, Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::fill::{append_param, split_straight_lines, symmetric_y, ObjectOfLayers, StraightSolidFill};
use libslic3r_snapmaker::flow::new_from_config_width;
use libslic3r_snapmaker::libslic3r::{scale_, scaled_epsilon, std_sort};
use libslic3r_snapmaker::perimeter_generator::union_ex_2;
use libslic3r_snapmaker::print_object::throw_if_canceled;
use std::f64::consts::PI;

// PrintConfig.hpp `enum class IroningType`
const IRONING_TYPE_NO_IRONING: i32 = 0;
const IRONING_TYPE_TOP_SURFACES: i32 = 1;
const IRONING_TYPE_TOPMOST_ONLY: i32 = 2;
const IRONING_TYPE_ALL_SOLID: i32 = 3;

/// What the fills of a layer read from the object through `Layer::object()`.
pub struct FilledObject<'a> {
    pub object: &'a PrintObject,
    layers: ObjectOfLayers,
}

impl<'a> FilledObject<'a> {
    pub fn new(object: &'a PrintObject) -> Self {
        Self { object, layers: ObjectOfLayers::new(object) }
    }

    /// `trafo().matrix()`: the elements (1, 0) and (0, 0).
    pub fn trafo_x_axis(&self) -> (f64, f64) {
        self.layers.trafo_x_axis
    }

    /// Fill.cpp:84-252 `double calculate_infill_rotation_angle(const PrintObject* object, size_t layer_id, const double&
    /// fixed_infill_angle, const std::string& template_string)`, in radians: Snapmaker Orca's, with the layers counted and
    /// measured from the bottom of the object when it stands on a raft.
    pub fn calculate_infill_rotation_angle(&self, layer_id: usize, fixed_infill_angle: f64, template_string: &str) -> Result<f64> {
        let object_config = self.object.config().engine_options.get();
        // Convert the id to an index. Layer::id() counts the raft layers, object->layers() does not.
        let layer_id = layer_id.saturating_sub(self.layers.first_layer_id);
        // slicing_parameters().object_print_z_min: the raft height, or 0 without a raft.
        let print_z_offset = self.object.raft_lift.map_or(0., |(_, object_print_z_min)| object_print_z_min);
        libslic3r_snapmaker::fill::calculate_infill_rotation_angle(&self.layers, object_config, layer_id, fixed_infill_angle, template_string, print_z_offset)
    }
}

/// Fill.cpp:254-405 `struct SurfaceFillParams`
#[derive(Clone, Copy)]
struct SurfaceFillParams {
    /// Zero based extruder ID.
    extruder: u32,
    /// Infill pattern, adjusted for the density etc.
    pattern: InfillPattern,

    // FillBase
    /// in unscaled coordinates
    spacing: f64,
    /// infill / perimeter overlap, in unscaled coordinates
    overlap: f64,
    /// Angle as provided by the region config, in radians.
    angle: f32,
    /// Orca: the angle is absolute and does not alternate from layer to layer.
    fixed_angle: bool,
    /// Is bridging used for this fill? Bridging parameters may be used even if this->flow.bridge() is not set.
    bridge: bool,
    /// Non-negative for a bridge.
    bridge_angle: f32,

    // FillParams
    density: f32,
    /// Infill line multiplier count.
    multiline: i32,
    /// Pellet printers (GingerSlicer): join the infill into one path.
    connect_polygons: bool,
    /// Length of the infill anchor along the perimeter line.
    /// 1000mm is roughly the maximum length line that fits into a 32bit coord_t.
    anchor_length: f32,
    anchor_length_max: f32,

    /// width, height of extrusion, nozzle diameter, is bridge
    /// For the output, for fill generator.
    flow: Flow,

    /// For the output
    extrusion_role: ExtrusionRole,

    /// Infill speed setting for the effective extrusion role.
    role_speed: f32,

    // Params for lattice infill angles
    lateral_lattice_angle_1: f32,
    lateral_lattice_angle_2: f32,
    infill_lock_depth: f32,
    skin_infill_depth: f32,
    symmetric_infill_y_axis: bool,

    /// Top fill for 3D honeycomb
    infill_complete_top: bool,

    /// Params for Lateral honeycomb
    infill_overhang_angle: f32,

    /// For Gyroid: when true, use the parameterized "optimized" wave.
    gyroid_optimized: bool,

    /// For TPMS: grade the density from the surface to the interior of the object.
    adaptive_infill_mode: AdaptiveInfillMode,
    adaptive_infill_interior_density: f32,
    adaptive_infill_gradient: AdaptiveInfillGradient,

    /// Orca: corner smoothing factor in the range [0, 1].
    smooth_factor: f64,

    center_of_surface_pattern: CenterOfSurfacePattern,
    separated_infills: bool,

    /// Orca: forced print order of surface fill loops/fragments for center-based patterns.
    fill_order: SurfaceFillOrder,
}

impl Default for SurfaceFillParams {
    fn default() -> Self {
        Self {
            extruder: 0,
            pattern: InfillPattern::from_int(0),
            spacing: 0.,
            overlap: 0.,
            angle: 0.,
            fixed_angle: false,
            bridge: false,
            bridge_angle: 0.,
            density: 0.,
            multiline: 1,
            connect_polygons: false,
            anchor_length: 1000.,
            anchor_length_max: 1000.,
            flow: Flow::default_constructed(),
            extrusion_role: ExtrusionRole::None,
            role_speed: 0.,
            lateral_lattice_angle_1: 0.,
            lateral_lattice_angle_2: 0.,
            infill_lock_depth: 0.,
            skin_infill_depth: 0.,
            symmetric_infill_y_axis: false,
            infill_complete_top: false,
            infill_overhang_angle: 60.,
            gyroid_optimized: false,
            adaptive_infill_mode: AdaptiveInfillMode::Disabled,
            adaptive_infill_interior_density: 0.,
            adaptive_infill_gradient: AdaptiveInfillGradient::Linear,
            smooth_factor: 0.,
            center_of_surface_pattern: CenterOfSurfacePattern::EachSurface,
            separated_infills: false,
            fill_order: SurfaceFillOrder::Default,
        }
    }
}

impl SurfaceFillParams {
    /// Fill.cpp:330-372 `operator<`
    fn less(&self, rhs: &Self) -> bool {
        // Sort first by decreasing bridging angle, so that the bridges are processed with priority when trimming one layer by the other.
        if self.bridge_angle != rhs.bridge_angle {
            return self.bridge_angle > rhs.bridge_angle;
        }
        macro_rules! return_compare_non_equal {
            ($($key:expr),+ $(,)?) => {
                $({
                    let key = $key;
                    let (lhs_key, rhs_key) = (key(self), key(rhs));
                    if lhs_key < rhs_key {
                        return true;
                    }
                    if lhs_key > rhs_key {
                        return false;
                    }
                })+
            };
        }
        return_compare_non_equal!(
            |p: &Self| p.extruder,
            |p: &Self| p.pattern as u32,
            |p: &Self| p.spacing,
            |p: &Self| p.overlap,
            |p: &Self| p.angle,
            |p: &Self| p.fixed_angle,
            |p: &Self| p.density,
            |p: &Self| p.multiline,
            |p: &Self| p.connect_polygons,
            |p: &Self| p.anchor_length,
            |p: &Self| p.anchor_length_max,
            |p: &Self| p.flow.width(),
            |p: &Self| p.flow.height(),
            |p: &Self| p.flow.nozzle_diameter(),
            |p: &Self| p.bridge,
            |p: &Self| p.extrusion_role as u32,
            |p: &Self| p.role_speed,
            |p: &Self| p.lateral_lattice_angle_1,
            |p: &Self| p.lateral_lattice_angle_2,
            |p: &Self| p.symmetric_infill_y_axis,
            |p: &Self| p.infill_complete_top,
            |p: &Self| p.infill_lock_depth,
            |p: &Self| p.skin_infill_depth,
            |p: &Self| p.infill_overhang_angle,
            |p: &Self| p.gyroid_optimized,
            |p: &Self| p.adaptive_infill_mode,
            |p: &Self| p.adaptive_infill_interior_density,
            |p: &Self| p.adaptive_infill_gradient,
            |p: &Self| p.smooth_factor,
            |p: &Self| p.center_of_surface_pattern,
            |p: &Self| p.separated_infills,
            |p: &Self| p.fill_order,
        );
        false
    }
}

/// `std::set<SurfaceFillParams>`: the elements in the order they came, and that order sorted.
#[derive(Default)]
struct SurfaceFillParamsSet {
    elements: Vec<SurfaceFillParams>,
    sorted: Vec<usize>,
}

impl SurfaceFillParamsSet {
    /// `find(params)`, `insert(it_params, params)`: the number of the element.
    fn find_or_insert(&mut self, params: &SurfaceFillParams) -> usize {
        let at = self.sorted.partition_point(|i| self.elements[*i].less(params));
        if let Some(&i) = self.sorted.get(at) {
            if !params.less(&self.elements[i]) {
                return i;
            }
        }
        self.elements.push(*params);
        self.sorted.insert(at, self.elements.len() - 1);
        self.elements.len() - 1
    }
}

/// Fill.cpp:407-417 `struct SurfaceFill`
struct SurfaceFill {
    region_id: usize,
    /// `Surface(stCount, ExPolygon())` until a surface is put into it.
    surface: Surface,
    expolygons: ExPolygons,
    params: SurfaceFillParams,
    // BBS
    region_id_group: Vec<usize>,
    no_overlap_expolygons: ExPolygons,
}

impl SurfaceFill {
    fn new(params: SurfaceFillParams) -> Self {
        Self {
            region_id: usize::MAX,
            surface: Surface::new(SurfaceType::Perimeter, ExPolygon::default()),
            expolygons: ExPolygons::new(),
            params,
            region_id_group: Vec::new(),
            no_overlap_expolygons: ExPolygons::new(),
        }
    }
}

/// Fill.cpp:668-907 `void split_solid_surface(size_t layer_id, const SurfaceFill &fill, ExPolygons &normal_infill,
/// ExPolygons &narrow_infill)`: the normal and the narrow areas, both empty when the fill is not split.
fn split_solid_surface(layer_id: usize, fill: &SurfaceFill) -> (ExPolygons, ExPolygons) {
    use InfillPattern::*;
    if matches!(fill.params.pattern, Rectilinear | Monotonic | MonotonicLine | AlignedRectilinear) {
        return split_straight_lines(
            layer_id,
            &StraightSolidFill {
                expolygons: &fill.expolygons,
                aligned: fill.params.pattern == AlignedRectilinear,
                angle: fill.params.angle,
                spacing: fill.params.spacing,
                overlap: fill.params.overlap,
                thickness_layers: fill.surface.thickness_layers,
                // Expand the normal infills to avoid gaps between normal and narrow infills.
                // The inner_area was shrunk by scaled_spacing * 0.5, so we need to expand
                // by at least that amount to ensure proper coverage and avoid gaps.
                expansion: 0.5,
            },
        );
    }

    // ORCA: For non-line patterns, split by a geometric "core" so only thin areas get rerouted.
    let scaled_spacing = scale_(fill.params.spacing) as Coord as f32;
    let mut normal_infill = ExPolygons::new();
    let mut narrow_infill = ExPolygons::new();
    for expolygon in &fill.expolygons {
        let filled_area = expolygon.to_polygons();

        // "Core" area: open (erode+dilate) to drop thin features, then clamp back to the original polygon.
        let inner_area = intersection(filled_area.as_slice(), opening(filled_area.as_slice(), (scaled_spacing, scaled_spacing)).as_slice());

        if inner_area.is_empty() {
            narrow_infill.push(expolygon.clone());
            continue;
        }

        let inner_ex = union_ex_polygons(&inner_area);
        let expolys = std::slice::from_ref(expolygon);
        narrow_infill.extend(diff_ex(expolys, inner_ex.as_slice())); // narrow infill area
        normal_infill.extend(intersection_ex(expolys, inner_ex.as_slice())); // normal infill area
    }
    (normal_infill, narrow_infill)
}

/// Fill.cpp:909-1303 `std::vector<SurfaceFill> group_fills(const Layer &layer, LockRegionParam &lock_param)`
fn group_fills(layer: &Layer, object: &FilledObject, lock_param: &mut LockRegionParam) -> Result<Vec<SurfaceFill>> {
    use InfillPattern::*;
    let mut surface_fills: Vec<SurfaceFill> = Vec::new();
    // Fill in a map of a region & surface to SurfaceFillParams.
    let mut set_surface_params = SurfaceFillParamsSet::default();
    let mut region_to_surface_params: Vec<Vec<Option<usize>>> = Vec::with_capacity(layer.regions().len());
    // One for all surfaces: what is not set for a surface is what an earlier one had.
    let mut params = SurfaceFillParams::default();
    let object_config = layer.object().config().engine_options.get();
    let print_config = layer.object().print().config().engine_options.get();

    for layerm in layer.regions() {
        let region_config = layerm.region().config().engine_options.get();
        let pattern_of = |key: &str| InfillPattern::from_int(region_config.int(key));
        let mut surface_params = vec![None; layerm.fill_surfaces.surfaces.len()];
        for (surface, surface_params) in layerm.fill_surfaces.surfaces.iter().zip(&mut surface_params) {
            if surface.surface_type == SurfaceType::InternalVoid {
                continue;
            }
            let is_internal_bridge = surface.surface_type == SurfaceType::InternalBridge;
            let extrusion_role = if surface.is_top() {
                FlowRole::TopSolidInfill
            } else if surface.is_solid() {
                FlowRole::SolidInfill
            } else {
                FlowRole::Infill
            };
            let is_bridge = layer.id() > 0 && surface.is_bridge();
            let region_extruder = print_region::extruder(region_config, extrusion_role).map_err(Error::Config)?;
            params.extruder = region_extruder;
            params.pattern = pattern_of("sparse_infill_pattern");
            params.density = region_config.float("sparse_infill_density") as f32;
            params.lateral_lattice_angle_1 = region_config.float("lateral_lattice_angle_1") as f32;
            params.lateral_lattice_angle_2 = region_config.float("lateral_lattice_angle_2") as f32;
            params.infill_overhang_angle = region_config.float("infill_overhang_angle") as f32;
            params.center_of_surface_pattern = CenterOfSurfacePattern::from_int(region_config.int("center_of_surface_pattern"));
            if params.pattern == LockedZag {
                params.infill_lock_depth = scale_(region_config.float("infill_lock_depth")) as f32;
                params.skin_infill_depth = scale_(region_config.float("skin_infill_depth")) as f32;
            }
            if matches!(params.pattern, CrossZag | LockedZag | ZigZag) {
                params.symmetric_infill_y_axis = region_config.boolean("symmetric_infill_y_axis");
            } else if params.pattern == Honeycomb3D {
                params.infill_complete_top = region_config.boolean("infill_complete_top");
            }

            if surface.is_solid() {
                if surface.is_external() && !is_bridge {
                    if surface.is_top() {
                        params.pattern = pattern_of("top_surface_pattern");
                        params.density = region_config.float("top_surface_density") as f32;
                        if params.density <= 0. {
                            continue;
                        }
                    } else {
                        // Surface is bottom
                        params.pattern = pattern_of("bottom_surface_pattern");
                        params.density = region_config.float("bottom_surface_density") as f32;
                    }
                } else if surface.is_solid_infill() {
                    params.pattern = pattern_of("internal_solid_infill_pattern");
                    params.density = 100.;
                } else {
                    params.pattern = if matches!(pattern_of("top_surface_pattern"), Monotonic | MonotonicLine) { Monotonic } else { Rectilinear };
                    params.density = 100.;
                }
            } else if params.density <= 0. {
                continue;
            }

            params.extrusion_role = ExtrusionRole::InternalInfill;
            if is_bridge {
                params.extrusion_role = if is_internal_bridge { ExtrusionRole::InternalBridgeInfill } else { ExtrusionRole::BridgeInfill };
            } else if surface.is_solid() {
                params.extrusion_role = if surface.is_top() {
                    ExtrusionRole::TopSolidInfill
                } else if surface.is_bottom() {
                    ExtrusionRole::BottomSurface
                } else {
                    ExtrusionRole::SolidInfill
                };
            }
            match params.extrusion_role {
                ExtrusionRole::TopSolidInfill => params.extruder = region_config.int("top_surface_filament_id") as u32,
                ExtrusionRole::BottomSurface => params.extruder = region_config.int("bottom_surface_filament_id") as u32,
                ExtrusionRole::SolidInfill => params.extruder = region_config.int("internal_solid_filament_id") as u32,
                _ => {}
            }
            // Orca: forced fill order applies only to top/bottom surfaces filled with a
            // center-based pattern; everything else stays at Default to keep batching together.
            if matches!(params.pattern, Concentric | SpiralInset | ArchimedeanChords | OctagramSpiral) {
                if params.extrusion_role == ExtrusionRole::TopSolidInfill {
                    params.fill_order = SurfaceFillOrder::from_int(region_config.int("top_surface_fill_order"));
                } else if params.extrusion_role == ExtrusionRole::BottomSurface {
                    params.fill_order = SurfaceFillOrder::from_int(region_config.int("bottom_surface_fill_order"));
                }
            }
            let is_sparse_infill = params.extrusion_role == ExtrusionRole::InternalInfill;
            // Orca: apply fill multiline only for sparse infill
            params.multiline = if is_sparse_infill { region_config.int("fill_multiline") } else { 1 };
            // Pellet printers (GingerSlicer): only patterns made of lines can be joined.
            params.connect_polygons = is_single_path(layer.object().print().config().engine_options.get(), region_config)
                && match params.extrusion_role {
                    ExtrusionRole::InternalInfill => matches!(
                        InfillPattern::from_int(region_config.int("sparse_infill_pattern")),
                        Rectilinear | AlignedRectilinear | Grid | Triangles | Stars | Cubic | QuarterCubic | ZigZag | CrossZag | LockedZag | Lightning
                    ),
                    role => matches!(role, ExtrusionRole::SolidInfill | ExtrusionRole::TopSolidInfill | ExtrusionRole::BottomSurface),
                };

            // Orca: Pass through separated_infills only where it can move the pattern.
            params.separated_infills = region_config.boolean("separated_infills")
                && is_separable_infill_pattern(params.pattern)
                && !matches!(params.extrusion_role, ExtrusionRole::TopSolidInfill | ExtrusionRole::BottomSurface);

            // Orca: only the TPMS sparse infill is graded; reset otherwise, as params is reused.
            params.adaptive_infill_mode = if is_adaptive_infill_pattern(params.pattern) && is_sparse_infill {
                AdaptiveInfillMode::from_int(region_config.int("adaptive_infill_mode"))
            } else {
                AdaptiveInfillMode::Disabled
            };
            let adaptive_infill_mode = params.adaptive_infill_mode != AdaptiveInfillMode::Disabled;
            params.adaptive_infill_interior_density = if adaptive_infill_mode { 1f32.max(region_config.float("adaptive_infill_interior_density") as f32) } else { 0. };
            params.adaptive_infill_gradient = if adaptive_infill_mode {
                AdaptiveInfillGradient::from_int(region_config.int("adaptive_infill_gradient"))
            } else {
                AdaptiveInfillGradient::Linear
            };

            // Pass through gyroid_optimized only when the effective pattern is Gyroid,
            // so non-Gyroid fills do not differ in SurfaceFillParams by an irrelevant flag
            // (which would unnecessarily split fill batching). Adaptive density replaces it.
            // Stored on SurfaceFillParams; copied to FillParams during conversion.
            params.gyroid_optimized = params.pattern == Gyroid && region_config.boolean("gyroid_optimized") && !adaptive_infill_mode;

            if is_sparse_infill {
                let rotate_template = region_config.string("sparse_infill_rotate_template");
                params.angle = object.calculate_infill_rotation_angle(layer.id(), region_config.float("infill_direction"), rotate_template)? as f32;
                params.fixed_angle = !rotate_template.is_empty();

                // Orca: the smoothing factor only applies to the sparse infill patterns that
                // implement it. The fills clamp and validate the value themselves.
                if is_smoothable_infill_pattern(params.pattern, params.multiline) {
                    params.smooth_factor = 0.01 * region_config.float("sparse_infill_smooth_factor");
                }
            } else {
                let top_layer_direction = region_config.float("top_layer_direction");
                let bottom_layer_direction = region_config.float("bottom_layer_direction");
                let top_layer_direction_set = surface.is_top() && top_layer_direction >= 0.;
                let bottom_layer_direction_set = surface.is_bottom() && bottom_layer_direction >= 0.;
                if top_layer_direction_set || bottom_layer_direction_set {
                    params.angle = deg2rad(if top_layer_direction_set { top_layer_direction } else { bottom_layer_direction }) as f32;
                    params.fixed_angle = true;
                } else {
                    let rotate_template = region_config.string("solid_infill_rotate_template");
                    params.angle = object.calculate_infill_rotation_angle(layer.id(), region_config.float("solid_infill_direction"), rotate_template)? as f32;
                    params.fixed_angle = !rotate_template.is_empty();
                }
            }
            params.bridge_angle = surface.bridge_angle.unwrap_or(-1.) as f32;

            // ORCA: Align infill angle to model
            if region_config.boolean("align_infill_direction_to_model") {
                let (m10, m00) = object.trafo_x_axis();
                params.angle += (m10 as f32).atan2(m00 as f32);
            }

            // Calculate the actual flow we'll be using for this infill.
            params.bridge = is_bridge || Fill::use_bridge_flow(params.pattern);
            let is_thick_bridge =
                surface.is_bridge() && object_config.boolean(if is_internal_bridge { "thick_internal_bridges" } else { "thick_bridges" });
            let surface_height = if surface.thickness == -1. { layer.height } else { surface.thickness };
            params.flow = if params.bridge {
                //Orca: enable thick bridge based on config
                layer_region::bridging_flow(layerm, extrusion_role, is_thick_bridge, layer.height)?
            } else {
                layerm.flow(extrusion_role, surface_height)?
            };

            let extruder_id = get_extruder_index(print_config, params.extruder);
            params.role_speed = match params.extrusion_role {
                ExtrusionRole::BridgeInfill => region_config.float_at("bridge_speed", extruder_id),
                ExtrusionRole::InternalBridgeInfill => region_config.get_abs_value_at("internal_bridge_speed", extruder_id).map_err(|e| Error::Config(format!("{e:?}")))?,
                ExtrusionRole::InternalInfill => region_config.float_at("sparse_infill_speed", extruder_id),
                ExtrusionRole::TopSolidInfill => region_config.float_at("top_surface_speed", extruder_id),
                ExtrusionRole::SolidInfill => region_config.float_at("internal_solid_infill_speed", extruder_id),
                _ => 0.,
            } as f32;
            // Calculate flow spacing for infill pattern generation.
            if surface.is_solid() || is_bridge {
                params.spacing = params.flow.spacing();
                // Don't limit anchor length for solid or bridging infill.
                params.anchor_length = 1000.;
                params.anchor_length_max = 1000.;
            } else {
                // Internal infill. Calculating infill line spacing independent of the current layer height and 1st layer status,
                // so that internall infill will be aligned over all layers of the current region.
                params.spacing = print_region::flow_of(print_config, object_config, region_config, FlowRole::Infill, object_config.float("layer_height"), false)
                    .map_err(Error::Config)?
                    .spacing();
                // Anchor a sparse infill to inner perimeters with the following anchor length:
                let anchor = |key: &str, spacing: f64| {
                    let anchor = region_config.float_or_percent(key);
                    let length = anchor.value as f32;
                    if anchor.percent {
                        (length as f64 * 0.01 * spacing) as f32
                    } else {
                        length
                    }
                };
                params.anchor_length = anchor("infill_anchor", params.spacing);
                params.anchor_length_max = anchor("infill_anchor_max", params.spacing);
                params.anchor_length = if params.anchor_length_max < params.anchor_length { params.anchor_length_max } else { params.anchor_length };
            }

            //get locked region param
            if params.pattern == LockedZag {
                let nozzle_diameter = nozzle_diameter_for_filament(print_config, region_extruder as i32, is_bbl_printer(print_config)) as f32;
                let flow_of_width = |key: &str| -> Result<Flow> {
                    if params.bridge {
                        Ok(params.flow)
                    } else {
                        Ok(new_from_config_width(extrusion_role, region_config.float_or_percent(key), nozzle_diameter, surface_height as f32)?)
                    }
                };
                // `Flow::operator<`
                let flow_mm3_per_mm = |flow: &Flow| flow.mm3_per_mm().unwrap_or_default();
                let flow_less = |a: &Flow, b: &Flow| flow_mm3_per_mm(a) < flow_mm3_per_mm(b);
                let density = |key: &str| (0.01 * region_config.float(key)) as f32;
                //add skin flow
                append_param(&mut lock_param.skin_flow_params, flow_of_width("skin_infill_line_width")?, flow_less, &surface.expolygon);
                // add skeleton flow
                append_param(&mut lock_param.skeleton_flow_params, flow_of_width("skeleton_infill_line_width")?, flow_less, &surface.expolygon);
                // add skin density
                append_param(&mut lock_param.skin_density_params, density("skin_infill_density"), |a, b| a < b, &surface.expolygon);
                append_param(&mut lock_param.skeleton_density_params, density("skeleton_infill_density"), |a, b| a < b, &surface.expolygon);
            }

            *surface_params = Some(set_surface_params.find_or_insert(&params));
        }
        region_to_surface_params.push(surface_params);
    }

    // `SurfaceFillParams::idx`
    let mut idx = vec![0; set_surface_params.elements.len()];
    for &element in &set_surface_params.sorted {
        idx[element] = surface_fills.len();
        surface_fills.push(SurfaceFill::new(set_surface_params.elements[element]));
    }

    for (region_id, layerm) in layer.regions().iter().enumerate() {
        for (surface, element) in layerm.fill_surfaces.surfaces.iter().zip(&region_to_surface_params[region_id]) {
            let Some(element) = element else { continue };
            let fill = &mut surface_fills[idx[*element]];
            if fill.region_id == usize::MAX {
                fill.region_id = region_id;
                fill.surface = surface.clone();
                fill.surface.bridge_angle = (fill.params.bridge_angle >= 0.).then_some(fill.params.bridge_angle as f64);
                fill.expolygons.push(std::mem::take(&mut fill.surface.expolygon));
                //BBS
                fill.region_id_group.push(region_id);
                fill.no_overlap_expolygons = layerm.fill_no_overlap_expolygons.clone();
            } else {
                fill.expolygons.push(surface.expolygon.clone());
                //BBS
                if !fill.region_id_group.contains(&region_id) {
                    fill.region_id_group.push(region_id);
                    fill.no_overlap_expolygons = union_ex_2(&fill.no_overlap_expolygons, &layerm.fill_no_overlap_expolygons);
                }
            }
        }
    }

    {
        let mut all_polygons = Polygons::new();
        let last = surface_fills.len().wrapping_sub(1);
        for (i, fill) in surface_fills.iter_mut().enumerate() {
            if fill.expolygons.is_empty() {
                continue;
            }
            if fill.expolygons.len() > 1 || !all_polygons.is_empty() {
                let polys = to_polygons(&fill.expolygons);
                // Make a union of polygons, use a safety offset, subtract the preceding polygons.
                // Bridges are processed first (see SurfaceFill::operator<())
                fill.expolygons =
                    if all_polygons.is_empty() { union_safety_offset_ex(polys.as_slice()) } else { diff_ex_safety(polys.as_slice(), all_polygons.as_slice()) };
                all_polygons.extend(polys);
            } else if i != last {
                all_polygons.extend(to_polygons(&fill.expolygons));
            }
        }
    }

    // Fill.cpp:1182-1264 grows narrow areas into the internal voids (`has_internal_voids`). It collects the voids from the
    // surface fills, and none of them is one: the loops above leave the surfaces of type stInternalVoid out. So there are
    // no voids and nothing grows.

    // BBS: detect narrow internal solid infill area and use ipConcentricInternal pattern instead
    if object_config.boolean("detect_narrow_internal_solid_infill") {
        for i in 0..surface_fills.len() {
            if surface_fills[i].surface.surface_type != SurfaceType::InternalSolid {
                continue;
            }

            let (normal_infill, narrow_infill) = split_solid_surface(layer.id(), &surface_fills[i]);

            if narrow_infill.is_empty() {
                // BBS: has no narrow expolygon
                continue;
            } else if normal_infill.is_empty() {
                // BBS: all expolygons are narrow, directly change the fill pattern
                surface_fills[i].params.pattern = ConcentricInternal;
            } else {
                // BBS: some expolygons are narrow, spilit surface_fills[i] and rearrange the expolygons
                let mut narrow = SurfaceFill::new(SurfaceFillParams { pattern: ConcentricInternal, ..surface_fills[i].params });
                narrow.region_id = surface_fills[i].region_id;
                narrow.surface.surface_type = SurfaceType::InternalSolid;
                narrow.surface.thickness = surface_fills[i].surface.thickness;
                narrow.region_id_group = surface_fills[i].region_id_group.clone();
                narrow.no_overlap_expolygons = surface_fills[i].no_overlap_expolygons.clone();
                // BBS: move the narrow expolygons to new surface_fills.back();
                narrow.expolygons = narrow_infill;
                surface_fills.push(narrow);
                // BBS: delete the narrow expolygons from old surface_fills
                surface_fills[i].expolygons = normal_infill;
            }
        }
    }

    Ok(surface_fills)
}

/// Fill.cpp:1306-1329 `infill_body`. Orca: the separated body of the object that the part of a fill belongs to, for the fills
/// that are laid out for each body on its own.
fn infill_body(layer: &Layer, fill: &SurfaceFill, expoly: &ExPolygon) -> Option<usize> {
    let params = &fill.params;
    let per_model = matches!(params.extrusion_role, ExtrusionRole::TopSolidInfill | ExtrusionRole::BottomSurface)
        && params.center_of_surface_pattern == CenterOfSurfacePattern::EachModel
        && matches!(params.pattern, InfillPattern::ArchimedeanChords | InfillPattern::OctagramSpiral);
    let mut body = None;
    if per_model || params.separated_infills || is_octree_infill_pattern(params.pattern) {
        let bbox = get_extents(std::slice::from_ref(expoly));
        let mut best_overlap = 0.;
        for (i, &component_id) in layer.lslices_separated_component_ids.iter().enumerate().take(layer.lslices.len()) {
            if !layer.lslices_bboxes[i].overlap(&bbox) {
                continue;
            }
            let shared = intersection_ex(std::slice::from_ref(&layer.lslices[i]), std::slice::from_ref(expoly));
            let overlap = shared.iter().fold(0., |sum, expolygon| sum + expolygon.area());
            if overlap > best_overlap {
                best_overlap = overlap;
                body = Some(component_id);
            }
        }
    }
    body
}

/// The filler of a surface fill as `Layer::make_fills` (Fill.cpp:1370-1425) and
/// `Layer::generate_sparse_infill_polylines_for_anchoring` (Fill.cpp:1599-1640) make it.
fn new_filler<'a>(layer: &'a Layer, object: &FilledObject<'a>, surface_fill: &SurfaceFill, layer_id: usize, lightning_generator: Option<&'a Generator>) -> Fill<'a> {
    let params = &surface_fill.params;
    let layerm = &layer.regions()[surface_fill.region_id];
    let region_config = layerm.region().config().engine_options.get();
    // Create the filler object.
    let mut f = Fill::new_from_type(params.pattern);
    f.base.set_bounding_box(&object.layers.bounding_box);
    f.base.layer_id = layer_id;
    f.dont_alternate_fill_direction = dont_alternate_fill_direction(region_config);
    f.base.z = layer.print_z;
    f.base.angle = params.angle;
    f.fixed_angle = params.fixed_angle;
    f.adaptive_infill_field = AdaptiveInfillFields::of_object(object.object, params.adaptive_infill_mode);
    f.print_config = Some(layer.object().print().config().engine_options.get());
    f.print_object_config = Some(layer.object().config().engine_options.get());
    if params.pattern == InfillPattern::Lightning {
        f.generator = lightning_generator;
    }
    // calculate flow spacing for infill pattern generation
    let mut link_max_length = 0.;
    if !params.bridge && params.density > 80. {
        // 80%
        link_max_length = 3. * f.base.spacing;
    }

    // Maximum length of the perimeter segment linking two infill lines.
    f.base.link_max_length = scale_(link_max_length) as Coord;
    // Used by the concentric infill pattern to clip the loops to create extrusion paths.
    f.base.loop_clipping = scale_(region_config.float_or_percent("seam_gap").get_abs_value(params.flow.nozzle_diameter())) as Coord;
    f
}

/// `zaa_enabled && zaa_dont_alternate_fill_direction`
fn dont_alternate_fill_direction(region_config: &DynamicPrintConfig) -> bool {
    region_config.boolean("zaa_enabled") && region_config.boolean("zaa_dont_alternate_fill_direction")
}

/// Orca: the box and the octree of the body the part of a fill belongs to, else those of the object.
fn set_body<'a>(f: &mut Fill<'a>, layer: &Layer, object: &FilledObject, surface_fill: &SurfaceFill, expoly: &ExPolygon, octrees: Option<&'a RegionOctrees>) {
    let body = infill_body(layer, surface_fill, expoly);
    f.base.set_bounding_box(body.map_or(&object.layers.bounding_box, |body| &object.object.separated_body_bboxes[body]));
    f.adapt_fill_octree = octrees.and_then(|octrees| octrees.region(surface_fill.region_id)).and_then(|octrees| octrees.get(body));
}

/// The parameters that both functions set the same way. Apply half spacing using this flow's own spacing and generate
/// infill.
fn new_fill_params(layer: &Layer, surface_fill: &SurfaceFill) -> FillParams<'static> {
    let params = &surface_fill.params;
    FillParams {
        density: (0.01 * params.density as f64) as f32,
        multiline: params.multiline,
        connect_polygons: params.connect_polygons,
        dont_adjust: false, //  surface_fill.params.dont_adjust;
        anchor_length: params.anchor_length,
        anchor_length_max: params.anchor_length_max,
        resolution: layer.object().print().config().engine_options.get().float("resolution"),
        use_arachne: false,
        layer_height: layer.height as _,
        lateral_lattice_angle_1: params.lateral_lattice_angle_1 as _,
        lateral_lattice_angle_2: params.lateral_lattice_angle_2 as _,
        infill_overhang_angle: params.infill_overhang_angle,
        gyroid_optimized: params.gyroid_optimized,
        adaptive_infill_mode: params.adaptive_infill_mode,
        adaptive_infill_interior_density: (0.01 * params.adaptive_infill_interior_density as f64) as _,
        adaptive_infill_gradient: params.adaptive_infill_gradient,
        smooth_factor: params.smooth_factor,
        extrusion_role: params.extrusion_role,
        ..FillParams::default()
    }
}

/// Fill.cpp:1353-1543 `void Layer::make_fills(const FillAdaptive::RegionOctrees* fill_octrees, FillLightning::Generator*
/// lightning_generator)`: `fills.entities` of every region of the layer.
pub fn make_fills(layer: &Layer, object: &FilledObject, fill_octrees: Option<&RegionOctrees>, lightning_generator: Option<&Generator>) -> Result<Vec<Vec<ExtrusionEntityType>>> {
    use InfillPattern::*;
    let mut fills: Vec<Vec<ExtrusionEntityType>> = vec![Vec::new(); layer.regions().len()];
    let mut lock_param = LockRegionParam::default();
    let surface_fills = group_fills(layer, object, &mut lock_param)?;
    let print_object_config = layer.object().config().engine_options.get();

    for mut surface_fill in surface_fills {
        // Create the filler object.
        let mut f = new_filler(layer, object, &surface_fill, layer.id(), lightning_generator);
        let layerm = &layer.regions()[surface_fill.region_id];
        let region_config = layerm.region().config().engine_options.get();

        let mut params = new_fill_params(layer, &surface_fill);
        params.use_arachne = matches!(surface_fill.params.pattern, Concentric | SpiralInset | ConcentricInternal);

        // BBS
        params.flow = surface_fill.params.flow;
        params.using_internal_flow = !surface_fill.surface.is_solid() && !surface_fill.params.bridge;
        params.no_extrusion_overlap = surface_fill.params.overlap as f32;
        params.config = Some(region_config);
        params.pattern = surface_fill.params.pattern;
        params.fill_order = surface_fill.params.fill_order;

        // Orca: Checking the filling of a centered surface by drawing for each model parts
        if matches!(params.extrusion_role, ExtrusionRole::TopSolidInfill | ExtrusionRole::BottomSurface) {
            params.center_of_surface_pattern = surface_fill.params.center_of_surface_pattern;
        }
        if surface_fill.params.pattern == LockedZag {
            params.locked_zag = true;
            params.infill_lock_depth = surface_fill.params.infill_lock_depth;
            params.skin_infill_depth = surface_fill.params.skin_infill_depth;
            f.lock_param = lock_param.clone();
        }
        if matches!(surface_fill.params.pattern, CrossZag | LockedZag) {
            let infill_shift_step = scale_(region_config.float("infill_shift_step"));
            let half_layers = (f.base.layer_id / 2) as f64;
            let shift_step = if f.base.layer_id % 2 == 0 { -infill_shift_step } else { infill_shift_step };
            params.horiz_move = shift_step.mul_add(half_layers, params.horiz_move as f64) as f32;

            params.symmetric_infill_y_axis = surface_fill.params.symmetric_infill_y_axis;
        } else if surface_fill.params.pattern == ZigZag {
            params.symmetric_infill_y_axis = surface_fill.params.symmetric_infill_y_axis;
        } else if surface_fill.params.pattern == Honeycomb3D {
            params.infill_complete_top = surface_fill.params.infill_complete_top;
        }
        if surface_fill.params.pattern == Grid && !params.connect_polygons {
            params.can_reverse = false;
        }
        for mut expoly in std::mem::take(&mut surface_fill.expolygons) {
            // Orca: Reuse the body box and octree used for bridge anchoring, resetting them for each surface.
            set_body(&mut f, layer, object, &surface_fill, &expoly, fill_octrees);

            // Only the part of the layer-wide no-overlap area under this expolygon matters, so clip it to the
            // expolygon's box first (padded past the safety offset, which grows the clip side). The result is
            // identical; the cost is not: a layer split into many small fills, e.g. by colour painting,
            // otherwise intersects every one of them with the whole layer.
            let mut no_overlap_bbox = get_extents(std::slice::from_ref(&expoly));
            no_overlap_bbox.offset(scaled_epsilon());
            f.no_overlap_expolygons = intersection_ex_safety(
                clip_near(surface_fill.no_overlap_expolygons.as_slice(), &no_overlap_bbox).as_slice(),
                std::slice::from_ref(&expoly),
            );
            if params.symmetric_infill_y_axis {
                params.symmetric_y_axis = f.extended_object_bounding_box().center().x;
                symmetric_y(&mut expoly, params.symmetric_y_axis);
            }

            // Spacing is modified by the filler to indicate adjustments. Reset it for each expolygon.
            f.base.spacing = surface_fill.params.spacing;
            surface_fill.surface.expolygon = expoly;

            if surface_fill.params.bridge && surface_fill.surface.is_external() && surface_fill.params.density as f64 > 99.0 {
                params.density = (1.0 * region_config.float("bridge_density") / 100.) as f32;
                params.dont_adjust = true;
            }
            if surface_fill.surface.surface_type == SurfaceType::InternalBridge {
                params.density = (1.0 * print_object_config.float("internal_bridge_density") / 100.) as f32;
                params.dont_adjust = true;
            }
            // Orca: Elephant foot compensation for solid layers above bottommost by infill density manipulation.
            let elefant_density = (1.0 * print_object_config.float("elefant_foot_layers_density") / 100.) as f32;
            if !((elefant_density - 1.).abs() < libslic3r::libslic3r::EPSILON as f32) && surface_fill.surface.is_solid_infill() {
                let elefant_layers = print_object_config.int("elefant_foot_compensation_layers") as usize;
                let layer_id = f.base.layer_id;
                if layer_id > 0 && layer_id <= elefant_layers {
                    // Reverse calculation - The higher layer number means the higher density. Counting starts from the second layer.
                    params.density = 1. - (1. - elefant_density) * (elefant_layers - (layer_id - 1)) as f32 / elefant_layers as f32;
                }
            }
            // make fill
            f.fill_surface_extrusion(&surface_fill.surface, &params, &mut fills[surface_fill.region_id])?;
        }
    }

    // add thin fill regions
    // Unpacks the collection, creates multiple collections per path.
    // The path type could be ExtrusionPath, ExtrusionLoop or ExtrusionEntityCollection.
    // Why the paths are unpacked?
    for (layerm, fills) in layer.regions().iter().zip(&mut fills) {
        for thin_fill in &layerm.thin_fills.entities {
            let mut collection = ExtrusionEntityCollection::new();
            collection.entities.push(thin_fill.clone());
            fills.push(ExtrusionEntityType::Collection(Box::new(collection)));
        }
    }
    Ok(fills)
}

/// Fill.cpp:1545-1685 `Polylines Layer::generate_sparse_infill_polylines_for_anchoring(const FillAdaptive::RegionOctrees*
/// fill_octrees, FillLightning::Generator* lightning_generator) const`.
///
/// This produces the geometric polylines of internal sparse infill for the current layer (using the same infill pattern,
/// angle, rotation template, and spacing that normal slicing would use), but it does not create extrusion entities. The
/// returned polylines are consumed by internal-bridge detection on the next layer.
pub fn generate_sparse_infill_polylines_for_anchoring(
    layer: &Layer,
    object: &FilledObject,
    fill_octrees: Option<&RegionOctrees>,
    lightning_generator: Option<&Generator>,
) -> Result<Polylines> {
    let mut skin_inner_param = LockRegionParam::default();
    let surface_fills = group_fills(layer, object, &mut skin_inner_param)?;

    let mut sparse_infill_polylines = Polylines::new();

    for mut surface_fill in surface_fills {
        if surface_fill.surface.surface_type != SurfaceType::Internal {
            continue;
        }

        if matches!(surface_fill.params.pattern, InfillPattern::SupportBase | InfillPattern::ConcentricInternal) {
            continue;
        }

        // Create the filler object.
        // We need to subtract raft layers.
        let layer_id = layer.id() - object.layers.first_layer_id;
        let mut f = new_filler(layer, object, &surface_fill, layer_id, lightning_generator);
        // Orca: Match make_fills() when choosing the origin of plane-path patterns.
        // Without the sparse extrusion role, the filler uses each surface's bounds
        // instead of the object's bounds, so bridge anchors shift away from printed infill.
        let params = new_fill_params(layer, &surface_fill);

        for expoly in std::mem::take(&mut surface_fill.expolygons) {
            // Orca: Match the per-body box and octree of make_fills() before generating physical anchors.
            set_body(&mut f, layer, object, &surface_fill, &expoly, fill_octrees);
            // Spacing is modified by the filler to indicate adjustments. Reset it for each expolygon.
            f.base.spacing = surface_fill.params.spacing;
            surface_fill.surface.expolygon = expoly;
            if let Ok(polylines) = f.fill_surface(&surface_fill.surface, &params) {
                sparse_infill_polylines.extend(polylines);
            }
        }
    }

    Ok(sparse_infill_polylines)
}

/// Fill.cpp:1691-1704 `int Layer::choose_ironing_extruder(const PrintRegionConfig &cfg, bool spiral_mode, bool
/// is_topmost_layer)`
pub fn choose_ironing_extruder(cfg: &DynamicPrintConfig, spiral_mode: bool, is_topmost_layer: bool) -> i32 {
    let ironing_type = cfg.int("ironing_type");
    if ironing_type == IRONING_TYPE_NO_IRONING {
        return -1;
    }
    let gate = ironing_type == IRONING_TYPE_ALL_SOLID
        || ((cfg.int("top_shell_layers") > 0 || (spiral_mode && cfg.int("bottom_shell_layers") > 1))
            && (ironing_type == IRONING_TYPE_TOP_SURFACES || (ironing_type == IRONING_TYPE_TOPMOST_ONLY && is_topmost_layer)));
    if !gate {
        return -1;
    }
    cfg.int("top_surface_filament_id")
}

/// Fill.cpp:1715-1765 `struct IroningParams`
#[derive(Clone, Copy)]
struct IroningParams {
    pattern: InfillPattern,
    extruder: i32,
    just_infill: bool,
    /// Spacing of the ironing lines, also to calculate the extrusion flow from.
    line_spacing: f64,
    /// Height of the extrusion, to calculate the extrusion flow from.
    height: f64,
    speed: f64,
    angle: f64,
    fixed_angle: bool,
    inset: f64,
    layerm: usize,
}

impl IroningParams {
    #[allow(clippy::type_complexity)]
    fn sort_key(&self) -> (i32, bool, f64, f64, f64, f64, bool, f64) {
        (self.extruder, self.just_infill, self.line_spacing, self.height, self.speed, self.angle, self.fixed_angle, self.inset)
    }
}

/// Fill.cpp:1707-1932 `void Layer::make_ironing()`. Create ironing extrusions over top surfaces: what each region of the
/// layer gets at the end of its `fills.entities`.
fn make_ironing(layer: &Layer, object: &FilledObject) -> Result<Vec<Vec<ExtrusionEntityType>>> {
    // LayerRegion::slices contains surfaces marked with SurfaceType.
    // Here we want to collect top surfaces extruded with the same extruder.
    // A surface will be ironed with the same extruder to not contaminate the print with another material leaking from the nozzle.
    let mut fills: Vec<Vec<ExtrusionEntityType>> = vec![Vec::new(); layer.regions().len()];
    let print_config = layer.object().print().config().engine_options.get();
    let spiral_mode = print_config.boolean("spiral_mode");

    // First classify regions based on the extruder used.
    let mut by_extruder: Vec<IroningParams> = Vec::new();
    let default_layer_height = layer.object().config().engine_options.get().float("layer_height");

    for (region_id, layerm) in layer.regions().iter().enumerate() {
        if layerm.slices.surfaces.is_empty() {
            continue;
        }
        let config = layerm.region().config().engine_options.get();
        let extruder = choose_ironing_extruder(config, spiral_mode, layer.upper_layer_id.is_none());
        if extruder != -1 {
            // ORCA: Get filament-specific overrides if configured, otherwise use process values
            let extruder_idx = (extruder - 1) as usize;
            // (The nil value of an option of numbers is not a number.)
            let or_of_process = |filament_key: &str, key: &str| {
                let of_filament = config.float_at(filament_key, extruder_idx);
                if of_filament.is_nan() {
                    config.float(key)
                } else {
                    of_filament
                }
            };
            let top_layer_direction = config.float("top_layer_direction");
            let top_layer_direction_set = top_layer_direction >= 0.;
            let solid_infill_rotate_template = config.string("solid_infill_rotate_template");
            let top_layer_base_angle = if top_layer_direction_set {
                deg2rad(top_layer_direction)
            } else {
                object.calculate_infill_rotation_angle(layer.id(), config.float("solid_infill_direction"), solid_infill_rotate_template)?
            };
            let ironing_angle_fixed = config.boolean("ironing_angle_fixed");
            let mut ironing_angle = (if ironing_angle_fixed { 0. } else { top_layer_base_angle }) + config.float("ironing_angle") * PI / 180.;
            if config.boolean("align_infill_direction_to_model") {
                let (m10, m00) = object.trafo_x_axis();
                ironing_angle += m10.atan2(m00);
            }
            by_extruder.push(IroningParams {
                pattern: InfillPattern::from_int(config.int("ironing_pattern")),
                extruder,
                //TODO just_infill is currently not used.
                just_infill: false,
                line_spacing: IRONING_SPACING_MIN.max(or_of_process("filament_ironing_spacing", "ironing_spacing")),
                inset: or_of_process("filament_ironing_inset", "ironing_inset"),
                height: default_layer_height * 0.01 * or_of_process("filament_ironing_flow", "ironing_flow"),
                speed: or_of_process("filament_ironing_speed", "ironing_speed"),
                angle: ironing_angle,
                fixed_angle: ironing_angle_fixed || top_layer_direction_set || !solid_infill_rotate_template.is_empty(),
                layerm: region_id,
            });
        }
    }
    std_sort(&mut by_extruder, |a, b| a.sort_key() < b.sort_key());

    let fill_params = FillParams { density: 1., monotonic: true, ..FillParams::default() };
    let new_filler = |pattern: InfillPattern| {
        let mut f = Fill::new_from_type(pattern);
        f.base.set_bounding_box(&object.layers.bounding_box);
        f.base.layer_id = layer.id();
        f.base.z = layer.print_z;
        f.base.overlap = 0.;
        f
    };
    let mut f = new_filler(InfillPattern::Rectilinear);
    let mut i = 0;
    while i < by_extruder.len() {
        // Find span of regions equivalent to the ironing operation.
        let ironing_params = by_extruder[i];
        f.dont_alternate_fill_direction = dont_alternate_fill_direction(layer.regions()[ironing_params.layerm].region().config().engine_options.get());
        // Create the filler object.
        if f.pattern != ironing_params.pattern {
            f = new_filler(ironing_params.pattern);
        }

        let mut j = i + 1;
        while j < by_extruder.len() && ironing_params.sort_key() == by_extruder[j].sort_key() && ironing_params.pattern == by_extruder[j].pattern {
            j += 1;
        }

        // Create the ironing extrusions for regions <i, j)
        let nozzle_dmr = nozzle_diameter_for_filament(print_config, ironing_params.extruder, is_bbl_printer(print_config));
        // Infill and perimeter.
        // Merge top surfaces with the same ironing parameters.
        let mut polys = Polygons::new();
        let mut infills = Polygons::new();
        for ironing_params in &by_extruder[i..j] {
            let layerm = &layer.regions()[ironing_params.layerm];
            let region_config = layerm.region().config().engine_options.get();
            let iron_everything = region_config.int("ironing_type") == IRONING_TYPE_ALL_SOLID;
            let mut iron_completely = iron_everything;
            if iron_everything {
                // Check whether there is any non-solid hole in the regions.
                let internal_infill_solid = region_config.float("sparse_infill_density") > 95.;
                if layerm.fill_surfaces.surfaces.iter().any(|surface| {
                    (!internal_infill_solid && surface.surface_type == SurfaceType::Internal)
                        || matches!(surface.surface_type, SurfaceType::InternalBridge | SurfaceType::InternalVoid)
                }) {
                    // Some fill region is not quite solid. Don't iron over the whole surface.
                    iron_completely = false;
                }
            }
            for surface in &layerm.slices.surfaces {
                // Iron everything. This is likely only good for solid transparent objects.
                if iron_completely
                    || (surface.surface_type == SurfaceType::Top && (region_config.int("top_shell_layers") > 0 || spiral_mode))
                    // stBottomBridge is not being ironed on purpose, as it would likely destroy the bridges.
                    || (iron_everything && surface.surface_type == SurfaceType::Bottom && region_config.int("bottom_shell_layers") > 0)
                {
                    polys.extend(surface.expolygon.to_polygons());
                }
            }
            if iron_everything && !iron_completely {
                // Add solid fill surfaces. This may not be ideal, as one will not iron perimeters touching these
                // solid fill surfaces, but it is likely better than nothing.
                for surface in &layerm.fill_surfaces.surfaces {
                    if surface.surface_type == SurfaceType::InternalSolid {
                        infills.extend(surface.expolygon.to_polygons());
                    }
                }
            }
        }

        if !infills.is_empty() || j > i + 1 {
            // Ironing over more than a single region or over solid internal infill.
            // For IroningType::AllSolid only:
            // Add solid infill areas for layers, that contain some non-ironable infil (sparse infill, bridge infill).
            polys.append(&mut infills);
            polys = union_safety_offset(&polys);
        }
        // Trim the top surfaces with half the nozzle diameter.
        // BBS: ironing inset
        let ironing_areas_offset = if ironing_params.inset == 0. { scale_(0.5 * nozzle_dmr) as f32 as f64 } else { scale_(ironing_params.inset) };
        let ironing_areas = intersection_ex(polys.as_slice(), offset(layer.lslices.as_slice(), (-ironing_areas_offset) as f32).as_slice());

        // Create the filler object.
        f.base.spacing = ironing_params.line_spacing;
        f.base.angle = ironing_params.angle as f32;
        f.fixed_angle = ironing_params.fixed_angle;
        f.base.link_max_length = scale_(3. * f.base.spacing) as Coord;
        let extrusion_height = ironing_params.height * f.base.spacing / nozzle_dmr;
        let extrusion_width = Flow::rounded_rectangle_extrusion_width_from_spacing(nozzle_dmr, extrusion_height) as f32;
        let flow_mm3_per_mm = nozzle_dmr * extrusion_height;
        let mut surface_fill = Surface::new(SurfaceType::Top, ExPolygon::default());
        for expoly in ironing_areas {
            surface_fill.expolygon = expoly;
            let polylines = f.fill_surface(&surface_fill, &fill_params).unwrap_or_default();
            if !polylines.is_empty() {
                // Save into layer.
                let mut eec = ExtrusionEntityCollection::new();
                // Don't sort the ironing infill lines as they are monotonicly ordered.
                eec.no_sort = true;
                extrusion_entities_append_paths(&mut eec.entities, polylines, ExtrusionRole::Ironing, flow_mm3_per_mm, extrusion_width, extrusion_height as f32);
                fills[ironing_params.layerm].push(ExtrusionEntityType::Collection(Box::new(eec)));
            }
        }

        // Regions up to j were processed.
        i = j;
    }
    Ok(fills)
}

/// PrintObject.cpp:813-838 `void PrintObject::infill()`
pub fn print_object_infill(this: &mut PrintObject) -> Result<()> {
    // prerequisites
    this.prepare_infill()?;

    if this.is_step_done(PrintObjectStep::Infill) {
        return Ok(());
    }
    let fills = {
        let this = &*this;
        let object = FilledObject::new(this);
        let octrees = this.region_fill_octrees.clone();
        let layers = &this.layers;
        let make_fills = |layer_idx: usize, lightning_generator: Option<&Generator>| {
            throw_if_canceled(this)?;
            make_fills(&layers[layer_idx], &object, octrees.as_deref(), lightning_generator)
        };
        // The trees of a lightning generator are not shared between threads, so with one the layers are filled one after the
        // other.
        if let Some(outlines) = &this.lightning_infill_outlines {
            let lightning_generator = crate::fill_lightning::build_generator(this, outlines);
            (0..layers.len()).map(|layer_idx| make_fills(layer_idx, Some(&lightning_generator))).collect::<Result<Vec<_>>>()?
        } else {
            PrintObject::parallel_for(layers.len(), |layer_idx| make_fills(layer_idx, None))?
        }
    };
    for (layer, fills) in this.layers.iter_mut().zip(fills) {
        for (layerm, fills) in layer.regions_mut().iter_mut().zip(fills) {
            layerm.fills.clear();
            layerm.fills.entities = fills;
        }
    }
    throw_if_canceled(this)?;
    this.set_step_done(PrintObjectStep::Infill);
    Ok(())
}

/// PrintObject.cpp:840-858 `void PrintObject::ironing()`
pub fn print_object_ironing(this: &mut PrintObject) -> Result<()> {
    if this.is_step_done(PrintObjectStep::Ironing) {
        return Ok(());
    }
    // Ironing starting with layer 0 to support ironing all surfaces.
    let fills = {
        let this = &*this;
        let object = FilledObject::new(this);
        PrintObject::parallel_for(this.layers.len(), |layer_idx| {
            throw_if_canceled(this)?;
            make_ironing(&this.layers[layer_idx], &object)
        })?
    };
    for (layer, fills) in this.layers.iter_mut().zip(fills) {
        for (layerm, fills) in layer.regions_mut().iter_mut().zip(fills) {
            layerm.fills.entities.extend(fills);
        }
    }
    throw_if_canceled(this)?;
    this.set_step_done(PrintObjectStep::Ironing);
    Ok(())
}
