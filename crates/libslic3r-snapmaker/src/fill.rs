//! Fill/Fill.cpp: which surfaces of a layer are filled with which pattern, flow and density, the fills themselves, the
//! lines of the sparse infill the bridges are anchored on, and the ironing.

use crate::c_str::{strtod, strtol_base_0};
use crate::clipper_utils::*;
use crate::config_access::ConfigAccess;
use crate::fill_base::{Fill, FillParams, LockRegionParam};
use crate::flow::new_from_config_width;
use crate::infill_pattern::InfillPattern;
use crate::libslic3r::{scale_, std_sort, SCALING_FACTOR};
use crate::perimeter_generator::union_ex_2;
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use crate::print_object::throw_if_canceled;
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::clipper_utils::clip_clipper_polygons_with_subject_bbox_expolygons;
use libslic3r::extrusion_entity::{extrusion_entities_append_paths, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionRole};
use libslic3r::fill::fill_adaptive::Octree;
use libslic3r::fill::lightning::generator::Generator;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{deg2rad, get_extents, get_extents_polygons, polygons_rotate, BoundingBox, ExPolygon, ExPolygons, Line, Point, Points, Polygon, Polygons, Polylines};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::PointRound;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::{PrintObject, PrintObjectStep};
use libslic3r::surface::{Surface, SurfaceType};
use libslic3r::{Error, Result};
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::atomic::{AtomicU64, Ordering};

// PrintConfig.hpp:113-119 `enum class IroningType`
const IRONING_TYPE_NO_IRONING: i32 = 0;
const IRONING_TYPE_TOP_SURFACES: i32 = 1;
const IRONING_TYPE_TOPMOST_ONLY: i32 = 2;
const IRONING_TYPE_ALL_SOLID: i32 = 3;

/// What `Layer::make_fills` reads from the object through `Layer::object()`. The layers of the shared crate do not point
/// to their object.
pub struct ObjectOfLayers {
    /// `get_layer(i)`: `bottom_z()`, `slice_z` and `print_z`.
    layers: Vec<(f64, f64, f64)>,
    /// `get_layer(0)->id()`
    pub first_layer_id: usize,
    /// `height()`: the scaled height of the object.
    height: i64,
    /// `bounding_box()`
    pub bounding_box: BoundingBox,
    /// `trafo().matrix()`: the elements (1, 0) and (0, 0).
    pub trafo_x_axis: (f64, f64),
    /// `print()->default_region_config()`: `bottom_shell_layers` and `top_shell_layers`.
    ///
    /// FIDELITY-NOTE: an object of one merged part does not know the configuration of its print's default region. These
    /// are the values of its own first region: others only when the object has settings of its own for the two.
    default_shell_layers: (i32, i32),
    /// Of each layer, whether `regions()[region_id]->fill_surfaces` has a `stTop` one.
    regions_with_top: Vec<Vec<bool>>,
}

impl ObjectOfLayers {
    pub fn new(object: &PrintObject) -> Self {
        let mut bounding_box = BoundingBox::empty();
        let mut height = 0;
        let mut of_size = |[x, y, z]: [i64; 3]| {
            height = z;
            bounding_box.merge_point(Point::new(-x / 2, -y / 2));
            bounding_box.merge_point(Point::new(x / 2, y / 2));
        };
        if let Some(size) = object.object_size {
            of_size(size);
        } else if let Some(mesh) = object.mesh() {
            // PrintObject.cpp:94-104 `m_size = (bbox.size() * (1. / SCALING_FACTOR)).cast<coord_t>();`, Print.hpp:403
            let bbox = mesh.compute_bounding_box();
            let scaled = |max: f64, min: f64| ((max - min) * (1. / SCALING_FACTOR)) as i64;
            of_size([
                scaled(bbox.max.x as f64, bbox.min.x as f64),
                scaled(bbox.max.y as f64, bbox.min.y as f64),
                scaled(bbox.max.z as f64, bbox.min.z as f64),
            ]);
        }
        let default_region = object.all_regions().first().map(|region| region.config().engine_options.get());
        Self {
            layers: object.layers.iter().map(|layer| (layer.bottom_z(), layer.slice_z, layer.print_z)).collect(),
            first_layer_id: object.layers.first().map_or(0, Layer::id),
            height,
            bounding_box,
            trafo_x_axis: object.occlusion_volumes.as_ref().map_or((0., 1.), |(_, trafo)| (trafo[3], trafo[0])),
            regions_with_top: object
                .layers
                .iter()
                .map(|layer| layer.regions().iter().map(|layerm| layerm.fill_surfaces.surfaces.iter().any(|s| s.surface_type == SurfaceType::Top)).collect())
                .collect(),
            default_shell_layers: object.default_shell_layers.unwrap_or_else(|| {
                default_region.map_or((0, 0), |config| (config.int("bottom_shell_layers"), config.int("top_shell_layers")))
            }),
        }
    }

    fn get_layer(&self, i: usize) -> Result<(f64, f64, f64)> {
        self.layers.get(i).copied().ok_or_else(|| {
            Error::Config("Fill.cpp calculate_infill_rotation_angle(): an infill rotation template reads a layer above the object, which a raft causes; print without the raft or without the template".into())
        })
    }
}

/// `(double) rand() / RAND_MAX`: the generator of the C library, which nothing seeds. The layers are filled at the same
/// time and take its numbers in the order they happen to come to it, so no two runs of the C++ agree either.
fn rand_fraction() -> f64 {
    const RAND_MAX: u64 = 0x7fff_ffff;
    static NEXT: AtomicU64 = AtomicU64::new(1);
    let advance = |next: u64| next * 16807 % RAND_MAX;
    let previous = NEXT.fetch_update(Ordering::Relaxed, Ordering::Relaxed, |next| Some(advance(next)));
    advance(previous.unwrap_or_else(|next| next)) as f64 / RAND_MAX as f64
}

/// Fill.cpp:25-214 `double calculate_infill_rotation_angle(const PrintObject* object, size_t layer_id, const double&
/// fixed_infill_angle, const std::string& template_string)`. Calculate infill rotation angle (in radians) for a given layer
/// from a rotation template. Grammar subset handled (rotation only):
///
/// ```text
/// [±]α[*Z or !][joint][-][N|B|T][length][* or !]
/// [±]α*                    sets an initial angle only (no layer processed)
/// ```
///
/// The C++ describes the signs at the function. A template without any of them is a comma-separated list of angles that is
/// repeated over the layers.
///
/// `print_z_offset` is added to `slice_z`, which is measured from the bottom of the model, before it is compared with the
/// heights above the build plate: nothing here, the height of the raft in OrcaSlicer.
pub fn calculate_infill_rotation_angle(
    object: &ObjectOfLayers,
    object_config: &DynamicPrintConfig,
    layer_id: usize,
    fixed_infill_angle: f64,
    template_string: &str,
    print_z_offset: f64,
) -> Result<f64> {
    if template_string.is_empty() {
        return Ok(deg2rad(fixed_infill_angle));
    }
    const SEARCH_STRING: &str = "/NnZz$LlUuQq~^|#";
    if !template_string.contains(|c| "+-%*@'\"cm".contains(c) || SEARCH_STRING.contains(c)) {
        // `ConfigOptionFloats::deserialize()`
        let rotate_angles: Vec<f64> = template_string.split(',').map(|item| strtod(item.trim()).0).collect();
        return Ok(deg2rad(rotate_angles[layer_id % rotate_angles.len()]));
    }

    // template metalanguage of rotating infill
    // The tokens between runs of commas and blanks: an empty one before the first run, none after the last.
    let is_delimiter = |c: char| c == ',' || matches!(c, ' ' | '\t' | '\n' | '\r' | '\x0b' | '\x0c');
    let mut tk: Vec<&str> = Vec::new();
    let mut rest = template_string;
    while let Some(at) = rest.find(is_delimiter) {
        tk.push(&rest[..at]);
        rest = rest[at..].trim_start_matches(is_delimiter);
    }
    if !rest.is_empty() || tk.is_empty() {
        tk.push(rest);
    }

    let layer_height = object_config.float("layer_height");
    let layers_size = object.layers.len() as i32;
    let mut angle = 0.0;
    let mut t = 0usize;
    let mut repeats = 0i32;
    let mut angle_add = 0f64;
    let mut angle_steps;
    let mut angle_start = 0f64;
    let mut limit_fill_z = object.get_layer(0)?.0;
    let mut start_fill_z = limit_fill_z;
    let mut noop;
    let mut fill_form: Option<usize> = None;
    let mut absolute = false;
    let mut negative = false;
    let mut stop = vec![false; tk.len()];

    for i in 0..=layer_id {
        let (fill_z, slice_z, print_z) = object.get_layer(i)?;

        if limit_fill_z < slice_z + print_z_offset {
            if repeats != 0 {
                // if repeats >0 then restore parameters for new iteration
                limit_fill_z += limit_fill_z - start_fill_z;
                start_fill_z = fill_z;
                repeats -= 1;
            } else {
                start_fill_z = fill_z;
                limit_fill_z = print_z;
                // Solid handling removed: this function only computes rotation.
                fill_form = None;
                noop = false;
                loop {
                    if !stop[t] {
                        noop = false;
                        absolute = false;
                        negative = false;
                        angle_start += angle_add;
                        repeats = 1;
                        if tk[t].contains('!') {
                            // this is an one-time instruction
                            stop[t] = true;
                        }

                        let mut cs = tk[t];
                        let first = |cs: &str| cs.as_bytes().first().copied().unwrap_or(0);

                        if first(cs).is_ascii_digit() {
                            // absolute/relative
                            absolute = true;
                        }

                        let (value, length) = strtod(cs); // read angle parameter
                        angle_add = value;
                        cs = &cs[length..];

                        if first(cs) == b'%' {
                            // percentage of angles
                            angle_add *= 3.6;
                            cs = &cs[1..];
                        }

                        if let Some(tit) = tk[t].find('*') {
                            // overall angle_cycles
                            let after = &tk[t][tit + 1..];
                            let (value, length) = strtol_base_0(after);
                            repeats = value as i32;
                            cs = &after[length..];
                        }

                        if repeats != 0 {
                            // run if overall cycles greater than 0
                            // Solid signs (D,S,O,M,R) are not handled here; if present they behave as invalid characters.
                            if first(cs) == b'B' {
                                angle_steps = object.default_shell_layers.0 as f64;
                            } else if first(cs) == b'T' {
                                angle_steps = object.default_shell_layers.1 as f64;
                            } else {
                                fill_form = SEARCH_STRING.bytes().position(|c| c == first(cs));
                                if fill_form.is_some() {
                                    cs = &cs[1..];
                                }

                                negative = first(cs) == b'-'; // negative parameter
                                let (value, length) = strtod(cs);
                                angle_steps = value.abs();
                                cs = &cs[length..];

                                if angle_steps != 0. && first(cs) != 0 && first(cs) != b'!' {
                                    match (first(cs), cs.as_bytes().get(1)) {
                                        // value in the percents of fill_z
                                        (b'%', _) => limit_fill_z = angle_steps * object.height as f64 * 1e-8,
                                        // value in the feet
                                        (b'#', _) => limit_fill_z = angle_steps * layer_height,
                                        // value in the feet
                                        (b'\'', _) => limit_fill_z = angle_steps * 12. * 25.4,
                                        // value in the inches
                                        (b'"', _) => limit_fill_z = angle_steps * 25.4,
                                        // value in centimeters
                                        (b'c', _) => limit_fill_z = angle_steps * 10.,
                                        // value in the millimeters
                                        (b'm', Some(b'm')) => limit_fill_z = angle_steps * 1.,
                                        (b'm', _) => limit_fill_z = angle_steps * 1000.,
                                        _ => {}
                                    }
                                    limit_fill_z += fill_z;
                                    angle_steps = 0.; // limit_fill_z has already count
                                }
                            }
                            if angle_steps != 0. {
                                // if limit_fill_z does not setting by lenght method. Get count the layer id above model height
                                if fill_form.is_none() && !absolute {
                                    angle_add *= angle_steps as i32 as f64;
                                }
                                let idx = (i as f64 + (angle_steps - 1.).max(0.)) as i32;
                                let sdx = 0.max(idx - layers_size);
                                let idx = idx.min(layers_size - 1);
                                limit_fill_z = (sdx as f64).mul_add(layer_height, object.get_layer(idx as usize)?.2);
                            }
                            repeats = (repeats - 1).max(0);
                        } else {
                            noop = true; // set the dumb cycle
                        }
                        if absolute {
                            // is absolute
                            angle_start = angle_add;
                            angle_add = 0.;
                        }
                    }
                    t += 1;
                    if t >= tk.len() {
                        t = 0;
                    }
                    // if this is a dumb instruction which never reaprated twice
                    let again = if stop.iter().all(|v| *v) { false } else { (t != 0 && noop) || stop[t] };
                    if !again {
                        break;
                    }
                }
            }
        }
        let top_z = print_z;
        let mut negvalue = (if negative { limit_fill_z - top_z } else { top_z - start_fill_z }) / (limit_fill_z - start_fill_z);

        match fill_form {
            Some(1) => negvalue -= (negvalue * PI * 2.).sin() / (PI * 2.), // N-joint, sinus, vertical start
            Some(2) => negvalue -= (negvalue * PI * 2.).sin() / (PI * 4.), // n-joint, sinus, vertical start, lazy
            Some(3) => negvalue += (negvalue * PI * 2.).sin() / (PI * 2.), // Z-joint, sinus, horizontal start
            Some(4) => negvalue += (negvalue * PI * 2.).sin() / (PI * 4.), // z-joint, sinus, horizontal start, lazy
            Some(5) => negvalue = (negvalue * 2. - 1.).asin() / PI + 0.5, // $-joint, arcsin
            Some(6) => negvalue = (negvalue * PI / 2.).sin(),             // L-joint, quarter of circle, horizontal start
            Some(7) => negvalue = 1. - (negvalue * PI / 2.).cos(),        // l-joint, quarter of circle, vertical start
            Some(8) => negvalue = 1. - (1. - negvalue).powf(2.),          // U-joint, squared, x2
            Some(9) => negvalue = (1. - negvalue).powf(2.),               // u-joint, squared, x2 inverse
            Some(10) => negvalue = 1. - (1. - negvalue).powf(3.),         // Q-joint, cubic, x3
            Some(11) => negvalue = (1. - negvalue).powf(3.),              // q-joint, cubic, x3 inverse
            Some(12) => negvalue = rand_fraction(),                       // ~-joint, random, fill the whole angle
            Some(13) => negvalue += rand_fraction() - 0.5,                // ^-joint, pseudorandom, disperse at middle line
            Some(14) => negvalue = 0.5,                                   // |-joint, like #-joint but placed at middle angle
            Some(15) => negvalue = if negative { 0. } else { 1. },        // #-joint, vertical at the end angle
            _ => {}                                                       // /-joint, linear
        }
        angle = deg2rad(angle_add.mul_add(negvalue, angle_start));
    }
    Ok(angle)
}

/// Fill.cpp:216-335 `struct SurfaceFillParams`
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
    /// Orca: is_using_template_angle
    is_using_template_angle: bool,
    /// Is bridging used for this fill? Bridging parameters may be used even if this->flow.bridge() is not set.
    bridge: bool,
    /// Non-negative for a bridge.
    bridge_angle: f32,

    // FillParams
    density: f32,
    /// Infill line multiplier count.
    multiline: i32,
    /// Length of the infill anchor along the perimeter line.
    /// 1000mm is roughly the maximum length line that fits into a 32bit coord_t.
    anchor_length: f32,
    anchor_length_max: f32,

    /// width, height of extrusion, nozzle diameter, is bridge
    /// For the output, for fill generator.
    flow: Flow,

    /// For the output
    extrusion_role: ExtrusionRole,

    // infill speed settings
    sparse_infill_speed: f32,
    top_surface_speed: f32,
    solid_infill_speed: f32,

    // Params for lattice infill angles
    lateral_lattice_angle_1: f32,
    lateral_lattice_angle_2: f32,
    infill_lock_depth: f32,
    skin_infill_depth: f32,
    symmetric_infill_y_axis: bool,

    /// Params for Lateral honeycomb
    infill_overhang_angle: f32,
}

impl Default for SurfaceFillParams {
    fn default() -> Self {
        Self {
            extruder: 0,
            pattern: InfillPattern::Monotonic,
            spacing: 0.,
            overlap: 0.,
            angle: 0.,
            is_using_template_angle: false,
            bridge: false,
            bridge_angle: 0.,
            density: 0.,
            multiline: 1,
            anchor_length: 1000.,
            anchor_length_max: 1000.,
            flow: Flow::default_constructed(),
            extrusion_role: ExtrusionRole::None,
            sparse_infill_speed: 0.,
            top_surface_speed: 0.,
            solid_infill_speed: 0.,
            lateral_lattice_angle_1: 0.,
            lateral_lattice_angle_2: 0.,
            infill_lock_depth: 0.,
            skin_infill_depth: 0.,
            symmetric_infill_y_axis: false,
            infill_overhang_angle: 60.,
        }
    }
}

impl SurfaceFillParams {
    /// `operator<`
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
            |p: &Self| p.is_using_template_angle,
            |p: &Self| p.density,
            |p: &Self| p.multiline,
            |p: &Self| p.anchor_length,
            |p: &Self| p.anchor_length_max,
            |p: &Self| p.flow.width(),
            |p: &Self| p.flow.height(),
            |p: &Self| p.flow.nozzle_diameter(),
            |p: &Self| p.bridge,
            |p: &Self| p.extrusion_role as u32,
            |p: &Self| p.sparse_infill_speed,
            |p: &Self| p.top_surface_speed,
            |p: &Self| p.solid_infill_speed,
            |p: &Self| p.lateral_lattice_angle_1,
            |p: &Self| p.lateral_lattice_angle_2,
            |p: &Self| p.symmetric_infill_y_axis,
            |p: &Self| p.infill_lock_depth,
            |p: &Self| p.skin_infill_depth,
            |p: &Self| p.infill_overhang_angle,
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

/// Fill.cpp:337-347 `struct SurfaceFill`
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

// Detect narrow infill regions
// Based on the anti-vibration algorithm from PrusaSlicer:
// https://github.com/prusa3d/PrusaSlicer/blob/5dc04b4e8f14f65bbcc5377d62cad3e86c2aea36/src/libslic3r/Fill/FillEnsuring.cpp#L37-L273

/// 4 mm, `scaled<coord_t>(4.)`
const MAX_LINE_LENGTH_TO_FILTER: f64 = 4000000.;
/// Skip means propagation through long line.
const MAX_SKIPS_ALLOWED: i32 = 2;
const MIN_DEPTH_FOR_LINE_REMOVING: i32 = 5;

/// Fill.cpp:363-380 `struct LineNode::State`
#[derive(Clone, Copy, Default)]
struct LineNodeState {
    /// The total number of long lines visited before this node was reached.
    /// We just need the minimum number of all possible paths to decide whether we can remove the line or not.
    min_skips_taken: i32,
    /// The total number of short lines visited before this node was reached.
    total_short_lines: i32,
    /// Some initial line is touching some long line. This information is propagated to neighbors.
    initial_touches_long_lines: bool,
    initialized: bool,
}

/// Fill.cpp:361-432 `struct LineNode`. A pointer to a line node is the number of its section and its number in the section.
struct LineNode {
    line: Line,
    // Pointers to line nodes in the previous and the next section that overlap with this line.
    next_section_overlapping_lines: Vec<(usize, usize)>,
    prev_section_overlapping_lines: Vec<(usize, usize)>,
    is_removed: bool,
    state: LineNodeState,
}

type LineNodesSections = Vec<Vec<LineNode>>;

impl LineNode {
    /// Return true if some initial line is touching some long line and this information was propagated into the current line.
    fn is_initial_line_touching_long_lines(&self, nodes: &LineNodesSections) -> bool {
        self.prev_section_overlapping_lines.iter().any(|&(s, i)| nodes[s][i].state.initial_touches_long_lines)
    }

    /// Return true if the current line overlaps with some long line in the previous section.
    fn is_touching_long_lines_in_previous_layer(&self, nodes: &LineNodesSections) -> bool {
        self.prev_section_overlapping_lines.iter().any(|&(s, i)| !nodes[s][i].is_removed && nodes[s][i].line.length() >= MAX_LINE_LENGTH_TO_FILTER)
    }

    /// Return true if the current line overlaps with some line in the next section.
    fn has_next_layer_neighbours(&self, nodes: &LineNodesSections) -> bool {
        self.next_section_overlapping_lines.iter().any(|&(s, i)| !nodes[s][i].is_removed)
    }

    /// Fill.cpp:443-448 `can_line_note_be_removed`
    fn can_be_removed(&self, nodes: &LineNodesSections) -> bool {
        self.line.length() < MAX_LINE_LENGTH_TO_FILTER
            && (self.state.total_short_lines > MIN_DEPTH_FOR_LINE_REMOVING
                || (!self.is_initial_line_touching_long_lines(nodes) && !self.has_next_layer_neighbours(nodes)))
    }
}

/// Fill.cpp:436-441
fn are_lines_overlapping_in_y_axes(first_line: &Line, second_line: &Line) -> bool {
    (second_line.a.y <= first_line.a.y && first_line.a.y <= second_line.b.y)
        || (second_line.a.y <= first_line.b.y && first_line.b.y <= second_line.b.y)
        || (first_line.a.y <= second_line.a.y && second_line.a.y <= first_line.b.y)
        || (first_line.a.y <= second_line.b.y && second_line.b.y <= first_line.b.y)
}

/// Fill.cpp:450-474. Remove the node and propagate its removal to the previous sections.
fn propagate_line_node_remove(nodes: &mut LineNodesSections, line_node: (usize, usize)) {
    let not_removed_before = |nodes: &LineNodesSections, (s, i): (usize, usize)| -> Vec<(usize, usize)> {
        nodes[s][i].prev_section_overlapping_lines.iter().copied().filter(|&(s, i)| !nodes[s][i].is_removed).collect()
    };
    let mut line_node_queue: VecDeque<(usize, usize)> = not_removed_before(nodes, line_node).into();
    while let Some(line_to_check) = line_node_queue.pop_front() {
        let (s, i) = line_to_check;
        if nodes[s][i].can_be_removed(nodes) {
            nodes[s][i].is_removed = true;
            line_node_queue.extend(not_removed_before(nodes, line_to_check));
        }
    }
}

/// Fill.cpp:476-596. Filter out short extrusions that could create vibrations.
fn filter_vibrating_extrusions(lines_sections: &[Vec<Line>]) -> Vec<Vec<Line>> {
    // Initialize all line nodes.
    // Precalculate for each line node which line nodes in the previous and next section this line node overlaps.
    let overlapping = |section_idx: usize, curr_line: &Line| -> Vec<(usize, usize)> {
        let lines = lines_sections.get(section_idx).map_or(&[][..], Vec::as_slice);
        lines.iter().enumerate().filter(|(_, line)| are_lines_overlapping_in_y_axes(curr_line, line)).map(|(i, _)| (section_idx, i)).collect()
    };
    let mut nodes: LineNodesSections = lines_sections
        .iter()
        .enumerate()
        .map(|(section_idx, lines_section)| {
            lines_section
                .iter()
                .map(|line| LineNode {
                    line: *line,
                    next_section_overlapping_lines: overlapping(section_idx + 1, line),
                    prev_section_overlapping_lines: section_idx.checked_sub(1).map_or_else(Vec::new, |prev| overlapping(prev, line)),
                    is_removed: false,
                    state: LineNodeState::default(),
                })
                .collect()
        })
        .collect();

    // Select each section as the initial lines section and propagate line node states from this initial lines section to the last lines section.
    // During this propagation, we remove those lines that meet the conditions for its removal.
    // When some line is removed, we propagate this removal to previous layers.
    for initial_line_section_idx in 0..nodes.len() {
        // Stars from non-removed short lines.
        for i in 0..nodes[initial_line_section_idx].len() {
            let initial_line = &nodes[initial_line_section_idx][i];
            if initial_line.is_removed || initial_line.line.length() >= MAX_LINE_LENGTH_TO_FILTER {
                continue;
            }
            let state = LineNodeState {
                min_skips_taken: 0,
                total_short_lines: 1,
                initial_touches_long_lines: initial_line.is_touching_long_lines_in_previous_layer(&nodes),
                initialized: true,
            };
            nodes[initial_line_section_idx][i].state = state;
        }

        // Iterate from the initial lines section until the last lines section.
        for propagation_line_section_idx in initial_line_section_idx..nodes.len() {
            // Before we propagate node states into next lines sections, we reset the state of all line nodes in the next line section.
            if let Some(next_section) = nodes.get_mut(propagation_line_section_idx + 1) {
                next_section.iter_mut().for_each(|propagation_line| propagation_line.state = LineNodeState::default());
            }

            for i in 0..nodes[propagation_line_section_idx].len() {
                let propagation_line = &nodes[propagation_line_section_idx][i];
                if propagation_line.is_removed || !propagation_line.state.initialized {
                    continue;
                }
                let state = propagation_line.state;

                for (s, n) in propagation_line.next_section_overlapping_lines.clone() {
                    let neighbour_line = &mut nodes[s][n];
                    if neighbour_line.is_removed {
                        continue;
                    }

                    let is_short_line = neighbour_line.line.length() < MAX_LINE_LENGTH_TO_FILTER;
                    let is_skip_allowed = state.min_skips_taken < MAX_SKIPS_ALLOWED;

                    if !is_short_line && !is_skip_allowed {
                        continue;
                    }

                    let neighbour_total_short_lines = state.total_short_lines + i32::from(is_short_line);
                    let neighbour_min_skips_taken = state.min_skips_taken + i32::from(!is_short_line);

                    let neighbour_state = &mut neighbour_line.state;
                    if neighbour_state.initialized {
                        // When the state of the node was previously filled, then we need to update data in such a way
                        // that will maximize the possibility of removing this node.
                        neighbour_state.min_skips_taken = neighbour_state.min_skips_taken.max(neighbour_total_short_lines);
                        neighbour_state.min_skips_taken = neighbour_state.min_skips_taken.min(neighbour_min_skips_taken);

                        // We will keep updating neighbor initial_touches_long_lines until it is equal to false.
                        if neighbour_state.initial_touches_long_lines {
                            neighbour_state.initial_touches_long_lines = state.initial_touches_long_lines;
                        }
                    } else {
                        neighbour_state.total_short_lines = neighbour_total_short_lines;
                        neighbour_state.min_skips_taken = neighbour_min_skips_taken;
                        neighbour_state.initial_touches_long_lines = state.initial_touches_long_lines;
                        neighbour_state.initialized = true;
                    }
                }

                if nodes[propagation_line_section_idx][i].can_be_removed(&nodes) {
                    // Remove the current node and propagate its removal to the previous sections.
                    nodes[propagation_line_section_idx][i].is_removed = true;
                    propagate_line_node_remove(&mut nodes, (propagation_line_section_idx, i));
                }
            }
        }
    }

    // Create lines sections without filtered-out lines.
    nodes.iter().map(|section| section.iter().filter(|node| !node.is_removed).map(|node| node.line).collect()).collect()
}

/// `(a - b).cast<double>().squaredNorm()`
fn squared_distance(a: Point, b: Point) -> f64 {
    let (x, y) = ((a.x - b.x) as f64, (a.y - b.y) as f64);
    x.mul_add(x, y * y)
}

/// Fill.cpp:678-760. Reconstruct polygon from polygon sections.
fn reconstruct_area(polygon_sections: Vec<Vec<Line>>, scaled_spacing: i64, squared_distance_limit_reconnection: f64) -> Polygons {
    struct TracedPoly {
        lows: Points,
        highs: Points,
    }
    let back = |points: &Points| *points.last().expect("a traced polygon has points");
    let close = |traced_poly: TracedPoly| {
        let mut points = traced_poly.lows;
        points.extend(traced_poly.highs.into_iter().rev());
        Polygon::from_points(points)
    };
    let mut reconstructed_area = Polygons::new();

    let mut polygon_sections_w_width = polygon_sections;
    let half_width = Point::new(0, (0.5 * scaled_spacing as f64).point_round() as i64);
    for l in polygon_sections_w_width.iter_mut().flatten() {
        l.a = l.a - half_width;
        l.b = l.b + half_width;
    }

    let half = Point::new(scaled_spacing / 2, 0);
    let mut current_traced_polys: Vec<TracedPoly> = Vec::new();
    for polygon_slice in &polygon_sections_w_width {
        let mut used_segments = vec![false; polygon_slice.len()];
        let mut open_traced_polys = Vec::with_capacity(current_traced_polys.len());
        for mut traced_poly in current_traced_polys {
            let low = back(&traced_poly.lows);
            let high = back(&traced_poly.highs);
            let candidates_begin = polygon_slice.partition_point(|seg| seg.b.y <= low.y);
            let candidates_end = polygon_slice.partition_point(|seg| seg.a.y <= high.y);

            let mut segment_added = false;
            for candidate in candidates_begin..candidates_end {
                if used_segments[candidate] {
                    continue;
                }
                let begin = polygon_slice[candidates_begin];
                if squared_distance(low, begin.a) < squared_distance_limit_reconnection {
                    traced_poly.lows.push(begin.a);
                } else {
                    traced_poly.lows.push(low + half);
                    traced_poly.lows.push(begin.a - half);
                    traced_poly.lows.push(begin.a);
                }

                if squared_distance(high, begin.b) < squared_distance_limit_reconnection {
                    traced_poly.highs.push(begin.b);
                } else {
                    traced_poly.highs.push(high + half);
                    traced_poly.highs.push(begin.b - half);
                    traced_poly.highs.push(begin.b);
                }
                segment_added = true;
                used_segments[candidates_begin] = true;
                break;
            }

            if segment_added {
                open_traced_polys.push(traced_poly);
            } else {
                // Zero or multiple overlapping segments. Resolving this is nontrivial,
                // so we just close this polygon and maybe open several new. This will hopefully happen much less often
                traced_poly.lows.push(low + half);
                traced_poly.highs.push(high + half);
                reconstructed_area.push(close(traced_poly));
            }
        }
        current_traced_polys = open_traced_polys;

        for (segment, _) in polygon_slice.iter().zip(&used_segments).filter(|(_, used)| !**used) {
            current_traced_polys.push(TracedPoly { lows: vec![segment.a - half, segment.a], highs: vec![segment.b - half, segment.b] });
        }
    }

    // add not closed polys
    reconstructed_area.extend(current_traced_polys.into_iter().map(close));
    reconstructed_area
}

/// The solid fill that `split_straight_lines` splits.
pub struct StraightSolidFill<'a> {
    pub expolygons: &'a [ExPolygon],
    /// ipAlignedRectilinear: the direction does not alternate from layer to layer.
    pub aligned: bool,
    /// `params.angle`, `params.spacing`, `params.overlap`
    pub angle: f32,
    pub spacing: f64,
    pub overlap: f64,
    /// `surface.thickness_layers`
    pub thickness_layers: usize,
    /// How far the normal infills grow at the end, in widths of a line.
    pub expansion: f64,
}

/// Fill.cpp:598-808 `void split_solid_surface(size_t layer_id, const SurfaceFill &fill, ExPolygons &normal_infill,
/// ExPolygons &narrow_infill)`: the normal and the narrow areas, both empty when the fill is not split.
fn split_solid_surface(layer_id: usize, fill: &SurfaceFill) -> (ExPolygons, ExPolygons) {
    if !matches!(fill.params.pattern, InfillPattern::Rectilinear | InfillPattern::Monotonic | InfillPattern::MonotonicLine | InfillPattern::AlignedRectilinear) {
        // Only support straight line based infill. For all other types, don't split
        return Default::default();
    }
    split_straight_lines(
        layer_id,
        &StraightSolidFill {
            expolygons: &fill.expolygons,
            aligned: fill.params.pattern == InfillPattern::AlignedRectilinear,
            angle: fill.params.angle,
            spacing: fill.params.spacing,
            overlap: fill.params.overlap,
            thickness_layers: fill.surface.thickness_layers as usize,
            expansion: 0.1,
        },
    )
}

/// Fill.cpp:618-808: `split_solid_surface` for the patterns of straight lines.
pub fn split_straight_lines(layer_id: usize, fill: &StraightSolidFill) -> (ExPolygons, ExPolygons) {
    let mut normal_fill_areas = Polygons::new(); // Areas that filled with normal infill

    let scaled_spacing = scale_(fill.spacing) as i64;
    let distance_limit_reconnection = 2.0 * scaled_spacing as f64;
    let squared_distance_limit_reconnection = distance_limit_reconnection * distance_limit_reconnection;
    // Calculate infill direction, see Fill::_infill_direction
    let mut base_angle = (fill.angle + (PI / 2.) as f32) as f64;
    // For pattern other than ipAlignedRectilinear, the angle are alternated
    if !fill.aligned {
        let idx = layer_id / fill.thickness_layers;
        base_angle += if idx & 1 != 0 { (PI / 2.) as f32 as f64 } else { 0. };
    }
    let aligning_angle = -base_angle + PI;

    for expolygon in fill.expolygons {
        let mut filled_area = expolygon.to_polygons();
        polygons_rotate(&mut filled_area, aligning_angle);
        let bb = get_extents_polygons(&filled_area);

        let mut inner_area = intersection(
            filled_area.as_slice(),
            opening(filled_area.as_slice(), ((2 * scaled_spacing) as f32, (3 * scaled_spacing) as f32)).as_slice(),
        );

        inner_area = shrink(&inner_area, (scaled_spacing as f64 * 0.5 - scale_(fill.overlap)) as f32);

        let area_walls = LinesDistancer::new(libslic3r::geometry::polygon::to_lines_polygons(&inner_area));

        let n_vlines = ((bb.max.x - bb.min.x + scaled_spacing - 1) / scaled_spacing) as usize;
        let y_min = bb.min.y;
        let y_max = bb.max.y;

        let mut polygon_sections: Vec<Vec<Line>> = vec![Vec::new(); n_vlines];
        for (i, polygon_section) in polygon_sections.iter_mut().enumerate() {
            let x = (i as f64).mul_add(scaled_spacing as f64, bb.min.x as f64) as i64;
            let vertical_line = Line { a: Point::new(x, y_min), b: Point::new(x, y_max) };
            let intersections = area_walls.intersections_with_line::<true>(&vertical_line);
            for pair in intersections.windows(2) {
                let (a, b) = (pair[0].0, pair[1].0);
                if area_walls.outside(Point::new((a.x + b.x) / 2, (a.y + b.y) / 2)) < 0 && (a.y - b.y).abs() > scaled_spacing {
                    polygon_section.push(Line { a, b });
                }
            }
        }

        let polygon_sections = filter_vibrating_extrusions(&polygon_sections);
        normal_fill_areas.extend(reconstruct_area(polygon_sections, scaled_spacing, squared_distance_limit_reconnection));
    }

    polygons_rotate(&mut normal_fill_areas, -aligning_angle);

    // Do the split
    let mut normal_fill_areas_ex = union_safety_offset_ex(normal_fill_areas.as_slice());
    let mut narrow_fill_areas = diff_ex(fill.expolygons, normal_fill_areas_ex.as_slice());

    // Merge very small areas that is smaller than a single line width to the normal infill if they touches
    narrow_fill_areas.retain(|area| {
        let shrinked_expoly = offset_ex(area, (-scaled_spacing as f64 * 0.5) as f32);
        if shrinked_expoly.is_empty() {
            // Too small! Check if it touches any normal infills
            let expanede_exploy = offset_ex(area, (scaled_spacing as f64 * 0.3) as f32);
            let normal_fill_area_clipped = clip_clipper_polygons_with_subject_bbox_expolygons(&normal_fill_areas_ex, &get_extents(&expanede_exploy), false);
            let touch_check = intersection_ex(normal_fill_area_clipped.as_slice(), expanede_exploy.as_slice());
            if !touch_check.is_empty() {
                normal_fill_areas_ex.push(area.clone());
                return false;
            }
        }
        true
    });

    if narrow_fill_areas.is_empty() {
        // No split needed
        return Default::default();
    }

    // Expand the normal infills a little bit to avoid gaps between normal and narrow infills
    let normal_infill = intersection_ex(
        offset_ex(normal_fill_areas_ex.as_slice(), (scaled_spacing as f64 * fill.expansion) as f32).as_slice(),
        fill.expolygons,
    );
    (normal_infill, narrow_fill_areas)
}

/// Fill.cpp:820-834 `append_flow_param`, `append_density_param`: `map[key].push_back(exp)` of a map that is a list in the
/// order of its keys.
pub fn append_param<K>(params: &mut Vec<(K, ExPolygons)>, key: K, less: impl Fn(&K, &K) -> bool, exp: &ExPolygon) {
    let at = params.partition_point(|(k, _)| less(k, &key));
    match params.get_mut(at) {
        Some((k, expolygons)) if !less(&key, k) => expolygons.push(exp.clone()),
        _ => params.insert(at, (key, vec![exp.clone()])),
    }
}

/// Fill.cpp:810-1153 `std::vector<SurfaceFill> group_fills(const Layer &layer, LockRegionParam &lock_param)`
fn group_fills(layer: &Layer, object: &ObjectOfLayers, lock_param: &mut LockRegionParam) -> Result<Vec<SurfaceFill>> {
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
            let effective_extruder = crate::layer_region::extruder(layerm, extrusion_role)?;
            params.extruder = effective_extruder;
            params.pattern = InfillPattern::from_int(region_config.int("sparse_infill_pattern"));
            params.density = region_config.float("sparse_infill_density") as f32;
            params.lateral_lattice_angle_1 = region_config.float("lateral_lattice_angle_1") as f32;
            params.lateral_lattice_angle_2 = region_config.float("lateral_lattice_angle_2") as f32;
            params.infill_overhang_angle = region_config.float("infill_overhang_angle") as f32;
            if params.pattern == LockedZag {
                params.infill_lock_depth = scale_(region_config.float("infill_lock_depth")) as f32;
                params.skin_infill_depth = scale_(region_config.float("skin_infill_depth")) as f32;
            }
            if matches!(params.pattern, CrossZag | LockedZag | ZigZag) {
                params.symmetric_infill_y_axis = region_config.boolean("symmetric_infill_y_axis");
            }

            if surface.is_solid() {
                if surface.is_external() && !is_bridge {
                    if surface.is_top() {
                        params.pattern = InfillPattern::from_int(region_config.int("top_surface_pattern"));
                        params.density = region_config.float("top_surface_density") as f32;
                    } else {
                        // Surface is bottom
                        params.pattern = InfillPattern::from_int(region_config.int("bottom_surface_pattern"));
                        params.density = region_config.float("bottom_surface_density") as f32;
                    }
                } else if surface.is_solid_infill() {
                    params.pattern = InfillPattern::from_int(region_config.int("internal_solid_infill_pattern"));
                    params.density = 100.;
                } else {
                    let top_surface_pattern = InfillPattern::from_int(region_config.int("top_surface_pattern"));
                    params.pattern = if matches!(top_surface_pattern, Monotonic | MonotonicLine) { Monotonic } else { Rectilinear };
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
            // Orca: apply fill multiline only for sparse infill
            params.multiline = if params.extrusion_role == ExtrusionRole::InternalInfill { region_config.int("fill_multiline") } else { 1 };

            let (direction, rotate_template) = if params.extrusion_role == ExtrusionRole::InternalInfill {
                ("infill_direction", "sparse_infill_rotate_template")
            } else {
                ("solid_infill_direction", "solid_infill_rotate_template")
            };
            let rotate_template = region_config.string(rotate_template);
            params.angle = calculate_infill_rotation_angle(object, object_config, layer.id(), region_config.float(direction), rotate_template, 0.)? as f32;
            params.is_using_template_angle = !rotate_template.is_empty();
            params.bridge_angle = surface.bridge_angle.unwrap_or(-1.) as f32;

            if region_config.boolean("align_infill_direction_to_model") {
                let (m10, m00) = object.trafo_x_axis;
                params.angle += (m10 as f32).atan2(m00 as f32);
            }

            // Calculate the actual flow we'll be using for this infill.
            params.bridge = is_bridge || Fill::use_bridge_flow(params.pattern);
            let is_thick_bridge =
                surface.is_bridge() && object_config.boolean(if is_internal_bridge { "thick_internal_bridges" } else { "thick_bridges" });
            let surface_height = if surface.thickness == -1. { layer.height } else { surface.thickness };
            params.flow = if params.bridge {
                //Orca: enable thick bridge based on config
                crate::layer_region::bridging_flow(layerm, extrusion_role, is_thick_bridge, layer.height)?
            } else {
                layerm.flow(extrusion_role, surface_height)?
            };
            // record speed params
            if !params.bridge {
                let filament_id = if params.extruder > 0 { params.extruder - 1 } else { 0 };
                let speed = |key: &str| region_config.float_at(key, print_config.config_idx(ConfigFlowDomain::Process, filament_id)) as f32;
                match params.extrusion_role {
                    ExtrusionRole::InternalInfill => params.sparse_infill_speed = speed("sparse_infill_speed"),
                    ExtrusionRole::TopSolidInfill => params.top_surface_speed = speed("top_surface_speed"),
                    ExtrusionRole::SolidInfill => params.solid_infill_speed = speed("internal_solid_infill_speed"),
                    _ => {}
                }
            }
            // Calculate flow spacing for infill pattern generation.
            if surface.is_solid() || is_bridge {
                params.spacing = params.flow.spacing();
                // Don't limit anchor length for solid or bridging infill.
                params.anchor_length = 1000.;
                params.anchor_length_max = 1000.;
            } else {
                // Internal infill pattern spacing must stay independent of the current layer height and first-layer line width,
                // so sparse infill stays aligned over all layers of the current region.
                params.spacing = crate::print_region::flow(
                    layerm.print_config(),
                    layerm.object_config(),
                    layerm.region().config(),
                    FlowRole::Infill,
                    object_config.float("layer_height"),
                    false,
                )
                .map_err(Error::Config)?
                .spacing();
                // Anchor a sparse infill to inner perimeters with the following anchor length:
                let anchor = |key: &str, spacing: f64| {
                    let anchor = region_config.float_or_percent(key);
                    let length = anchor.value as f32;
                    if anchor.percent { (length as f64 * 0.01 * spacing) as f32 } else { length }
                };
                params.anchor_length = anchor("infill_anchor", params.spacing);
                params.anchor_length_max = anchor("infill_anchor_max", params.spacing);
                params.anchor_length = if params.anchor_length_max < params.anchor_length { params.anchor_length_max } else { params.anchor_length };
            }

            //get locked region param
            if params.pattern == LockedZag {
                let nozzle_diameter = print_config.float_at("nozzle_diameter", effective_extruder.wrapping_sub(1) as usize) as f32;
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
                fill.expolygons = if all_polygons.is_empty() {
                    union_safety_offset_ex(polys.as_slice())
                } else {
                    diff_ex_safety(polys.as_slice(), all_polygons.as_slice())
                };
                all_polygons.extend(polys);
            } else if i != last {
                all_polygons.extend(to_polygons(&fill.expolygons));
            }
        }
    }

    // Fill.cpp:1033-1114 grows narrow areas into the internal voids (`has_internal_voids`). It collects the voids from the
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

/// The filler of a surface fill as `Layer::make_fills` (Fill.cpp:1199-1249) and
/// `Layer::generate_sparse_infill_polylines_for_anchoring` (Fill.cpp:1401-1432) make it.
fn new_filler<'a>(
    layer: &'a Layer,
    object: &ObjectOfLayers,
    surface_fill: &SurfaceFill,
    layer_id: usize,
    octrees: (Option<&'a Octree>, Option<&'a Octree>),
    lightning_generator: Option<&'a Generator>,
) -> Fill<'a> {
    let params = &surface_fill.params;
    // Create the filler object.
    let mut f = Fill::new_from_type(params.pattern);
    f.base.set_bounding_box(&object.bounding_box);
    f.base.layer_id = layer_id;
    f.base.z = layer.print_z;
    f.base.angle = params.angle;
    f.is_using_template_angle = params.is_using_template_angle;
    f.adapt_fill_octree = if params.pattern == InfillPattern::SupportCubic { octrees.1 } else { octrees.0 };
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

    let layerm = &layer.regions()[surface_fill.region_id];

    // Maximum length of the perimeter segment linking two infill lines.
    f.base.link_max_length = scale_(link_max_length) as i64;
    // Used by the concentric infill pattern to clip the loops to create extrusion paths.
    let seam_gap = layerm.region().config().engine_options.get().float_or_percent("seam_gap");
    f.base.loop_clipping = scale_(seam_gap.get_abs_value(params.flow.nozzle_diameter())) as i64;
    f
}

/// The parameters that both functions set the same way. Apply half spacing using this flow's own spacing and generate
/// infill.
fn new_fill_params(layer: &Layer, surface_fill: &SurfaceFill) -> FillParams<'static> {
    FillParams {
        density: (0.01 * surface_fill.params.density as f64) as f32,
        multiline: surface_fill.params.multiline,
        dont_adjust: false, //  surface_fill.params.dont_adjust;
        anchor_length: surface_fill.params.anchor_length,
        anchor_length_max: surface_fill.params.anchor_length_max,
        resolution: layer.object().print().config().engine_options.get().float("resolution"),
        use_arachne: false,
        layer_height: layer.height,
        lateral_lattice_angle_1: surface_fill.params.lateral_lattice_angle_1 as f64,
        lateral_lattice_angle_2: surface_fill.params.lateral_lattice_angle_2 as f64,
        infill_overhang_angle: surface_fill.params.infill_overhang_angle,
        ..FillParams::default()
    }
}

/// ExPolygon.cpp `ExPolygon::symmetric_y(const coord_t &x_axis)`, MultiPoint.cpp `MultiPoint::symmetric_y`
pub fn symmetric_y(expolygon: &mut ExPolygon, x_axis: i64) {
    for polygon in std::iter::once(&mut expolygon.contour).chain(&mut expolygon.holes) {
        for pt in &mut polygon.points {
            pt.x = 2 * x_axis - pt.x;
        }
    }
}

/// Fill.cpp:1176-1337 `void Layer::make_fills(FillAdaptive::Octree* adaptive_fill_octree, FillAdaptive::Octree*
/// support_fill_octree, FillLightning::Generator* lightning_generator)`: `fills.entities` of every region of the layer.
pub fn make_fills(layer: &Layer, object: &ObjectOfLayers, octrees: (Option<&Octree>, Option<&Octree>), lightning_generator: Option<&Generator>) -> Result<Vec<Vec<ExtrusionEntityType>>> {
    use InfillPattern::*;
    let mut fills: Vec<Vec<ExtrusionEntityType>> = vec![Vec::new(); layer.regions().len()];
    let mut lock_param = LockRegionParam::default();
    let surface_fills = group_fills(layer, object, &mut lock_param)?;

    for mut surface_fill in surface_fills {
        // Create the filler object.
        let mut f = new_filler(layer, object, &surface_fill, layer.id(), octrees, lightning_generator);
        let layerm = &layer.regions()[surface_fill.region_id];
        let region_config = layerm.region().config().engine_options.get();

        let mut params = new_fill_params(layer, &surface_fill);
        params.use_arachne = matches!(surface_fill.params.pattern, Concentric | ConcentricInternal);

        // BBS
        params.flow = surface_fill.params.flow;
        params.extrusion_role = surface_fill.params.extrusion_role;
        params.using_internal_flow = !surface_fill.surface.is_solid() && !surface_fill.params.bridge;
        params.no_extrusion_overlap = surface_fill.params.overlap as f32;
        params.config = Some(region_config);
        // Fill.cpp:1206-1215. Whether the layer above (same region) carries top surfaces, so that
        // internal solid infill of this layer sits directly below a top surface.
        f.solid_under_top = crate::pin_e8f1aa0!("FILL")
            && object.regions_with_top.get(layer.id() + 1).is_some_and(|above| above[surface_fill.region_id]);
        params.pattern = surface_fill.params.pattern;

        if surface_fill.params.pattern == LockedZag {
            params.locked_zag = true;
            params.infill_lock_depth = surface_fill.params.infill_lock_depth;
            params.skin_infill_depth = surface_fill.params.skin_infill_depth;
            f.lock_param = lock_param.clone();
        }
        if matches!(surface_fill.params.pattern, CrossZag | LockedZag) {
            let infill_shift_step = scale_(region_config.float("infill_shift_step"));
            let half_layers = (f.base.layer_id / 2) as f64;
            if f.base.layer_id % 2 == 0 {
                params.horiz_move = (-infill_shift_step).mul_add(half_layers, params.horiz_move as f64) as f32;
            } else {
                params.horiz_move = infill_shift_step.mul_add(half_layers, params.horiz_move as f64) as f32;
            }

            params.symmetric_infill_y_axis = surface_fill.params.symmetric_infill_y_axis;
        }
        if surface_fill.params.pattern == Grid {
            params.can_reverse = false;
        }
        for mut expoly in std::mem::take(&mut surface_fill.expolygons) {
            f.no_overlap_expolygons = intersection_ex_safety(surface_fill.no_overlap_expolygons.as_slice(), std::slice::from_ref(&expoly));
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
                // Snapmaker: >= 100% bridges switch to per-surface edge anchoring (only set site).
                params.bridge_edge_anchor = params.density >= 0.999;
            }
            if surface_fill.surface.surface_type == SurfaceType::InternalBridge {
                let print_object_config = layer.object().config().engine_options.get();
                params.density = (1.0 * print_object_config.float("internal_bridge_density") / 100.) as f32;
                params.dont_adjust = true;
            }
            // BBS: make fill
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

/// Fill.cpp:1338-1460 `Polylines Layer::generate_sparse_infill_polylines_for_anchoring(FillAdaptive::Octree*
/// adaptive_fill_octree, FillAdaptive::Octree* support_fill_octree, FillLightning::Generator* lightning_generator) const`.
///
/// This produces the geometric polylines of internal sparse infill for the current layer (using the same infill pattern,
/// angle, rotation template, and spacing that normal slicing would use), but it does not create extrusion entities. The
/// returned polylines are consumed by internal-bridge detection on the next layer.
pub fn generate_sparse_infill_polylines_for_anchoring(
    layer: &Layer,
    object: &ObjectOfLayers,
    octrees: (Option<&Octree>, Option<&Octree>),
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
        let layer_id = layer.id() - object.first_layer_id;
        let mut f = new_filler(layer, object, &surface_fill, layer_id, octrees, lightning_generator);
        let params = new_fill_params(layer, &surface_fill);

        for expoly in std::mem::take(&mut surface_fill.expolygons) {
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

/// Fill.cpp:1470-1534 `struct IroningParams`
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
    inset: f64,
    layerm: usize,
}

impl IroningParams {
    fn sort_key(&self) -> (i32, bool, f64, f64, f64, f64, f64) {
        (self.extruder, self.just_infill, self.line_spacing, self.height, self.speed, self.angle, self.inset)
    }
}

/// Fill.cpp:1462-1687 `void Layer::make_ironing()`. Create ironing extrusions over top surfaces: what each region of the
/// layer gets at the end of its `fills.entities`.
fn make_ironing(layer: &Layer, object: &ObjectOfLayers) -> Result<Vec<Vec<ExtrusionEntityType>>> {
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
        let ironing_type = config.int("ironing_type");
        let irons = ironing_type != IRONING_TYPE_NO_IRONING
            && (ironing_type == IRONING_TYPE_ALL_SOLID
                || ((config.int("top_shell_layers") > 0 || (spiral_mode && config.int("bottom_shell_layers") > 1))
                    && (ironing_type == IRONING_TYPE_TOP_SURFACES || (ironing_type == IRONING_TYPE_TOPMOST_ONLY && layer.upper_layer_id.is_none()))));
        // Iron the whole face when the walls have the filament of the solid infill or there are none, else just the infill:
        // the C++ takes the same filament for both.
        let extruder = if irons { config.int("solid_infill_filament") } else { -1 };
        if extruder != -1 {
            let ironing_angle = config.float("ironing_angle");
            by_extruder.push(IroningParams {
                pattern: InfillPattern::from_int(config.int("ironing_pattern")),
                extruder,
                //TODO just_infill is currently not used.
                just_infill: false,
                line_spacing: config.float("ironing_spacing"),
                height: default_layer_height * 0.01 * config.float("ironing_flow"),
                speed: config.floats("ironing_speed")[0],
                angle: (if ironing_angle >= 0. { ironing_angle } else { config.float("infill_direction") }) * PI / 180.,
                inset: config.float("ironing_inset"),
                layerm: region_id,
            });
        }
    }
    std_sort(&mut by_extruder, |a, b| a.sort_key() < b.sort_key());

    let fill_params = FillParams { density: 1., monotonic: true, ..FillParams::default() };
    let new_filler = |pattern: InfillPattern| {
        let mut f = Fill::new_from_type(pattern);
        f.base.set_bounding_box(&object.bounding_box);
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
        // Create the filler object.
        if f.pattern != ironing_params.pattern {
            f = new_filler(ironing_params.pattern);
        }

        let mut j = i + 1;
        while j < by_extruder.len() && ironing_params.sort_key() == by_extruder[j].sort_key() && ironing_params.pattern == by_extruder[j].pattern {
            j += 1;
        }

        // Create the ironing extrusions for regions <i, j)
        let nozzle_dmr = print_config.float_at("nozzle_diameter", (ironing_params.extruder - 1) as u32 as usize);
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
        f.base.link_max_length = scale_(3. * f.base.spacing) as i64;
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

/// PrintObject.cpp:545-572 `void PrintObject::infill()`
pub fn print_object_infill(this: &mut PrintObject) -> Result<()> {
    // prerequisites
    this.prepare_infill()?;

    if this.is_step_done(PrintObjectStep::Infill) {
        return Ok(());
    }
    let object = ObjectOfLayers::new(this);
    let octrees = this.adaptive_fill_octrees.clone();
    let octrees = (octrees.0.as_deref(), octrees.1.as_deref());
    let layers = &this.layers;
    let make_fills = |layer_idx: usize, lightning_generator: Option<&Generator>| {
        throw_if_canceled(this)?;
        make_fills(&layers[layer_idx], &object, octrees, lightning_generator)
    };
    // The trees of a lightning generator are not shared between threads, so with one the layers are filled one after the
    // other.
    let fills = if let Some(outlines) = &this.lightning_infill_outlines {
        let lightning_generator = crate::fill_lightning::build_generator(this, outlines);
        (0..layers.len()).map(|layer_idx| make_fills(layer_idx, Some(&lightning_generator))).collect::<Result<Vec<_>>>()?
    } else {
        PrintObject::parallel_for(layers.len(), |layer_idx| make_fills(layer_idx, None))?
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

/// PrintObject.cpp:574-594 `void PrintObject::ironing()`
pub fn print_object_ironing(this: &mut PrintObject) -> Result<()> {
    if this.is_step_done(PrintObjectStep::Ironing) {
        return Ok(());
    }
    let object = ObjectOfLayers::new(this);
    // Ironing starting with layer 0 to support ironing all surfaces.
    let fills = PrintObject::parallel_for(this.layers.len(), |layer_idx| {
        throw_if_canceled(this)?;
        make_ironing(&this.layers[layer_idx], &object)
    })?;
    for (layer, fills) in this.layers.iter_mut().zip(fills) {
        for (layerm, fills) in layer.regions_mut().iter_mut().zip(fills) {
            layerm.fills.entities.extend(fills);
        }
    }
    throw_if_canceled(this)?;
    this.set_step_done(PrintObjectStep::Ironing);
    Ok(())
}
