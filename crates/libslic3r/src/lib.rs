//! # Slicer
//!
//! A Rust rewrite of the BambuStudio core slicing algorithm.
//!
//! This library provides a complete 3D printing slicing pipeline:
//! - STL mesh loading and processing
//! - Layer slicing with configurable layer heights
//! - Perimeter generation (including Arachne variable-width)
//! - Infill pattern generation
//! - Support structure generation
//! - G-code generation
//!
//! ## Example
//!
//! ```rust,ignore
//! use libslic3r::{Mesh, SlicingConfig, Slicer};
//!
//! let mesh = Mesh::from_stl("model.stl")?;
//! let config = SlicingConfig::default();
//! let slicer = Slicer::new(config);
//! let gcode = slicer.slice(&mesh)?;
//! gcode.write_to_file("output.gcode")?;
//! ```

// Core modules (alphabetically organized for maintainability)

/// Faithful-behavior gate, DEFAULT ON.
///
/// These flags guard the byte-parity campaign's faithful-toward-native fixes
/// (R83-R358). They were opt-IN while the frozen default byte-lock
/// (147987/7adae05c) had to stay untouched; that lock was superseded at R362
/// and the user directed maximum native parity (2026-07-26), so the faithful
/// behaviors are now the default. Set the env var to "0" to opt OUT
/// (e.g. `ZSMOOTH_FAITHFUL=0` restores the legacy behavior for bisection).
///
/// FRAME_UNIFY + SLICE_CENTER were promoted to default-ON at R386 (H2): the
/// slice-frame transform is now derived generically from the mesh bbox
/// (triangle_mesh_slicer.rs: voff = bbox center, params2.trafo = translate(0,0,
/// center_z) plus the scaled-grid quantization residue — reproduces the former
/// Benchy hardcode byte-for-byte and generalizes to any model), and the
/// center_offset is threaded into the painted-MMU projection
/// (multi_material_segmentation_by_painting_tier1 applies
/// `line_to_test.translate(-center_offset)`, MMS.cpp:2291) so painted lines stay
/// aligned with the centered slices — multicolour toolchanges are preserved
/// (painted_cube_e2e guards it). Set FRAME_UNIFY=0 / SLICE_CENTER=0 to opt out.
/// R565: one-shot snapshot of the process environment.
///
/// `std::env::var`/`var_os` call libc `getenv`, and on macOS `getenv` takes a
/// PROCESS-GLOBAL `_os_unfair_lock`. With 12 rayon workers all consulting gates
/// inside the Arachne inner loops that lock became the single largest item in
/// the profile: **12.52% of all samples were `__ulock_wait2`/`__ulock_wake`, and
/// 12.39% of those resolved to `getenv`**, with a further 2.67% self time in
/// `__findenv_locked` — 18.51% of samples had an env lookup somewhere on the
/// stack (R565 profile, 117,851 samples).
///
/// Roughly 7.4% of that was DEBUG PROBES (`iscprobe` 3.25%, `gnbprobe` 2.43%,
/// `polyprobe`, `stageprobe`, `central_census`, `transition_census`) asking
/// whether they were enabled — and always being told no. The instrumentation
/// added across R543-R562 was assumed free when off. Under contention it was not.
///
/// The environment cannot change during a slice run, so snapshotting it once is
/// correct by construction: every gate returns exactly what it returned before.
/// `OnceLock` after initialisation is a plain atomic load, so the global lock
/// disappears entirely.
///
/// NOTE: this supersedes the "caching `faithful_gate` is a perf negative" entry
/// on the eliminated list. That measurement predates the probe proliferation and
/// the 12-thread contention it created (R540, applied to an elimination).
fn env_snapshot() -> &'static std::collections::HashMap<String, String> {
    static ENV: std::sync::OnceLock<std::collections::HashMap<String, String>> =
        std::sync::OnceLock::new();
    ENV.get_or_init(|| std::env::vars().collect())
}

pub fn faithful_gate(name: &str) -> bool {
    match env_snapshot().get(name) {
        Some(v) => v != "0",
        None => true,
    }
}

/// Default-OFF counterpart of [`faithful_gate`], for debug probes.
///
/// Equivalent to `std::env::var_os(name).is_some()` but served from
/// [`env_snapshot`], so a disabled probe costs one hash lookup instead of a
/// contended `getenv`. Mirrors the C++ probes' `::getenv(name) != nullptr`.
pub fn probe_enabled(name: &str) -> bool {
    env_snapshot().contains_key(name)
}

/// Default-OFF **behavioural** gate, with the same value semantics as
/// [`faithful_gate`]: `NAME=0` is OFF, any other value is ON, absent is OFF.
///
/// R693 — behavioural gates must NOT use [`probe_enabled`]. That function is
/// presence-only (it mirrors the C++ probes' `getenv(name) != nullptr`), which
/// is right for a debug counter but wrong for anything that changes output:
/// writing `NAME=0` to mean "off" silently turns the gate **ON**. R692 ran an
/// A/B as `ARACHNE_TOP_ONE_WALL=0` against `=1`, got the gate in BOTH arms, and
/// concluded from it that we call the skeleton 1.5x more often than C++ — an
/// artifact. With the gate genuinely off the call counts match (1.023x).
///
/// Use this for any gate that alters the G-code; keep [`probe_enabled`] for
/// probes that only print.
pub fn opt_in_gate(name: &str) -> bool {
    matches!(env_snapshot().get(name), Some(v) if v != "0")
}

/// The gates of the move from Bambu Studio 02.09.01.70 (pin `56a57d0`) to 02.09.02.65 (pin `7aff212`), every one a
/// [`faithful_gate`]: with all of them `0` and the old pin's presets the port writes the old pin's G-code. Shared
/// code asks through [`pin_7aff212!`], which asks the installed engine ([`engine::Engine::pin_7aff212`]): the two
/// engines whose crates still follow their sources from before this change answer no.
///
/// A struct field or a table entry the new pin added is declared without a gate; the gate is on its use.
pub const PIN_7AFF212_GATES: &[&str] = &[
    // version.inc 16: SLIC3R_VERSION "02.09.02.65".
    "PIN_7AFF212_VERSION",
    // PrintConfig.cpp, PrintConfig.hpp: the options, enum values and class members the pin added, and the limits it
    // changed.
    "PIN_7AFF212_CONFIG",
    // PresetBundle.cpp: the project's support gaps, the per-filament counts of the variable-length filament options
    // and the split by them, the length check before the filament indices are moved, the trim of the mixed arrays.
    "PIN_7AFF212_PRESET_BUNDLE",
    // GCodeProcessor.hpp 682: `TimeMachine::time` is a double.
    "PIN_7AFF212_TIME_DOUBLE",
    // GCode.cpp: a filament's nozzle temperature changes once after its first layers (5223-5226), the deretract at a
    // compacted wipe tower waits for the tower's height (798-826, 1254-1326, 1374-1385), the support's lower gap
    // (1705), the filaments of a support layer (5300-5303), the slow thin support layers of several nozzle
    // diameters (7754-7765) and the arcs of supports (7900-7901).
    "PIN_7AFF212_GCODE",
    // GCode/SeamPlacer.cpp, SeamPlacer.hpp: the hidden wall after a seam (seam_embedded_headroom), the rings cleaned
    // for the distance to the outline, the seam strings across regions, hidden seams left where they are.
    "PIN_7AFF212_SEAM",
    // Arachne/utils/PolylineStitcher.hpp 58, 90-99, 140-146, 180-181: a chain is not stitched back to the point where
    // the path before it was connected.
    "PIN_7AFF212_ARACHNE",
    // LayerRegion.cpp 414-426, 498-507, 535, 544, 572-577, 588-596: the bridge bodies grow with every vertex kept, the
    // growth ends when the candidates are reached, and the touch tests are clipped to the piece's bounding box.
    "PIN_7AFF212_BRIDGE_ANCHORS",
    // Layer.cpp 685-727: the support paths are fitted with arcs whether or not enable_arc_fitting is set.
    "PIN_7AFF212_LAYER",
    // GCode/GCodeEditor.cpp 688-697: the fan speed is sent again after every M624 when the overhang fan starts ahead,
    // and no fan line is written at M625.
    "PIN_7AFF212_GCODE_EDITOR",
    // Slicing.cpp 159-161: a support_bottom_z_distance of 0 is no gap; only a negative one falls back to the top
    // distance. 181 and 222-230: the raft's first layer height is a member of its own. 63-73 and 183-209 with
    // PrintObject.cpp 3943-4004 and 6104-6122: the automatic raft of a print in multi-diameter mode is pinned to a
    // filament of the object and takes its layer heights from that filament's nozzle; the readers of the pinned
    // raft (SupportParameters.hpp 128-137, SupportCommon.cpp 400-401 and 2329-2365, TreeSupportCommon.hpp 363,
    // TreeSupport.cpp 1666-1667 and 3337-3412) follow the slicing parameters, which carry no raft filament with
    // this gate off.
    "PIN_7AFF212_SLICING",
    // MinimumSpanningTree.cpp 44-92: Prim's algorithm keeps its distances in arrays by the vertex's index.
    "PIN_7AFF212_MST",
    // Support/TreeSupport.cpp, TreeSupport.hpp: the tree supports of the styles slim, strong and hybrid.
    "PIN_7AFF212_TREE_SUPPORT",
    // Support/TreeModelVolumes.cpp 126-146, 477-529, TreeSupport3D.cpp 1300-1304, TreeSupportCommon.hpp 78-80, 363:
    // the organic tree's collision with the extrudable outline in the top gap, its outset and its raft heights.
    "PIN_7AFF212_TREE_VOLUMES",
    // Support/SupportCommon.cpp 400-401, 2329-2365, SupportParameters.hpp 128-137, Support/SupportMaterial.cpp: the
    // raft's own first layer height and flows, and the changes of the normal supports.
    "PIN_7AFF212_SUPPORT",
    // FilamentGroup.cpp 80-121, 235-357, 387-471, 1098-1118, 1588-1599: the enumeration of the filament groups walks
    // the nozzles every filament may be placed on, a nozzle's hash has its extruder, its support preference, whether
    // it is the main one and its print times, and too many distinct groups go to the k-medoids search.
    "PIN_7AFF212_FILAMENT_GROUP",
    // GCode/ToolOrdering.cpp 1692-1713, 1896, 1908-1914, 2006-2018, 2092-2129, 2226-2257, 2539-2545, 2570-2602,
    // 2722-2724: the nozzles the grouping is given (the sizes of the groups, the padding when nothing is loaded, the
    // diameters an extruder carries), the manual nozzle map and its checks.
    "PIN_7AFF212_TOOL_ORDERING",
    // GCode/ToolOrderUtils.cpp 1724-1732: the nozzles of an extruder are walked in ascending order within a layer,
    // with only the nozzle used last on the layer before moved to the front.
    "PIN_7AFF212_TOOL_ORDER_UTILS",
    // Fill/FillBase.cpp 464-470: two infill ends on the same contour point are joined directly instead of by a walk
    // around the whole contour.
    "PIN_7AFF212_FILL",
    // PrintObjectSlice.cpp 2086-2110: a painted object is compensated for filament shrinkage when all the filaments
    // it uses shrink alike, and skipped only when they differ.
    "PIN_7AFF212_PRINT_OBJECT",
    // Interlocking/InterlockingGenerator.cpp 147: the rounding allowance of the thin areas is 0.005 mm, scaled.
    "PIN_7AFF212_INTERLOCKING",
    // GCode/WipeTower.cpp, WipeTower.hpp: a wipe line over a floating band takes the flow of half the nozzle
    // diameter, capped at 0.2 mm and at the gap down to the last dense surface (bridge_flow_height), and a tower
    // without sparse layers knows which layers it prints (the dense floor, the contact layers, the floating area).
    "PIN_7AFF212_WIPE_TOWER",
    // Print.cpp 1310-1312 (no dynamic filament map with several nozzle diameters), 1542-1561 (the warning about
    // a prime tower with different nozzle diameters is gone), 1797-1799 (the 3D Effect Plate takes low temperature
    // filaments only), 3132-3134 (the filament temperature types without filament_info.json).
    "PIN_7AFF212_PRINT",
    // CustomGCode.cpp 86-99 and PrintApply.cpp 1382, 1727-1730: the ToolChange items of a plate's custom G-code do
    // nothing in multi-diameter mode, and the Print's model keeps the custom G-codes as they take effect.
    "PIN_7AFF212_PRINT_APPLY",
    // SupportRecommendedParams.cpp and .hpp, whole files: the table of recommended support parameters is a list whose
    // entries match a material by name, by type or by a property (soluble, support, any), an entry of the printer
    // comes before a default one and takes the gaps it leaves out from it, parameter sets are inherited, and the
    // material pair rules that were built in are entries of the table. PrintApply.cpp 1283-1286: an object in
    // multi-diameter mode asks for all its materials at once.
    "PIN_7AFF212_SUPPORT_RECOMMENDED_PARAMS",
    // FilamentMixer.cpp 631-638: a mixed filament may name the same component twice.
    "PIN_7AFF212_FILAMENT_MIXER",
    // MultiMaterialSegmentation.cpp 1357-1373, 1413-1493, 1605-1635, 1714-1794, PrintObject.cpp 1945-2023, 2106-2117,
    // Layer.cpp 232-244, 335-342: how deep a painted top or bottom goes, by region, and the parts that keep their colours
    // to themselves (cross_part_color_penetration).
    "PIN_7AFF212_COLOR_PENETRATION",
    // admesh/stlinit.cpp 81-93: a binary STL without a byte above 127 after its header is known by its size.
    "PIN_7AFF212_STL_BINARY",
    // The front end of the pin (src/cli_model_load.cpp 131-209, src/cli_startup.cpp 393-417): a project another
    // app saved is geometry for the Bambu Studio engine, and the refusal says which app saved it.
    "PIN_7AFF212_CLI",
];

/// Whether the installed engine's source has the change of Bambu Studio's pin `7aff212` that the gate
/// `PIN_7AFF212_<area>` stands for, and the gate is on. Asked once per call site.
#[macro_export]
macro_rules! pin_7aff212 {
    ($area:literal) => {{
        static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *G.get_or_init(|| $crate::engine::engine().pin_7aff212(concat!("PIN_7AFF212_", $area)))
    }};
}

/// The answer of an engine that follows pin `7aff212` to [`engine::Engine::pin_7aff212`]: the gate, which must be
/// one of [`PIN_7AFF212_GATES`].
pub fn pin_7aff212_gate(gate: &'static str) -> bool {
    debug_assert!(PIN_7AFF212_GATES.contains(&gate), "{gate} is not in PIN_7AFF212_GATES");
    faithful_gate(gate)
}

/// R697 — read a float from the environment snapshot, for DIAGNOSTIC sweep knobs
/// only (never for shipping behaviour). Returns None when unset or unparseable.
pub fn env_f64(name: &str) -> Option<f64> {
    env_snapshot().get(name).and_then(|v| v.parse::<f64>().ok())
}

pub mod a_star;
pub mod aabb_mesh;
pub mod aabb_tree_indirect;
pub mod aabb_tree_lines;
pub mod adaptive_layer_merge;
pub mod algorithm;
pub mod any_ptr;
pub mod app_config;
/// Library entrypoint that slices a model to G-code from a BambuStudio settings
/// JSON (in-process equivalent of `slicer-cli slice --settings`). No C++ libslic3r
/// counterpart — wiring for the helio-slicer-cli host.
pub mod app_slice;
pub mod arachne;
pub mod arc_fitter;
pub mod arrange;
pub mod blacklisted_library_check;
pub use ::boost_polygon_voronoi;
pub mod bounding_box;
pub mod boost_rtree_rstar;
pub mod bridge_detector;
pub mod brim;
pub mod brim_ears_point;
pub mod build_volume;
pub mod by_object_print_data;
pub mod calib;
pub mod channel;
pub mod circle;
pub mod cli_config_def;
pub mod clipper;
#[path = "clipper_build_xy.rs"]
mod clipperlib_build;
pub mod clipper_lib_z;
pub mod clipper2_utils;
pub mod clipper2_z;
pub mod clipper2_z_utils;
pub mod clipper_calls;
pub mod clipper_utils;
pub mod clipper_z;
pub mod clipper_z_utils;
pub mod clonable_ptr;
pub mod color;
pub mod color_decompose_recipe;
pub mod color_space_convert;
pub mod common_defs;
pub mod config;
pub mod config_access;
pub mod csg_mesh;
pub mod curve_analyzer;
pub mod custom_g_code;
pub mod cut_surface;
pub mod cut_utils;
pub mod debounce;
/// Debug / parity-diagnostic tooling — no C++ libslic3r counterpart (see debug/mod.rs).
pub mod debug;
pub mod desensitize;
pub mod desktop_presets;
pub mod edge_grid;
pub mod elephant_foot_compensation;
pub mod emboss;
pub mod emboss_shape;
pub mod engine;
/// The crate this one logs with, for the engine crates ([`log`] is the port of Log.hpp).
pub use ::log as log_crate;
pub mod engine_options;
pub mod enum_bitmask;
pub mod ex_polygon;
pub mod ex_polygon_collection;
pub mod ex_polygon_serialize;
pub mod ex_polygons_index;
pub mod exception;
pub mod execution;
pub mod extruder;
pub mod extrusion_entity;
pub mod extrusion_entity_collection;
pub mod extrusion_simulator;
pub mod face_detector;
pub mod filament_group;
pub mod filament_group_utils;
pub mod filament_mixer;
pub mod filament_mixer_model;
pub mod filament_remapper;
pub mod file_parser_error;
pub mod fill;
pub mod flow;
pub mod flush_vol_calc;
pub mod flush_vol_predictor;
pub mod format;
pub mod frustum;
pub mod fuzzy_skin;
pub mod g_code;
pub mod g_code_reader;
pub mod g_code_writer;
pub mod gcode;
pub mod gcode_sender;
pub mod geometry;
pub mod i18n;
pub mod int128;
pub mod interlocking;
pub mod internal_bridge_detector;
pub mod intersection_points;
pub mod jump_point_search;
pub mod kd_tree_indirect;
pub mod layer;
pub mod layer_region;
pub mod libslic3r;
pub mod line_segmentation;
pub mod locales_utils;
pub mod log;
pub mod log_keys;
pub mod log_sink;
pub mod mac_utils;
pub mod marching_squares;
pub mod measure;
pub mod measure_utils;
pub mod mesh_boolean;
pub mod mesh_diagnostics;
pub mod mesh_raycast;
pub mod mesh_split_impl;
pub mod min_area_bounding_box;
pub mod minimum_spanning_tree;
pub mod miniz_extension;
pub mod model;
pub mod model_arrange;
pub mod mt19937_64;
pub mod mt_utils;
pub mod multi_material_segmentation;
pub mod multi_nozzle_utils;
pub mod multi_point;
pub mod mutable_polygon;
pub mod mutable_priority_queue;
pub mod normal_utils;
pub mod nozzle_inventory;
pub mod nsvg_utils;
pub mod obj;
pub mod obj_color_utils;
pub mod object_id;
pub mod open_vdb_utils;
pub mod optimize;
pub mod orient;
pub mod overhang_detector;
pub mod paint_reproject;
pub mod parameter_utils;
pub mod pchheader;
pub mod perf_trace;
pub mod perimeter_generator;
pub mod placeholder_parser;
pub mod platform;
pub mod png_read_write;
pub mod polygon_trimmer;
pub mod preset;
pub mod preset_bundle;
pub mod principal_components2_d;
pub mod print;
pub mod print_apply;
pub mod print_base;
pub mod print_config;
pub mod print_object;
pub mod print_object_slice;
pub mod print_region;
pub mod project_task;
pub mod quadric_edge_collapse;
pub mod region_config;
pub mod region_expansion;
pub mod semver;
pub mod shape;
pub mod short_edge_collapse;
pub mod shortest_path;
pub mod sla;
pub mod sla_print;
pub mod sla_print_steps;
pub mod slicer;
pub mod slices_to_mesh;
pub mod slices_to_triangle_mesh;
pub mod slicing;
pub mod slicing_adaptive;
pub mod stl;
pub mod stl_repair;
pub mod support;
pub mod support_merge_plan;
pub mod support_recommended_params;
pub mod stage_dump;
pub mod surface;
pub mod surface_collection;
pub mod surface_mesh;
pub mod svg;
pub mod technologies;
pub mod tesselate;
pub mod text_configuration;
pub mod texture_painting;
pub mod texture_to_color;
pub mod thread;
pub mod time;
pub mod timer;
pub mod triangle_mesh;
pub mod triangle_mesh_deal;
pub mod triangle_mesh_slicer;
pub mod triangle_selector;
pub mod triangle_set_sampling;
pub mod triangulate_wall;
pub mod triangulation;
pub mod try_catch_signal;
pub mod try_catch_signal_seh;
pub mod utils;
pub mod variable_width;
pub mod vector_formatter;
pub mod zipper;

// Re-export commonly used types

pub use flow::{
    support_material_1st_layer_flow, support_material_flow, support_material_interface_flow,
    support_transition_flow, Flow, FlowError, FlowResult, FlowRole, BRIDGE_EXTRA_SPACING,
};

pub use fill::{
    // TODO: Re-enable once fill functions are implemented
    // generate_concentric_infill, generate_grid_infill, generate_gyroid_infill,
    // generate_honeycomb_infill, generate_infill_with_density,
    // generate_lightning_infill, generate_solid_infill,
    generate_infill,
    InfillConfig,
    InfillGenerator,
    InfillPath,
    InfillPattern,
    InfillResult,
};
pub use gcode::{GCode, GCodeWriter};
// ExtrusionPath/ExtrusionRole canonical home is extrusion_entity.rs (ExtrusionEntity.cpp port);
// SeamPosition canonical home is print_config.rs. The Rust-only gcode/path.rs model (which used to
// re-export divergent ExtrusionPath/ExtrusionRole + LayerPaths/PathConfig/PathGenerator) was removed.
pub use extrusion_entity::{ExtrusionPath, ExtrusionRole};
pub use print_config::SeamPosition;

// Re-export cooling types
pub use gcode::cooling::{CoolingConfig, GCodeEditorState};

// Re-export G-code validation types
pub use debug::validation::{
    validate_gcode_files, validate_gcode_files_with_config, FeatureStats, FeatureType,
    IssueCategory, IssueSeverity, LayerValidation, ReportFormat, ScoreBreakdown, ValidationConfig,
    ValidationIssue, ValidationReport, ValidationSummary,
};

// Re-export G-code comparison types
pub use debug::compare::{
    compare_gcode, compare_gcode_files, ComparisonConfig, ComparisonResult, GCodeComparator,
    GCodeMove, LayerComparison, LayerInfo as GCodeLayerInfo, MoveComparison, ParsedGCode,
};

// Re-export pressure equalizer types
pub use gcode::pressure_equalizer::{
    PressureEqualizer, PressureEqualizerConfig, PressureEqualizerStats,
};

// Re-export ironing types
pub use gcode::ironing::{
    generate_ironing, should_iron_layer, IroningConfig, IroningGenerator, IroningPath,
    IroningResult, IroningType,
};

// Re-export spiral vase types
pub use gcode::spiral_vase::{SpiralPoint, SpiralVase};

// Re-export seam placer types
pub use gcode::seam_placer::{
    create_seam_placer, place_seam, EnforcedBlockedSeamPoint, LayerOutline, LayerSeams, Perimeter,
    PerimeterOutline, Point3f, SeamCandidate, SeamPlacer, SeamPlacerConfig, SeamPlacerStats,
    SeamPositionMode,
};

// Re-export wipe tower types
pub use gcode::wipe_tower::{
    align_ceil, align_floor, align_round, is_valid_gcode, BedShape, BlockDepthInfo, BoxCoordinates,
    Extrusion as WipeTowerExtrusion, FilamentParameters, GCodeFlavor as WipeTowerGCodeFlavor,
    LimitFlow, NozzleChangeResult, ToolChangeInfo, ToolChangeResult, Vec2f, WipeShape, WipeTower,
    WipeTowerBlock, WipeTowerConfig, WipeTowerLayerInfo, WipeTowerWriter,
};

// Re-export tool ordering types
pub use gcode::tool_ordering::{
    calculate_flush_volume, find_optimal_ordering_exhaustive, generate_all_orderings,
    optimize_extruder_sequence, CustomGCodeItem, CustomGCodeType, ExtrusionRoleType,
    FilamentChangeMode, FilamentChangeStats, FilamentMapMode, FlushMatrix, LayerTools,
    ToolOrdering, ToolOrderingConfig, WipingExtrusions,
};

// Re-export multi-material coordination types
pub use gcode::multi_material::{
    MultiMaterialConfig, MultiMaterialCoordinator, MultiMaterialLayer, MultiMaterialPlan,
    ToolChange, WipeTowerBounds,
};

// Note: profiles module was deleted - no C++ equivalent
// Configuration now handled by print_config module

// Re-export elephant foot compensation
pub use geometry::{
    BoundingBox, BoundingBox3, ExPolygon, Line, Point, Point3, Polygon, Polyline, ThickPolyline,
    ThickPolylines,
};

// Re-export path simplification
pub use geometry::simplify::{
    douglas_peucker, douglas_peucker_polygon, douglas_peucker_polyline, simplify_comprehensive,
    simplify_polygon, simplify_polygon_comprehensive, simplify_polygons, simplify_polyline,
    simplify_polyline_comprehensive, simplify_polylines, SimplifyConfig, MESHFIX_MAXIMUM_DEVIATION,
    MESHFIX_MAXIMUM_RESOLUTION,
};

// Re-export AABB tree types
pub use geometry::{
    closest_point_on_triangle, ray_box_intersect, ray_triangle_intersect, AABBClosestPointResult,
    AABBNode, AABBTree, IndexedTriangleSet, RayHit, Vec3, AABB3,
};
pub use layer::Layer;
pub use print::{Print, PrintObject};
pub use slicer::Slicer;
pub use slicing::SlicingParams;
pub use triangle_mesh::{Triangle, TriangleMesh};

// Re-export adaptive layer heights
pub use slicing_adaptive::{FaceZ, SlicingAdaptive};

// Re-export clipper operations
pub use clipper_utils::{
    difference, grow, intersection, offset_expolygon, offset_expolygons, offset_polygon,
    offset_polygons, shrink, union, union_ex, xor, OffsetJoinType, OffsetType,
};

// Re-export perimeter generation
pub use perimeter_generator::{
    PerimeterConfig, PerimeterGenerator, PerimeterLoop, PerimeterResult,
};

// Re-export fuzzy skin
pub use fuzzy_skin::{
    apply_fuzzy_skin_extrusion, apply_fuzzy_skin_extrusion_adapter, apply_fuzzy_skin_polygon,
    apply_fuzzy_skin_polygon_adapter, fuzzy_extrusion_line, fuzzy_extrusion_line_params,
    fuzzy_polygon, fuzzy_polygon_params, fuzzy_polyline, should_fuzzify, FuzzySkinConfig,
};

// Re-export Arachne variable-width perimeter generation (faithful WallToolPaths port).
pub use arachne::beading_strategy::beading_strategy::BeadingStrategy;
pub use arachne::utils::extrusion_junction::ExtrusionJunction;
pub use arachne::utils::extrusion_line::{ExtrusionLine, VariableWidthLines};
pub use arachne::WallToolPaths;

// Note: infill generation already re-exported in fill module (lines 196-202)

// Re-export adaptive infill (FillAdaptive.cpp/.hpp)
pub use fill::{
    build_octree, generate_adaptive_infill_lines, transform_to_octree, transform_to_world,
    triangle_aabb_intersects, Cube, CubeProperties, Octree,
};

// Re-export 3D honeycomb infill
pub use fill::Fill3DHoneycomb;

// Re-export Cross Hatch infill
pub use fill::{
    // TODO: Re-enable once cross hatch is fully implemented
    // generate_cross_hatch, generate_cross_hatch_with_angle, CrossHatchGenerator,
    // CrossHatchResult,
    CrossHatchConfig,
};

// Re-export plan path infill (space-filling curves)
// FillPlanePath.cpp/.hpp — FillArchimedeanChords / FillHilbertCurve / FillOctagramSpiral.
pub use fill::{FillPlanePath, PlanPathPattern};

// Re-export floating concentric infill (FillFloatingConcentric.cpp/.hpp)
pub use fill::{
    FloatingPolyline, FloatingPolylines, FloatingThickPolyline, FloatingThickPolylines,
    FloatingThickline, FloatingThicklines,
};

// Re-export support generation
pub use support::{
    sample_overhang_points, SupportConfig, SupportGenerator, SupportLayer, SupportPattern,
    SupportType, TreeBranch, TreeSupportGenerator,
};

// Re-export tree support 3D types
pub use support::tree_model_volumes::{
    find_nearest_safe_position, is_safe_position, point_inside_polygons, AvoidanceType,
    RadiusLayerKey, RadiusLayerPolygonCache, TreeModelVolumes, TreeModelVolumesConfig,
    support_tree_collision_resolution, SUPPORT_TREE_EXPONENTIAL_FACTOR,
    support_tree_exponential_threshold,
};
pub use support::tree_support_3d::{
    LayerSupportElements, LineInformation, LineInformations, SupportElements, TreeSupport3D,
    TreeSupport3DConfig, TreeSupport3DResult,
};
pub use support::tree_support_settings::{
    AreaIncreaseSettings, AvoidanceTypeCompact, InterfacePreference, LineStatus, ParentIndices,
    SupportElement, SupportElementState, SupportElementStateBits, TreeSupportMeshGroupSettings,
};

// Re-export bridge detection (faithful 1:1 port of BridgeDetector.{hpp,cpp})
pub use bridge_detector::{
    detect_bridging_direction, detect_bridging_direction_areas, BridgeDetector,
};
// InternalBridgeDetector lives in its own module (InternalBridgeDetector.{hpp,cpp}).
pub use internal_bridge_detector::InternalBridgeDetector;

// Re-export edge grid
pub use edge_grid::{ClosestPointResult, Contour, EdgeGrid, Intersection};

// Re-export travel planning
pub use crate::gcode::avoid_crossing_perimeters::{
    init_boundary, init_boundary_with_merge_points, AvoidCrossingPerimeters, Boundary,
    ConvertBBoxToPolyline,
};

/// Coordinate type used throughout the slicer.
/// Using i64 for integer coordinates (scaled by SCALING_FACTOR) to avoid floating-point issues.
pub type Coord = i64;

/// Floating-point coordinate type for unscaled values.
pub type CoordF = f64;

/// Units per millimetre: the reciprocal of the engine's `SCALING_FACTOR`
/// ([`engine::Engine::scaling_factor`]), 100,000 in Bambu Studio, 1,000,000 in OrcaSlicer and
/// Snapmaker Orca. `v * units_per_mm()` is not `v / SCALING_FACTOR` in the last bit; where the C++
/// divides, `v / libslic3r::scaling_factor()` is the port.
#[inline(always)]
pub fn units_per_mm() -> f64 {
    engine::units_per_mm()
}

#[inline]
/// Scale a floating-point coordinate to integer
/// libslic3r.h:42-45
pub fn scale(v: CoordF) -> Coord {
    (v * crate::units_per_mm()).round() as Coord
}

#[inline]
/// Unscale an integer coordinate to floating-point
/// libslic3r.h:112 (`unscale<T>(v)`: `T(v) * T(SCALING_FACTOR)`), Point.hpp:560-563
/// (`unscaled<double>(v)`: `Tout(v) * Tout(SCALING_FACTOR)`): a MULTIPLICATION by the
/// double 1e-5, which differs from a division by 1e5 in the last bit for some values
/// (an exact half-way tie in a printed coordinate then rounds the other way).
/// UNSCALE_MUL (on unless =0) multiplies as the pin; =0 keeps the division.
/// Cached: this is called on every hot path of the crate.
pub fn unscale(v: Coord) -> CoordF {
    if unscale_mul() {
        v as CoordF * crate::libslic3r::scaling_factor()
    } else {
        v as CoordF / crate::units_per_mm()
    }
}

/// The UNSCALE_MUL gate (see [`unscale`]), cached once per process.
#[inline]
pub fn unscale_mul() -> bool {
    static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *G.get_or_init(|| faithful_gate("UNSCALE_MUL"))
}

/// `unscale_(val)` (libslic3r.h:82, `((val) * SCALING_FACTOR)`) of a double, under the
/// UNSCALE_MUL gate: for the sites that unscale a value that is already a double
/// (`x / crate::SCALING_FACTOR` in the port).
#[inline]
pub fn unscale_f64(v: CoordF) -> CoordF {
    if unscale_mul() {
        v * crate::libslic3r::scaling_factor()
    } else {
        v / crate::units_per_mm()
    }
}

#[inline]
/// Scale a floating-point coordinate to integer (same as scale, for compatibility)
/// libslic3r.h:52-55
pub fn scaled(v: CoordF) -> Coord {
    // R803 — native `scaled<coord_t>(v)` is `coord_t(v / SCALING_FACTOR)`
    // (Point.hpp:540): a DIVISION by the double 1e-5 (which is slightly above
    // 1e-5), then a TRUNCATING conversion. For 9 of the crate's 20 literal
    // constants the quotient lands just below the integer, so native gets one
    // unit LESS than `(v * 1e5).round()`: 0.5 -> 49999, 1.0 -> 99999,
    // 0.005 -> 499, 0.01 -> 999, 0.02 -> 1999, 2.0 -> 199999, 10 -> 999999.
    // Arachne's `simplify` compares `height_2 <= sqr(scaled(0.005))` = 249001
    // natively, 250000 here — the lid-97 benchy-arachne prepared outline kept
    // a different vertex on exactly that boundary. Gate SCALED_DIV_TRUNC
    // (faithful ON) runs the native arithmetic; cached because this is hot.
    static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *G.get_or_init(|| faithful_gate("SCALED_DIV_TRUNC")) {
        (v / crate::libslic3r::scaling_factor()) as Coord
    } else {
        scale(v)
    }
}

/// Native `scaled<double>(v)` / `scale_(v)`: `v / SCALING_FACTOR` as a double
/// (Point.hpp:529). NOT `v * 1e5` — the two differ by an ULP for many
/// literals (0.005 -> 499.99999999999994, not 500.0), which matters at
/// `<=` thresholds.
#[inline]
pub fn scaled_f(v: CoordF) -> CoordF {
    v / crate::libslic3r::scaling_factor()
}

#[inline]
/// Unscale an integer coordinate to floating-point (same as unscale, for compatibility)
/// Point.hpp:555-563 (`unscaled<double>`: `Tout(v) * Tout(SCALING_FACTOR)`), under UNSCALE_MUL
pub fn unscaled(v: Coord) -> CoordF {
    unscale(v)
}

/// Result type used throughout the slicer.
pub type Result<T> = std::result::Result<T, Error>;

#[derive(Debug, thiserror::Error)]
/// Error type for slicer operations
/// Exception.hpp:15-35
pub enum Error {
    #[error("IO error: {0}")]
    Io(#[from] std::io::Error),

    /// IO error (alias for compatibility)
    /// Exception.hpp:23
    /// C++: SLIC3R_DERIVE_EXCEPTION(IOError, CriticalException);
    #[error("IO error: {0}")]
    IO(String),

    #[error("Mesh error: {0}")]
    Mesh(String),

    #[error("Slicing error: {0}")]
    Slicing(String),

    #[error("G-code error: {0}")]
    GCode(String),

    #[error("Configuration error: {0}")]
    Config(String),

    #[error("Invalid geometry: {0}")]
    Geometry(String),

    /// Invalid input/argument error
    /// Exception.hpp:21
    /// C++: SLIC3R_DERIVE_EXCEPTION(InvalidArgument, LogicError);
    #[error("Invalid input: {0}")]
    InvalidInput(String),

    /// Parse error
    /// Exception.hpp:26
    /// C++: SLIC3R_DERIVE_EXCEPTION(PlaceholderParserError, RuntimeError);
    #[error("Parse error: {0}")]
    ParseError(String),

    /// Flow calculation error
    /// Flow.cpp:14-17
    #[error("Flow error: {0}")]
    Flow(#[from] crate::flow::FlowError),

    /// A `Slic3r::RuntimeError` thrown out of Print::process (slicer_cli main.cpp 12324-12330
    /// reports it as the `slicing_error` event of phase `process`).
    #[error("{0}")]
    ProcessRuntime(#[source] crate::exception::RuntimeError),

    /// Another exception thrown out of Print::process, with its type (src/cli_plate_print.cpp 1587-1612).
    #[error("{0}")]
    Process(#[source] crate::app_slice::ExportSlicingError),

    /// An exception thrown out of the G-code export.
    #[error("{0}")]
    Export(#[source] crate::app_slice::ExportSlicingError),

    #[error("Cancelled")]
    Cancelled,
}

/// Version information
/// libslic3r.h:25
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_scaling() {
        // libslic3r.h:71 `#define SCALING_FACTOR 0.00001`: 1 mm is 100_000 units.
        assert_eq!(scale(1.0), 100_000);

        // And back
        assert!((unscale(100_000) - 1.0).abs() < 1e-10);

        // Test sub-millimeter precision
        assert_eq!(scale(0.001), 100); // 1 micron
        assert_eq!(scale(0.0001), 10); // 100 nanometers
    }
}
