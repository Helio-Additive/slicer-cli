//! Faithful 1:1 port of BambuStudio `src/libslic3r/LayerRegion.cpp`.
//!
//! C++ Reference:
//! - LayerRegion.cpp
//! - Layer.hpp (declares `class LayerRegion` and the free `expand_*` helpers)
//!
//! # Organization note (why this is not a single self-contained module)
//!
//! In C++, `LayerRegion.cpp` defines:
//!   1. `LayerRegion::` *member* methods (`flow`, `bridging_flow`,
//!      `slices_to_fill_surfaces_clipped`, `auto_circle_compensation`,
//!      `make_perimeters`, `process_external_surfaces`, `prepare_fill_surfaces`,
//!      `infill_area_threshold`, `trim_surfaces`,
//!      `elephant_foot_compensation_step`, `export_region_*`,
//!      `simplify_*`).
//!   2. File-local free functions used by `process_external_surfaces`
//!      (`fill_surfaces_extract_expolygons`, `group_id`, `get_grouped_bridges`,
//!      `detect_bridge_directions`, `merge_bridges`, `expand_expolygons`,
//!      `expand_bridges_detect_orientations`, `expand_merge_surfaces`) plus the
//!      `Bridge` / `ExpansionResult` helper structs.
//!
//! In this crate the `LayerRegion` *struct* and most of its member methods
//! already live in [`crate::layer`] (its natural home next to `Layer`), and
//! the free expansion helpers in (2) were ported into
//! [`crate::region_expansion`] (matching `Layer.hpp`'s declaration of
//! `expand_bridges_detect_orientations` and `expand_merge_surfaces`). To avoid
//! duplicating those definitions (which would not compile), this module:
//!   - owns the file-level constants `max_deviation` / `max_variance`
//!     (`LayerRegion.cpp:16-17`),
//!   - re-exports the ported free helpers so callers can reach them through the
//!     `layer_region` path that mirrors the C++ filename, and
//!   - hosts the `LayerRegion::simplify_*` member methods (mirroring the C++
//!     file split: they are defined in `LayerRegion.cpp`, declared in
//!     `Layer.hpp:113-119), reading spiral/arc-fitting/resolution off the
//!     print-config Arc stamped by `wire_layer_hierarchy` — the Rust stand-in
//!     for the C++ `this->layer()->object()->print()->config()` read.

use crate::extrusion_entity::{
    ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionMultiPath,
    ExtrusionPath, ExtrusionRole,
};
use crate::layer::LayerRegion;

// Re-export the free expansion helpers that originate in `LayerRegion.cpp`
// (declared in `Layer.hpp`) but are ported in `region_expansion.rs`.
// LayerRegion.cpp:430-516 / Layer.hpp:366-382
pub use crate::region_expansion::{
    expand_bridges_detect_orientations, expand_merge_surfaces, ExpansionZone,
};
// `LayerRegion::process_external_surfaces` (LayerRegion.cpp:518-640) is now a
// faithful member method on `LayerRegion` (see `crate::layer`), driving the
// wave-expansion port in `crate::region_expansion`; it no longer needs a free-
// function re-export here.

// LayerRegion.cpp:16
// static const double max_deviation = scale_(0.5);
#[inline]
pub fn max_deviation() -> f64 {
    0.5 / crate::libslic3r::scaling_factor()
}

// LayerRegion.cpp:17
// static const double max_variance  = 5 * scale_(0.01) * scale_(0.01);
#[inline]
pub fn max_variance() -> f64 {
    5.0 * (0.01 / crate::libslic3r::scaling_factor()) * (0.01 / crate::libslic3r::scaling_factor())
}

/// Sparse-infill simplify resolution used by the arc-fitting branch of the
/// `simplify_*` family. Kept here mirroring the C++ `SCALED_SPARSE_INFILL_RESOLUTION`
/// constant (libslic3r.h:65-66):
///   `static constexpr double SPARSE_INFILL_RESOLUTION = 0.04;`
///   `#define SCALED_SPARSE_INFILL_RESOLUTION (SPARSE_INFILL_RESOLUTION / SCALING_FACTOR)`
/// In C++ `SCALING_FACTOR = 0.00001` and `scale_/scaled = v / SCALING_FACTOR`, so this
/// equals `0.04 / 0.00001 = 4000` scaled integer units. This crate inverts the constant
/// (`SCALING_FACTOR = 100_000` and `scale = v * SCALING_FACTOR`), so the faithful value
/// is `0.04 * crate::SCALING_FACTOR = 4000`.
#[inline]
fn scaled_sparse_infill_resolution() -> f64 {
    0.04 / crate::libslic3r::scaling_factor()
}

/// Print.hpp:369-405 `struct AutoContourHolesCompensationParams`: the per-filament coefficients of the
/// automatic contour and hole compensation, as `PrintObject::get_auto_circle_compenstaion_params`
/// returns them (Print.hpp:581-582). Defined here beside its only consumer
/// (`LayerRegion::auto_circle_compensation`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AutoContourHolesCompensationParams {
    pub counter_speed_coef: Vec<f64>,
    pub counter_diameter_coef: Vec<f64>,
    pub counter_compensate_coef: Vec<f64>,
    pub hole_speed_coef: Vec<f64>,
    pub hole_diameter_coef: Vec<f64>,
    pub hole_compensate_coef: Vec<f64>,
    pub counter_limit_min_value: Vec<f64>,
    pub counter_limit_max_value: Vec<f64>,
    pub hole_limit_min_value: Vec<f64>,
    pub hole_limit_max_value: Vec<f64>,
    pub circle_compensation_speed: Vec<f64>,
    pub diameter_limit: Vec<f64>,
}

impl AutoContourHolesCompensationParams {
    /// Print.hpp:371-385 `AutoContourHolesCompensationParams(const PrintConfig &config)`: every member is
    /// the `values` of the PrintConfig option of the same meaning. `values(key)` returns a
    /// `ConfigOptionFloats` option's values by its key (the live PrintConfig of this crate has no typed
    /// fields for these options).
    pub fn new_from_config_values(values: impl Fn(&str) -> Vec<f64>) -> Self {
        Self {
            counter_speed_coef: values("counter_coef_1"),
            counter_diameter_coef: values("counter_coef_2"),
            counter_compensate_coef: values("counter_coef_3"),
            hole_speed_coef: values("hole_coef_1"),
            hole_diameter_coef: values("hole_coef_2"),
            hole_compensate_coef: values("hole_coef_3"),
            counter_limit_min_value: values("counter_limit_min"),
            counter_limit_max_value: values("counter_limit_max"),
            hole_limit_min_value: values("hole_limit_min"),
            hole_limit_max_value: values("hole_limit_max"),
            circle_compensation_speed: values("circle_compensation_speed"),
            diameter_limit: values("diameter_limit"),
        }
    }
}

impl LayerRegion {
    /// LayerRegion.cpp:69-125 `void LayerRegion::auto_circle_compensation(SurfaceCollection& slices,
    /// const AutoContourHolesCompensationParams &auto_contour_holes_compensation_params, float manual_offset)`.
    /// The pin passes the region's own `slices`; a caller here takes them out of the region first
    /// (`Layer::apply_auto_circle_compensation_with`).
    pub fn auto_circle_compensation(
        &self,
        slices: &mut crate::surface_collection::SurfaceCollection,
        auto_contour_holes_compensation_params: &AutoContourHolesCompensationParams,
        manual_offset: f32,
    ) {
        // LayerRegion.cpp:71-72 `int filament_idx = this->region().config().wall_filament - 1;` (1 based)
        let wall_filament = self.region().config().wall_filament as i64;
        Self::auto_circle_compensation_for_wall_filament(
            wall_filament,
            slices,
            auto_contour_holes_compensation_params,
            manual_offset,
        );
    }

    /// The body of `LayerRegion::auto_circle_compensation` (LayerRegion.cpp:69-125) for a region whose
    /// `wall_filament` (1 based) is given; the only member of the region the pin reads.
    pub fn auto_circle_compensation_for_wall_filament(
        wall_filament: i64,
        slices: &mut crate::surface_collection::SurfaceCollection,
        auto_contour_holes_compensation_params: &AutoContourHolesCompensationParams,
        manual_offset: f32,
    ) {
        use crate::clipper_utils::cpp::{Offset, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT};
        // `scale_(v)` is `v / SCALING_FACTOR` (libslic3r.h), a division by 0.00001.
        let scale_ = |v: f64| v / crate::libslic3r::scaling_factor();
        // LayerRegion.cpp:17-18 `static const double max_deviation = scale_(0.5);`,
        // `static const double max_variance = 5 * scale_(0.01) * scale_(0.01);`
        let max_deviation = scale_(0.5);
        let max_variance = 5. * scale_(0.01) * scale_(0.01);
        let params = auto_contour_holes_compensation_params;
        // LayerRegion.cpp:71-72 filament is 1 base
        let filament_idx = (wall_filament - 1) as usize;

        // LayerRegion.cpp:74-87. The C++ reads past the end of a list shorter than the filaments, where the 16 bytes of a
        // one-entry list hold a zero.
        let of_filament = |values: &[f64]| values.get(filament_idx).copied().unwrap_or(0.);
        let limited_speed = of_filament(&params.circle_compensation_speed);
        let counter_speed_coef = of_filament(&params.counter_speed_coef);
        let counter_diameter_coef = of_filament(&params.counter_diameter_coef);
        let counter_compensate_coef = scale_(of_filament(&params.counter_compensate_coef));

        let hole_speed_coef = of_filament(&params.hole_speed_coef);
        let hole_diameter_coef = of_filament(&params.hole_diameter_coef);
        let hole_compensate_coef = scale_(of_filament(&params.hole_compensate_coef));

        let counter_limit_min_value = scale_(of_filament(&params.counter_limit_min_value));
        let counter_limit_max_value = scale_(of_filament(&params.counter_limit_max_value));
        let hole_limit_min_value = scale_(of_filament(&params.hole_limit_min_value));
        let hole_limit_max_value = scale_(of_filament(&params.hole_limit_max_value));

        let diameter_limit_value = scale_(of_filament(&params.diameter_limit));

        // LayerRegion.cpp:89-124
        for surface in slices.surfaces.iter_mut() {
            // LayerRegion.cpp:93
            if let Some((_center, diameter)) =
                surface.expolygon.contour.is_approx_circle(max_deviation, max_variance)
            {
                // LayerRegion.cpp:94 `scale_(counter_speed_coef * limited_speed) + counter_diameter_coef * diameter
                // + counter_compensate_coef`: one expression, the left product fused into the first add.
                let mut offset_value = counter_diameter_coef
                    .mul_add(diameter, scale_(counter_speed_coef * limited_speed))
                    + counter_compensate_coef;
                // LayerRegion.cpp:95-99
                if offset_value < counter_limit_min_value {
                    offset_value = counter_limit_min_value;
                } else if offset_value > counter_limit_max_value {
                    offset_value = counter_limit_max_value;
                }
                // LayerRegion.cpp:100 `offset_value -= manual_offset / 2;` (a float quotient)
                offset_value -= (manual_offset / 2.0f32) as f64;
                // LayerRegion.cpp:101 `offset(surface.expolygon.contour, offset_value)`: a float delta
                let offseted_polys = surface.expolygon.contour.offset(
                    offset_value as f32,
                    DEFAULT_JOIN_TYPE,
                    DEFAULT_MITER_LIMIT,
                );
                // LayerRegion.cpp:102-106
                if offseted_polys.len() == 1 {
                    surface.expolygon.contour = offseted_polys.into_iter().next().unwrap();
                    if diameter < diameter_limit_value {
                        surface.counter_circle_compensation = true;
                    }
                }
            }
            // LayerRegion.cpp:108-123
            for i in 0..surface.expolygon.holes.len() {
                let hole = &surface.expolygon.holes[i];
                if let Some((_center, diameter)) = hole.is_approx_circle(max_deviation, max_variance) {
                    // LayerRegion.cpp:111
                    let mut offset_value = hole_diameter_coef
                        .mul_add(diameter, scale_(hole_speed_coef * limited_speed))
                        + hole_compensate_coef;
                    // LayerRegion.cpp:112-116
                    if offset_value < hole_limit_min_value {
                        offset_value = hole_limit_min_value;
                    } else if offset_value > hole_limit_max_value {
                        offset_value = hole_limit_max_value;
                    }
                    // LayerRegion.cpp:117-119 positive value means shrinking hole, which oppsite to contour
                    offset_value = -offset_value;
                    offset_value -= (manual_offset / 2.0f32) as f64;
                    // LayerRegion.cpp:120
                    let offseted_polys =
                        hole.offset(offset_value as f32, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT);
                    // LayerRegion.cpp:121-125
                    if offseted_polys.len() == 1 {
                        surface.expolygon.holes[i] = offseted_polys.into_iter().next().unwrap();
                        if diameter < diameter_limit_value {
                            surface.holes_circle_compensation.push(i as i32);
                        }
                    }
                }
            }
        }
    }
}

// `LayerRegion::simplify_*` member methods, defined here to mirror the C++
// file split (bodies in LayerRegion.cpp, declarations in Layer.hpp:113-119).
// The struct itself lives in `crate::layer`.
impl LayerRegion {
    /// Layer.hpp:113
    /// C++: void simplify_infill_extrusion_entity() { simplify_entity_collection(&fills); }
    ///
    /// `fills` is detached for the duration of the call because the recursion
    /// reads the print-config Arc off `&self` (C++ aliases freely through
    /// `this`).
    pub fn simplify_infill_extrusion_entity(&mut self) {
        let mut fills = std::mem::take(&mut self.fills);
        self.simplify_entity_collection(&mut fills);
        self.fills = fills;
    }

    /// Layer.hpp:114
    /// C++: void simplify_wall_extrusion_entity() { simplify_entity_collection(&perimeters); }
    pub fn simplify_wall_extrusion_entity(&mut self) {
        let mut perimeters = std::mem::take(&mut self.perimeters);
        self.simplify_entity_collection(&mut perimeters);
        self.perimeters = perimeters;
    }

    /// Simplify the gap-fill (thin-fill) extrusion entities.
    ///
    /// In BambuStudio, gap-fill paths are produced into `thin_fills` and then
    /// COPIED into `fills` by Fill::make_fills() (Fill.cpp:752-761), so the
    /// generic infill simplify pass (`simplify_infill_extrusion_entity` ->
    /// `simplify_entity_collection(&fills)`, called from
    /// PrintObject::simplify_extrusion_path, Print.cpp:2231) reaches them. This
    /// crate keeps gap-fill in `thin_fills` and exports it from there (it does
    /// NOT mirror the thin_fills->fills copy), so we run the same
    /// `simplify_entity_collection` pass directly on `thin_fills`. The
    /// per-path tolerance/role dispatch (gap-fill role => arc-fit/DP at
    /// scaled_resolution) is identical (LayerRegion.cpp:786-801).
    pub fn simplify_thin_fill_extrusion_entity(&mut self) {
        let mut thin_fills = std::mem::take(&mut self.thin_fills);
        self.simplify_entity_collection(&mut thin_fills);
        self.thin_fills = thin_fills;
    }

    /// Recursively simplify every extrusion entity in a collection.
    ///
    /// LayerRegion.cpp:770-784
    /// C++: void LayerRegion::simplify_entity_collection(ExtrusionEntityCollection* entity_collection)
    pub fn simplify_entity_collection(&self, entity_collection: &mut ExtrusionEntityCollection) {
        // LayerRegion.cpp:772
        // for (size_t i = 0; i < entity_collection->entities.size(); i++) {
        for entity in entity_collection.entities.iter_mut() {
            match entity {
                // LayerRegion.cpp:773-774
                // if (ExtrusionEntityCollection* collection = dynamic_cast<...>(...))
                //     this->simplify_entity_collection(collection);
                ExtrusionEntityType::Collection(collection) => {
                    self.simplify_entity_collection(collection);
                }
                // LayerRegion.cpp:775-776
                // else if (ExtrusionPath* path = dynamic_cast<...>(...))
                //     this->simplify_path(path);
                ExtrusionEntityType::Path(path) => {
                    self.simplify_path(path);
                }
                // LayerRegion.cpp:1044-1045
                // else if (ExtrusionMultiPath* multipath = ...) this->simplify_multi_path(multipath);
                ExtrusionEntityType::MultiPath(multipath) => {
                    self.simplify_multi_path(multipath);
                }
                // else if (ExtrusionLoop* loop = ...) this->simplify_loop(loop);
                ExtrusionEntityType::Loop(loop_) => {
                    self.simplify_loop(loop_);
                }
            }
        }
    }

    /// Simplify a single extrusion path.
    ///
    /// LayerRegion.cpp:786-802
    /// C++: void LayerRegion::simplify_path(ExtrusionPath* path)
    pub fn simplify_path(&self, path: &mut ExtrusionPath) {
        // LayerRegion.cpp:788-791
        // C++: const auto print_config = this->layer()->object()->print()->config();
        //      const bool spiral_mode = print_config.spiral_mode;
        //      const bool enable_arc_fitting = print_config.enable_arc_fitting;
        //      const auto scaled_resolution = scaled<double>(print_config.resolution.value);
        // Read off the stored print-config Arc (field mapping:
        // spiral_mode -> spiral_vase, enable_arc_fitting -> arc_fitting_enabled).
        let (spiral_mode, print_config, scaled_resolution) = self.simplify_print_params();

        // LayerRegion.cpp:793-794
        // if (enable_arc_fitting && !spiral_mode) {
        let arcprobe = crate::probe_enabled("ARCPROBE");
        let ap_n_in = path.polyline.points.len();
        let (ap_p0, ap_pe) = if ap_n_in > 0 {
            (path.polyline.points[0], path.polyline.points[ap_n_in - 1])
        } else {
            (crate::geometry::Point::new(0, 0), crate::geometry::Point::new(0, 0))
        };
        if !spiral_mode && crate::engine::engine().path_is_fitted_with_arcs(print_config, path.role) {
            // LayerRegion.cpp:795-798
            // if (path->role() == erInternalInfill)
            //     path->simplify_by_fitting_arc(SCALED_SPARSE_INFILL_RESOLUTION);
            // else
            //     path->simplify_by_fitting_arc(scaled_resolution);
            if path.role == ExtrusionRole::InternalInfill {
                path.simplify_by_fitting_arc(scaled_sparse_infill_resolution());
            } else {
                path.simplify_by_fitting_arc(scaled_resolution);
            }
        } else {
            // LayerRegion.cpp:800
            // path->simplify(scaled_resolution);
            path.simplify(scaled_resolution);
        }
        if arcprobe {
            let mut ap_arcs = 0usize;
            let mut ap_lins = 0usize;
            for fr in &path.polyline.fitting_result {
                if matches!(fr.path_type, crate::arc_fitter::EMovePathType::LinearMove) {
                    ap_lins += 1;
                } else {
                    ap_arcs += 1;
                }
            }
            eprintln!(
                "ARCPROBE r={:?} n={} p0={},{} pe={},{} arcs={} lins={} nout={}",
                path.role,
                ap_n_in, ap_p0.x, ap_p0.y, ap_pe.x, ap_pe.y,
                ap_arcs, ap_lins,
                path.polyline.points.len()
            );
        }
    }

    /// Simplify a closed extrusion loop (each of its paths).
    ///
    /// LayerRegion.cpp:824-842
    /// C++: void LayerRegion::simplify_loop(ExtrusionLoop* loop)
    pub fn simplify_loop(&self, loop_: &mut ExtrusionLoop) {
        // LayerRegion.cpp:826-829 — same print-config reads as simplify_path.
        let (spiral_mode, print_config, scaled_resolution) = self.simplify_print_params();

        // LayerRegion.cpp:831
        // for (size_t i = 0; i < loop->paths.size(); ++i) {
        for path in loop_.paths.iter_mut() {
            // LayerRegion.cpp:832-833
            // if (enable_arc_fitting && !spiral_mode) {
            if !spiral_mode && crate::engine::engine().path_is_fitted_with_arcs(print_config, path.role) {
                // LayerRegion.cpp:834-837
                // if (loop->paths[i].role() == erInternalInfill)
                //     loop->paths[i].simplify_by_fitting_arc(SCALED_SPARSE_INFILL_RESOLUTION);
                // else
                //     loop->paths[i].simplify_by_fitting_arc(scaled_resolution);
                if path.role == ExtrusionRole::InternalInfill {
                    path.simplify_by_fitting_arc(scaled_sparse_infill_resolution());
                } else {
                    path.simplify_by_fitting_arc(scaled_resolution);
                }
            } else {
                // LayerRegion.cpp:839
                // loop->paths[i].simplify(scaled_resolution);
                path.simplify(scaled_resolution);
            }
        }
    }

    /// Simplify each path of an extrusion multi-path.
    ///
    /// LayerRegion.cpp:804-822
    /// C++: void LayerRegion::simplify_multi_path(ExtrusionMultiPath* multipath)
    ///
    /// NOTE: `ExtrusionEntityType` (Path | Loop | Collection) has no `MultiPath`
    /// variant, so `simplify_entity_collection`'s dispatch never reaches a
    /// multipath. This method is still ported faithfully against the existing
    /// `ExtrusionMultiPath` struct so it is wired up correctly once such a variant
    /// is added.
    pub fn simplify_multi_path(&self, multipath: &mut ExtrusionMultiPath) {
        // LayerRegion.cpp:806-809 — same print-config reads as simplify_path.
        let (spiral_mode, print_config, scaled_resolution) = self.simplify_print_params();

        // LayerRegion.cpp:811
        // for (size_t i = 0; i < multipath->paths.size(); ++i) {
        for path in multipath.paths.iter_mut() {
            // LayerRegion.cpp:812-813
            // if (enable_arc_fitting && !spiral_mode) {
            if !spiral_mode && crate::engine::engine().path_is_fitted_with_arcs(print_config, path.role) {
                // LayerRegion.cpp:814-817
                // if (multipath->paths[i].role() == erInternalInfill)
                //     multipath->paths[i].simplify_by_fitting_arc(SCALED_SPARSE_INFILL_RESOLUTION);
                // else
                //     multipath->paths[i].simplify_by_fitting_arc(scaled_resolution);
                if path.role == ExtrusionRole::InternalInfill {
                    path.simplify_by_fitting_arc(scaled_sparse_infill_resolution());
                } else {
                    path.simplify_by_fitting_arc(scaled_resolution);
                }
            } else {
                // LayerRegion.cpp:819
                // multipath->paths[i].simplify(scaled_resolution);
                path.simplify(scaled_resolution);
            }
        }
    }

    /// The three print-config reads shared by every C++ `simplify_*` member
    /// (LayerRegion.cpp:788-791 / 806-809 / 826-829):
    /// `spiral_mode` and `scaled<double>(resolution)`; whether a path is fitted with arcs the engine says of its role
    /// ([`crate::engine::Engine::path_is_fitted_with_arcs`]).
    fn simplify_print_params(&self) -> (bool, &crate::print_config::PrintConfig, f64) {
        let print_config = self
            .print_config
            .as_deref()
            .expect("config hierarchy not wired — call wire_layer_hierarchy");
        (
            print_config.spiral_vase,
            print_config,
            print_config.resolution / crate::libslic3r::scaling_factor(),
        )
    }
}

/// LayerRegion.cpp:211-228 `static ExPolygons fill_surfaces_extract_expolygons(Surfaces &surfaces,
/// std::initializer_list<SurfaceType> surface_types, double &thickness)`: the expolygons of the surfaces of
/// the given types and `thickness` set to the last such surface's; with no such surface nothing changes
/// and the result is empty. The pin's `std::move(surface.expolygon)` copies the points (Polygon.hpp:29
/// `MultiPoint(std::move(other.points))` binds `MultiPoint(const Points &)`), so each surface keeps its
/// contour; its (empty-by-move) holes are moved out.
pub fn fill_surfaces_extract_expolygons(
    surfaces: &mut [crate::surface::Surface],
    surface_types: &[crate::surface::SurfaceType],
    thickness: &mut f64,
) -> crate::geometry::ExPolygons {
    let mut cnt = 0usize;
    for surface in surfaces.iter() {
        if surface_types.contains(&surface.surface_type) {
            cnt += 1;
            *thickness = surface.thickness;
        }
    }
    if cnt == 0 {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(cnt);
    for surface in surfaces.iter_mut() {
        if surface_types.contains(&surface.surface_type) {
            let contour = surface.expolygon.contour.clone();
            let holes = std::mem::take(&mut surface.expolygon.holes);
            out.push(crate::geometry::ExPolygon { contour, holes });
        }
    }
    out
}

/// The `group_id` member of LayerRegion.cpp:231-239's `struct Bridge` that `group_id()` reads and writes.
pub trait BridgeGroupId {
    fn bridge_group_id(&self) -> u32;
    fn set_bridge_group_id(&mut self, id: u32);
}

impl BridgeGroupId for u32 {
    fn bridge_group_id(&self) -> u32 {
        *self
    }
    fn set_bridge_group_id(&mut self, id: u32) {
        *self = id;
    }
}

/// LayerRegion.cpp:241-250 `uint32_t group_id(std::vector<Bridge> &bridges, uint32_t src_id)`: follows the
/// `group_id` links to the bridge that is its own group and returns it. The closing store writes the root's
/// own id back to the root (no path compression).
pub fn group_id<B: BridgeGroupId>(bridges: &mut [B], mut src_id: u32) -> u32 {
    let mut group_id = bridges[src_id as usize].bridge_group_id();
    while group_id != src_id {
        src_id = group_id;
        group_id = bridges[src_id as usize].bridge_group_id();
    }
    bridges[src_id as usize].set_bridge_group_id(group_id);
    group_id
}
