//! Slicing parameters and configuration.
//!
//! This module provides the SlicingParams type containing all configuration
//! needed for the slicing process, mirroring BambuStudio's SlicingParameters.

use crate::CoordF;
use serde::{Deserialize, Serialize};
use std::fmt;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
/// Slicing mode determines how the mesh is interpreted during slicing
/// TriangleMeshSlicer.hpp:25-30
pub enum SlicingMode {
    /// Regular slicing - maintains all contours and their orientation
    /// TriangleMeshSlicer.hpp:26
    #[default]
    Regular,
    /// Even-odd fill rule - for compatibility with certain model types
    /// TriangleMeshSlicer.hpp:27
    EvenOdd,
    /// Positive mode - orients all contours CCW, closes holes
    /// TriangleMeshSlicer.hpp:28
    Positive,
    /// Positive largest contour - keeps only the largest contour
    /// TriangleMeshSlicer.hpp:29
    PositiveLargestContour,
}

/// OrcaSlicer's Slicing.hpp 117-122 (and BeltTransform.hpp:120-124): the belt of a belt printer in the frame of the slices,
/// `z = shear_factor * u + z_shift`, `u` the coordinate of `from_axis` (0 = X, 1 = Y). No belt: a `shear_factor` of 0.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BeltFloorParams {
    pub shear_factor: f64,
    pub from_axis: usize,
    pub z_shift: f64,
}

impl Default for BeltFloorParams {
    fn default() -> Self {
        BeltFloorParams { shear_factor: 0.0, from_axis: 1, z_shift: 0.0 }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
/// Parameters controlling the slicing process
/// Slicing.hpp:29-105
pub struct SlicingParams {
    /// Whether the parameters have been initialized (from a config).
    /// Slicing.hpp:21
    pub valid: bool,

    /// Regular layer height (mm)
    /// Slicing.hpp:63
    pub layer_height: CoordF,

    /// Ratio between authored layer heights and the base layer grid used for slicing.
    /// Slicing.hpp:68
    pub layer_grid_subdivision: i32,
    /// Grid steps stacked into one sliced layer, see `create_from_config()`.
    /// Slicing.hpp:70
    pub layer_grid_multiplier: i32,
    /// True when a multi-diameter printer uses one diameter and is sliced directly at that
    /// diameter's layer height.
    /// Slicing.hpp:72
    pub single_diameter_layering: bool,

    /// Minimum layer height for variable layer height (mm)
    /// Slicing.hpp:67
    pub min_layer_height: CoordF,

    /// Maximum layer height for variable layer height (mm)
    /// Slicing.hpp:68
    pub max_layer_height: CoordF,

    // NOTE: mode/closing_radius/extra_offset/resolution are NOT part of C++
    // SlicingParameters (Slicing.hpp); they belong to MeshSlicingParams
    // (TriangleMeshSlicer.hpp) and will live on that struct when ported.

    /// Number of raft base layers
    /// Slicing.hpp:49
    pub base_raft_layers: usize,

    /// Number of raft interface layers
    /// Slicing.hpp:51
    pub interface_raft_layers: usize,

    /// Height of raft base layers (mm)
    /// Slicing.hpp:54
    pub base_raft_layer_height: CoordF,

    /// Height of raft interface layers (mm)
    /// Slicing.hpp:55
    pub interface_raft_layer_height: CoordF,

    /// Height of raft contact layer (mm)
    /// Slicing.hpp:56
    pub contact_raft_layer_height: CoordF,

    /// Slicing.hpp 71-72 (7aff212): height of the first raft layer. Equal to first_print_layer_height unless the raft is
    /// pinned to a filament.
    pub raft_first_layer_height: CoordF,
    /// Slicing.hpp 73-75 (7aff212): BBS multi-diameter: 1-based filament of an automatic raft and its nozzle; 0 keeps
    /// the regular resolution.
    pub raft_filament_id: i32,
    pub raft_nozzle_diameter: CoordF,
    /// Slicing.hpp 76-78 (7aff212): raft interface layers: the explicit support interface filament, else the raft
    /// filament.
    pub raft_interface_filament_id: i32,
    pub raft_interface_nozzle_diameter: CoordF,

    /// Whether the first object layer uses bridging flow over non-soluble raft
    /// Slicing.hpp:81
    pub first_object_layer_bridging: bool,

    /// Whether the support interface is soluble
    /// Slicing.hpp:85
    pub soluble_interface: bool,
    /// OrcaSlicer has these three in place of `soluble_interface`: the interface above a support, below it and on a raft
    /// touches the object (its Slicing.hpp).
    pub zero_gap_interface_top: bool,
    pub zero_gap_interface_bottom: bool,
    pub zero_gap_interface_raft: bool,

    /// Gap between raft and object (mm)
    /// Slicing.hpp:87
    pub gap_raft_object: CoordF,

    /// Gap between object and support (mm)
    /// Slicing.hpp:89
    pub gap_object_support: CoordF,

    /// Gap between support and object (mm)
    /// Slicing.hpp:91
    pub gap_support_object: CoordF,

    // ----------------------------------------------------------------------
    // Fields mirroring C++ SlicingParameters (Slicing.hpp).
    // ----------------------------------------------------------------------
    /// Maximum support layer height.
    /// Slicing.hpp:66
    pub max_suport_layer_height: CoordF,

    /// First layer height of the print (may be used for the first raft layer
    /// or for the first print layer).
    /// Slicing.hpp:70
    pub first_print_layer_height: CoordF,

    /// Thickness of the first object layer. This is either the first print
    /// layer thickness (no raft), a bridging flow thickness (non-soluble raft),
    /// or a normal layer height (soluble raft).
    /// Slicing.hpp:75
    pub first_object_layer_height: CoordF,

    /// Top z of the raft base.
    /// Slicing.hpp:93
    pub raft_base_top_z: CoordF,
    /// Top z of the raft interface.
    /// Slicing.hpp:94
    pub raft_interface_top_z: CoordF,
    /// Top z of the raft contact layer.
    /// Slicing.hpp:95
    pub raft_contact_top_z: CoordF,

    /// Bottom of the printed object. 0 without a raft, else the raft height.
    /// Slicing.hpp:97
    pub object_print_z_min: CoordF,
    /// Top of the printed object.
    /// Slicing.hpp:98
    pub object_print_z_max: CoordF,

    /// OrcaSlicer and Snapmaker Orca: the top of the printed object before its height is scaled to compensate the
    /// shrinkage of the filament. Bambu Studio does not scale it.
    pub object_print_z_uncompensated_max: CoordF,
    /// OrcaSlicer and Snapmaker Orca: the scale that compensates the shrinkage of the filament in Z.
    pub object_shrinkage_compensation_z: CoordF,

    /// The belt under the object, of a belt printer ([`crate::engine::Belt`]).
    pub belt_floor: BeltFloorParams,
}

/// Implementation of SlicingParams methods
/// Slicing.hpp:29-44
impl SlicingParams {
    // Create new slicing parameters with default values
    // Slicing.hpp:31
    pub fn new() -> Self {
        Self::default()
    }

    /// Create slicing parameters with a specific layer height
    /// Slicing.hpp:31
    pub fn with_layer_height(layer_height: CoordF) -> Self {
        Self {
            layer_height,
            ..Default::default()
        }
    }

    /// Check if raft is enabled
    /// Slicing.hpp:40
    pub fn has_raft(&self) -> bool {
        self.raft_layers() > 0
    }

    /// The interface above a support touches the object: `soluble_interface`, or OrcaSlicer's `zero_gap_interface_top`.
    pub fn top_interface_touches_object(&self) -> bool {
        self.soluble_interface || self.zero_gap_interface_top
    }

    /// The interface below a support touches the object: `soluble_interface`, or OrcaSlicer's `zero_gap_interface_bottom`.
    pub fn bottom_interface_touches_object(&self) -> bool {
        self.soluble_interface || self.zero_gap_interface_bottom
    }

    /// Get the total number of raft layers
    /// Slicing.hpp:41
    pub fn raft_layers(&self) -> usize {
        self.base_raft_layers + self.interface_raft_layers
    }

    /// The height of the first raft layer, as the support generators read it: `raft_first_layer_height` of
    /// Slicing.hpp 71-72 (7aff212) for a raft pinned to a filament, which is the only raft whose first layer is not
    /// `first_print_layer_height`. The member is filled by `create_from_config` of that pin alone; parameters made
    /// another way (another engine, the pin before, a test) have the first layer height in its place.
    pub fn first_raft_layer_height(&self) -> CoordF {
        if self.raft_filament_id > 0 {
            self.raft_first_layer_height
        } else {
            self.first_print_layer_height
        }
    }

    /// Check if the first object layer height is fixed
    /// Slicing.hpp:42
    pub fn first_object_layer_height_fixed(&self) -> bool {
        // Slicing.hpp:42
        !self.has_raft() || self.first_object_layer_bridging
    }

    /// Height of the object to be printed. This value does not contain the raft height.
    /// Slicing.hpp:45
    pub fn object_print_z_height(&self) -> CoordF {
        // Slicing.hpp:45
        self.object_print_z_max - self.object_print_z_min
    }

    /// OrcaSlicer and Snapmaker Orca, Slicing.hpp `coordf_t object_print_z_uncompensated_height() const`: the height of the
    /// object without the raft and without the compensation of the shrinkage.
    pub fn object_print_z_uncompensated_height(&self) -> CoordF {
        self.object_print_z_uncompensated_max - self.object_print_z_min
    }

    /// Slicing.hpp:73-75 `coordf_t to_base_layer_height(coordf_t height) const`
    pub fn to_base_layer_height(&self, height: CoordF) -> CoordF {
        height * (if self.layer_grid_multiplier > 0 { self.layer_grid_multiplier } else { 1 }) as CoordF
            / (if self.layer_grid_subdivision > 0 { self.layer_grid_subdivision } else { 1 }) as CoordF
    }

    /// Slicing.hpp:76-77 `coordf_t to_layer_height_limit(coordf_t height) const`
    pub fn to_layer_height_limit(&self, height: CoordF) -> CoordF {
        height / (if self.layer_grid_subdivision > 0 { self.layer_grid_subdivision } else { 1 }) as CoordF
    }

    /// The value of a default-constructed C++ `SlicingParameters` (Slicing.hpp:31, the member
    /// initializers): every number 0, every flag false, both grid factors 1. The Rust `Default`
    /// carries other values the live pipeline relies on.
    pub fn zero_initialized() -> Self {
        Self {
            valid: false,
            layer_height: 0.0,
            layer_grid_subdivision: 1,
            layer_grid_multiplier: 1,
            single_diameter_layering: false,
            min_layer_height: 0.0,
            max_layer_height: 0.0,
            base_raft_layers: 0,
            interface_raft_layers: 0,
            base_raft_layer_height: 0.0,
            interface_raft_layer_height: 0.0,
            contact_raft_layer_height: 0.0,
            raft_first_layer_height: 0.0,
            raft_filament_id: 0,
            raft_nozzle_diameter: 0.0,
            raft_interface_filament_id: 0,
            raft_interface_nozzle_diameter: 0.0,
            first_object_layer_bridging: false,
            soluble_interface: false,
            zero_gap_interface_top: false,
            zero_gap_interface_bottom: false,
            zero_gap_interface_raft: false,
            gap_raft_object: 0.0,
            gap_object_support: 0.0,
            gap_support_object: 0.0,
            max_suport_layer_height: 0.0,
            first_print_layer_height: 0.0,
            first_object_layer_height: 0.0,
            raft_base_top_z: 0.0,
            raft_interface_top_z: 0.0,
            raft_contact_top_z: 0.0,
            object_print_z_min: 0.0,
            object_print_z_max: 0.0,
            object_print_z_uncompensated_max: 0.0,
            object_shrinkage_compensation_z: 0.0,
            belt_floor: BeltFloorParams::default(),
        }
    }
}

/// Default trait implementation for SlicingParams
/// Slicing.hpp:31
impl Default for SlicingParams {
    // Create default SlicingParams with standard values
    // Slicing.hpp:31
    fn default() -> Self {
        Self {
            valid: false,
            layer_height: 0.2,
            layer_grid_subdivision: 1,
            layer_grid_multiplier: 1,
            single_diameter_layering: false,
            min_layer_height: 0.07,
            max_layer_height: 0.3,
            base_raft_layers: 0,
            interface_raft_layers: 0,
            base_raft_layer_height: 0.3,
            interface_raft_layer_height: 0.2,
            contact_raft_layer_height: 0.2,
            raft_first_layer_height: 0.0,
            raft_filament_id: 0,
            raft_nozzle_diameter: 0.0,
            raft_interface_filament_id: 0,
            raft_interface_nozzle_diameter: 0.0,
            first_object_layer_bridging: false,
            soluble_interface: false,
            zero_gap_interface_top: false,
            zero_gap_interface_bottom: false,
            zero_gap_interface_raft: false,
            gap_raft_object: 0.1,
            gap_object_support: 0.2,
            gap_support_object: 0.2,
            max_suport_layer_height: 0.0,
            first_print_layer_height: 0.2,
            first_object_layer_height: 0.2,
            raft_base_top_z: 0.0,
            raft_interface_top_z: 0.0,
            raft_contact_top_z: 0.0,
            object_print_z_min: 0.0,
            object_print_z_max: 0.0,
            object_print_z_uncompensated_max: 0.0,
            object_shrinkage_compensation_z: 0.0,
            belt_floor: BeltFloorParams::default(),
        }
    }
}

/// Display trait implementation for SlicingParams
/// Slicing.hpp:29
impl fmt::Display for SlicingParams {
    // Format SlicingParams for display
    // Slicing.hpp:29
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "SlicingParams(layer_height={:.3}mm, first_layer={:.3}mm)",
            self.layer_height, self.first_print_layer_height
        )
    }
}

/// Check if two slicing parameter sets produce the same layering.
/// Slicing.hpp:103-131
pub fn equal_layering(sp1: &SlicingParams, sp2: &SlicingParams) -> bool {
    // Slicing.hpp:105-106
    debug_assert!(sp1.valid);
    debug_assert!(sp2.valid);
    // Slicing.hpp:107-130. Exact equality (matching C++). max_suport_layer_height
    // is commented out and the soluble/gap comparisons are behind `#if 0` upstream.
    sp1.base_raft_layers == sp2.base_raft_layers
        && sp1.interface_raft_layers == sp2.interface_raft_layers
        && sp1.base_raft_layer_height == sp2.base_raft_layer_height
        && sp1.interface_raft_layer_height == sp2.interface_raft_layer_height
        && sp1.contact_raft_layer_height == sp2.contact_raft_layer_height
        // Slicing.hpp 144 (7aff212). Without an automatic raft it is the first layer height of both, in either pin.
        && sp1.raft_first_layer_height == sp2.raft_first_layer_height
        && sp1.layer_height == sp2.layer_height
        && sp1.layer_grid_subdivision == sp2.layer_grid_subdivision
        && sp1.layer_grid_multiplier == sp2.layer_grid_multiplier
        && sp1.single_diameter_layering == sp2.single_diameter_layering
        && sp1.min_layer_height == sp2.min_layer_height
        && sp1.max_layer_height == sp2.max_layer_height
        && sp1.first_print_layer_height == sp2.first_print_layer_height
        && sp1.first_object_layer_height == sp2.first_object_layer_height
        && sp1.first_object_layer_bridging == sp2.first_object_layer_bridging
        && sp1.raft_base_top_z == sp2.raft_base_top_z
        && sp1.raft_interface_top_z == sp2.raft_interface_top_z
        && sp1.raft_contact_top_z == sp2.raft_contact_top_z
        && sp1.object_print_z_min == sp2.object_print_z_min
}

use crate::libslic3r::EPSILON;

// Slicing.cpp:26-28: min/max_layer_height_from_nozzle, SlicingParameters::create_from_config,
// custom_layer_heights_within_limits and layer_height_profile_from_ranges are at the end of the
// file, after the functions the file had before them.

// Slicing.cpp:26
pub const MIN_LAYER_HEIGHT: CoordF = 0.01;
// Slicing.cpp:27
const MIN_LAYER_HEIGHT_DEFAULT: CoordF = 0.07;
// Slicing.cpp:26
pub const LAYER_HEIGHT_CHANGE_STEP: f64 = 0.04;

/// Linear interpolation, matching C++ `lerp(a, b, t) = (1 - t) * a + t * b`.
/// libslic3r.h:280-285
#[inline]
pub fn lerp(a: CoordF, b: CoordF, t: CoordF) -> CoordF {
    // libslic3r.h:284 `return (Number(1) - t) * a + t * b;`: clang (-ffp-contract=on) fuses the left
    // product into the sum. SLICING_LERP_FMA=0 gives the unfused sum this file had before R919.
    if crate::faithful_gate("SLICING_LERP_FMA") {
        return (1.0 - t).mul_add(a, t * b);
    }
    (1.0 - t) * a + t * b
}

/// `is_approx(value, test_value) = |value - test_value| < EPSILON`.
/// libslic3r.h:287-291
#[inline]
pub fn is_approx(value: CoordF, test_value: CoordF) -> bool {
    // libslic3r.h:290
    (value - test_value).abs() < EPSILON
}

/// Based on the work of @platsch.
/// Fill layer_height_profile by heights ensuring a prescribed maximum cusp height.
/// Slicing.cpp:237-330
pub fn layer_height_profile_adaptive(
    slicing_params: &SlicingParams,
    object: &crate::model::ModelObject,
    quality_factor: f32,
) -> Vec<f64> {
    // 1) Initialize the SlicingAdaptive class with the object meshes.
    // Slicing.cpp:242-244
    let mut as_ = crate::slicing_adaptive::SlicingAdaptive::default();
    as_.set_slicing_parameters(slicing_params.clone());
    as_.prepare(object);

    // 2) Generate layers using the algorithm of @platsch
    // Slicing.cpp:247
    let mut layer_height_profile: Vec<f64> = Vec::new();
    // Slicing.cpp:248-249
    layer_height_profile.push(0.0);
    layer_height_profile.push(slicing_params.first_object_layer_height);
    // Slicing.cpp:250
    if slicing_params.first_object_layer_height_fixed() {
        // Slicing.cpp:251-252
        layer_height_profile.push(slicing_params.first_object_layer_height);
        layer_height_profile.push(slicing_params.first_object_layer_height);
    }
    // Slicing.cpp:254
    let mut print_z = slicing_params.first_object_layer_height;
    // last facet visited by the as.next_layer_height() function, where the facets are sorted by their increasing Z span.
    // Slicing.cpp:256
    let mut current_facet: usize = 0;
    // loop until we have at least one layer and the max slice_z reaches the object height
    // Slicing.cpp:258
    while print_z + EPSILON < slicing_params.object_print_z_height() {
        // Slicing.cpp:259
        let mut height = slicing_params.max_layer_height as f32;
        // determine next layer height
        // Slicing.cpp:262
        let cusp_height = as_.next_layer_height(print_z as f32, quality_factor, &mut current_facet);

        // Slicing.cpp:264-288: horizontal feature check is behind `#if 0` upstream; omitted.

        // Slicing.cpp:289
        height = cusp_height.min(height);

        // Slicing.cpp:291-310: z-gradation and custom-range overrides are commented out upstream; omitted.

        //BBS: avoid the layer height change to be too steep
        // Slicing.cpp:312
        let last_h = *layer_height_profile.last().unwrap();
        if last_h < height as f64 && height as f64 - last_h > LAYER_HEIGHT_CHANGE_STEP {
            // Slicing.cpp:313
            height = (last_h + LAYER_HEIGHT_CHANGE_STEP) as f32;
        } else if last_h > height as f64 && last_h - height as f64 > LAYER_HEIGHT_CHANGE_STEP {
            // Slicing.cpp:315
            height = (last_h - LAYER_HEIGHT_CHANGE_STEP) as f32;
        }

        // Slicing.cpp:317-318
        layer_height_profile.push(print_z);
        layer_height_profile.push(height as f64);
        // Slicing.cpp:319
        print_z += height as f64;
    }

    // Slicing.cpp:322
    let z_gap =
        slicing_params.object_print_z_height() - layer_height_profile[layer_height_profile.len() - 2];
    // Slicing.cpp:323
    if z_gap > 0.0 {
        // Slicing.cpp:325
        layer_height_profile.push(slicing_params.object_print_z_height());
        // Slicing.cpp:326
        layer_height_profile
            .push(z_gap.clamp(slicing_params.min_layer_height, slicing_params.max_layer_height));
    }

    // Slicing.cpp:329
    layer_height_profile
}

/// Type of a layer-height editing action.
/// Slicing.hpp:157-162
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LayerHeightEditActionType {
    /// Slicing.hpp:158
    Increase = 0,
    /// Slicing.hpp:159
    Decrease = 1,
    /// Slicing.hpp:160
    Reduce = 2,
    /// Slicing.hpp:161
    Smooth = 3,
}

/// Parameters controlling the gaussian smoothing of a layer height profile.
/// Slicing.hpp:144-151
#[derive(Clone, Copy, Debug)]
pub struct HeightProfileSmoothingParams {
    /// Slicing.hpp:146
    pub radius: u32,
    /// Slicing.hpp:147
    pub keep_min: bool,
}

impl Default for HeightProfileSmoothingParams {
    // Slicing.hpp:149
    fn default() -> Self {
        Self {
            radius: 5,
            keep_min: false,
        }
    }
}

impl HeightProfileSmoothingParams {
    /// Slicing.hpp:149
    pub fn new() -> Self {
        // Slicing.hpp:149
        Self::default()
    }

    /// Slicing.hpp:150
    pub fn with_params(radius: u32, keep_min: bool) -> Self {
        // Slicing.hpp:150
        Self { radius, keep_min }
    }
}

/// Smooth a layer height profile with a biased gaussian blur, repeated up to 6 times.
/// Slicing.cpp:332-439
pub fn smooth_height_profile(
    profile: &[f64],
    slicing_params: &SlicingParams,
    smoothing_params: &HeightProfileSmoothingParams,
) -> Vec<f64> {
    // Slicing.cpp:335-352
    let gauss_kernel = |radius: u32| -> Vec<f64> {
        // Slicing.cpp:336
        let size = 2 * radius + 1;
        // Slicing.cpp:337
        let mut ret: Vec<f64> = Vec::with_capacity(size as usize);

        // Reworked from static inline int getGaussianKernelSize(float sigma) taken from opencv-4.1.2\modules\features2d\src\kaze\AKAZEFeatures.cpp
        // Slicing.cpp:341
        // `0.3 * (double)(radius - 1) + 0.8`: clang contracts the product into the sum.
        let sigma = 0.3f64.mul_add(radius as f64 - 1.0, 0.8);
        // Slicing.cpp:342
        let two_sq_sigma = 2.0 * sigma * sigma;
        // Slicing.cpp:343
        let inv_root_two_pi_sq_sigma = 1.0 / (std::f64::consts::PI * two_sq_sigma).sqrt();

        // Slicing.cpp:345
        for i in 0..size {
            // Slicing.cpp:347
            let x = i as f64 - radius as f64;
            // Slicing.cpp:348
            ret.push(inv_root_two_pi_sq_sigma * (-x * x / two_sq_sigma).exp());
        }

        ret
    };

    // Slicing.cpp:334-410
    let gauss_blur = |profile: &[f64], smoothing_params: &HeightProfileSmoothingParams| -> Vec<f64> {
        // skip first layer ?
        // Slicing.cpp:355
        let skip_count: usize = if slicing_params.first_object_layer_height_fixed() {
            4
        } else {
            0
        };

        // not enough data to smmoth
        // Slicing.cpp:358
        if profile.len() as i64 - (skip_count as i64) < 6 {
            return profile.to_vec();
        }

        // Slicing.cpp:361
        let radius = smoothing_params.radius.max(1);
        // Slicing.cpp:362
        let kernel = gauss_kernel(radius);
        // Slicing.cpp:363
        let two_radius = 2 * radius as i32;

        // Slicing.cpp:365-367
        let size = profile.len();
        let mut ret: Vec<f64> = Vec::with_capacity(size);

        // leave first layer untouched
        // Slicing.cpp:370
        for i in 0..skip_count {
            ret.push(profile[i]);
        }

        // smooth the rest of the profile by biasing a gaussian blur
        // the bias moves the smoothed profile closer to the min_layer_height
        // Slicing.cpp:377
        let delta_h = slicing_params.max_layer_height - slicing_params.min_layer_height;
        // Slicing.cpp:378
        let inv_delta_h = if delta_h != 0.0 { 1.0 / delta_h } else { 1.0 };

        // Slicing.cpp:380
        let max_dz_band = radius as f64 * slicing_params.layer_height;
        // Slicing.cpp:381
        let mut i = skip_count;
        while i < size {
            // Slicing.cpp:383
            let zi = profile[i];
            // Slicing.cpp:384
            let hi = profile[i + 1];
            // Slicing.cpp:385
            ret.push(zi);
            // Slicing.cpp:386
            ret.push(0.0);
            // Slicing.cpp:387: double& height = ret.back();
            let mut height = 0.0_f64;
            // Slicing.cpp:388
            let begin = ((i as i32) - two_radius).max(skip_count as i32);
            // Slicing.cpp:389
            let end = ((i as i32) + two_radius).min(size as i32 - 2);
            // Slicing.cpp:390
            let mut weight_total = 0.0_f64;
            // Slicing.cpp:391
            let mut j = begin;
            while j <= end {
                // Slicing.cpp:393
                let kernel_id = (radius as i32 + (j - i as i32) / 2) as usize;
                // Slicing.cpp:394
                let dz = (zi - profile[j as usize]).abs();
                // Slicing.cpp:395
                if dz * slicing_params.layer_height <= max_dz_band {
                    // Slicing.cpp:397
                    let dh = (slicing_params.max_layer_height - profile[j as usize + 1]).abs();
                    // Slicing.cpp:398
                    let weight = kernel[kernel_id] * (dh * inv_delta_h).sqrt();
                    // Slicing.cpp:399 (`height += weight * profile[j + 1]`, contracted)
                    height = weight.mul_add(profile[j as usize + 1], height);
                    // Slicing.cpp:400
                    weight_total += weight;
                }
                // Slicing.cpp:391
                j += 2;
            }

            // Slicing.cpp:404
            height = (if weight_total == 0.0 {
                hi
            } else {
                height / weight_total
            })
            .clamp(slicing_params.min_layer_height, slicing_params.max_layer_height);
            // Slicing.cpp:405
            if smoothing_params.keep_min {
                // Slicing.cpp:406
                height = height.min(hi);
            }
            // Write back the computed height into the (z, height) pair.
            *ret.last_mut().unwrap() = height;

            // Slicing.cpp:381
            i += 2;
        }

        ret
    };

    // Slicing.cpp:429-437
    let mut count = 0;
    let mut ret = profile.to_vec();
    // bool has_steep_change = has_steep_height_change(ret, LAYER_HEIGHT_CHANGE_STEP);
    while /* has_steep_change && */ count < 6 {
        // Slicing.cpp:433
        ret = gauss_blur(&ret, smoothing_params);
        // has_steep_change = has_steep_height_change(ret, LAYER_HEIGHT_CHANGE_STEP);
        count += 1;
    }
    ret
}

/// Modify a layer height profile around `z` by `layer_thickness_delta`, weighted within a cosine band.
/// Slicing.cpp:441-628
pub fn adjust_layer_height_profile(
    slicing_params: &SlicingParams,
    layer_height_profile: &mut Vec<f64>,
    z: CoordF,
    mut layer_thickness_delta: CoordF,
    band_width: CoordF,
    action: LayerHeightEditActionType,
) {
    // Constrain the profile variability by the 1st layer height.
    // Slicing.cpp:450-453
    let z_span_variable: (CoordF, CoordF) = (
        if slicing_params.first_object_layer_height_fixed() {
            slicing_params.first_object_layer_height
        } else {
            0.0
        },
        slicing_params.object_print_z_height(),
    );
    // Slicing.cpp:454
    if z < z_span_variable.0 || z > z_span_variable.1 {
        return;
    }

    debug_assert!(layer_height_profile.len() >= 2); // Slicing.cpp:457
    debug_assert!(
        // Slicing.cpp:458
        (layer_height_profile[layer_height_profile.len() - 2] - slicing_params.object_print_z_height()).abs()
            < EPSILON
    );

    // 1) Get the current layer thickness at z.
    // Slicing.cpp:461
    let mut current_layer_height = slicing_params.layer_height;
    // Slicing.cpp:462
    let mut i = 0;
    while i < layer_height_profile.len() {
        // Slicing.cpp:463
        if i + 2 == layer_height_profile.len() {
            // Slicing.cpp:464
            current_layer_height = layer_height_profile[i + 1];
            break;
        } else if layer_height_profile[i + 2] > z {
            // Slicing.cpp:467-470
            let z1 = layer_height_profile[i];
            let h1 = layer_height_profile[i + 1];
            let z2 = layer_height_profile[i + 2];
            let h2 = layer_height_profile[i + 3];
            // Slicing.cpp:471
            current_layer_height = lerp(h1, h2, (z - z1) / (z2 - z1));
            break;
        }
        i += 2;
    }

    // 2) Is it possible to apply the delta?
    // Slicing.cpp:477
    match action {
        // Slicing.cpp:478-490
        LayerHeightEditActionType::Decrease | LayerHeightEditActionType::Increase => {
            if action == LayerHeightEditActionType::Decrease {
                // Slicing.cpp:479
                layer_thickness_delta = -layer_thickness_delta;
            }
            // Slicing.cpp:482
            if layer_thickness_delta > 0.0 {
                // Slicing.cpp:483
                if current_layer_height >= slicing_params.max_layer_height - EPSILON {
                    return;
                }
                // Slicing.cpp:485
                layer_thickness_delta =
                    layer_thickness_delta.min(slicing_params.max_layer_height - current_layer_height);
            } else {
                // Slicing.cpp:487
                if current_layer_height <= slicing_params.min_layer_height + EPSILON {
                    return;
                }
                // Slicing.cpp:489
                layer_thickness_delta =
                    layer_thickness_delta.max(slicing_params.min_layer_height - current_layer_height);
            }
        }
        // Slicing.cpp:492-498
        LayerHeightEditActionType::Reduce | LayerHeightEditActionType::Smooth => {
            // Slicing.cpp:494
            layer_thickness_delta = layer_thickness_delta.abs();
            // Slicing.cpp:495
            layer_thickness_delta =
                layer_thickness_delta.min((slicing_params.layer_height - current_layer_height).abs());
            // Slicing.cpp:496
            if layer_thickness_delta < EPSILON {
                return;
            }
        }
    }

    // 3) Densify the profile inside z +- band_width/2, remove duplicate Zs from the height profile inside the band.
    // Slicing.cpp:505
    let lo = z_span_variable.0.max(z - 0.5 * band_width);
    // Do not limit the upper side of the band, so that the modifications to the top point of the profile will be allowed.
    // Slicing.cpp:507
    let hi = z + 0.5 * band_width;
    // Slicing.cpp:508
    let z_step = 0.1;
    // Slicing.cpp:509
    let mut idx: usize = 0;
    // Slicing.cpp:510
    while idx < layer_height_profile.len() && layer_height_profile[idx] < lo {
        idx += 2;
    }
    // Slicing.cpp:512: size_t underflow when idx == 0 (lo <= profile[0]) wraps to
    // SIZE_MAX in C++; reproduce the wraparound so idx + 2 lands back at 0/1.
    idx = idx.wrapping_sub(2);

    // Slicing.cpp:514-515
    let mut profile_new: Vec<f64> = Vec::with_capacity(layer_height_profile.len());
    debug_assert!(idx.wrapping_add(1) < layer_height_profile.len()); // Slicing.cpp:516
    // Slicing.cpp:517
    profile_new.extend_from_slice(&layer_height_profile[..idx.wrapping_add(2)]);
    // Slicing.cpp:518
    let mut zz = lo;
    // Slicing.cpp:519
    let i_resampled_start = profile_new.len();
    // Slicing.cpp:520
    while zz < hi {
        // Slicing.cpp:521
        let next = idx + 2;
        // Slicing.cpp:522-523
        let z1 = layer_height_profile[idx];
        let h1 = layer_height_profile[idx + 1];
        // Slicing.cpp:524
        let mut height = h1;
        // Slicing.cpp:525
        if next < layer_height_profile.len() {
            // Slicing.cpp:526-527
            let z2 = layer_height_profile[next];
            let h2 = layer_height_profile[next + 1];
            // Slicing.cpp:528
            height = lerp(h1, h2, (zz - z1) / (z2 - z1));
        }
        // Adjust height by layer_thickness_delta.
        // Slicing.cpp:531
        let weight = if (zz - z).abs() < 0.5 * band_width {
            // `0.5 + 0.5 * cos(..)`, contracted.
            0.5f64.mul_add((2.0 * std::f64::consts::PI * (zz - z) / band_width).cos(), 0.5)
        } else {
            0.0
        };
        // Slicing.cpp:532
        match action {
            // Slicing.cpp:533-536
            LayerHeightEditActionType::Increase | LayerHeightEditActionType::Decrease => {
                // `height += weight * layer_thickness_delta`, contracted.
                height = weight.mul_add(layer_thickness_delta, height);
            }
            // Slicing.cpp:537-546
            LayerHeightEditActionType::Reduce => {
                // Slicing.cpp:539
                let delta = height - slicing_params.layer_height;
                // Slicing.cpp:540
                let mut step = weight * layer_thickness_delta;
                // Slicing.cpp:541
                step = if delta.abs() > step {
                    if delta > 0.0 {
                        -step
                    } else {
                        step
                    }
                } else {
                    -delta
                };
                // Slicing.cpp:544
                height += step;
            }
            // Slicing.cpp:547-551: Don't modify the profile during resampling process, do it at the next step.
            LayerHeightEditActionType::Smooth => {}
        }
        // Slicing.cpp:556
        height = height.clamp(slicing_params.min_layer_height, slicing_params.max_layer_height);
        // Slicing.cpp:557
        if zz == z_span_variable.1 {
            // This is the last point of the profile.
            // Slicing.cpp:559
            if profile_new[profile_new.len() - 2] + EPSILON > zz {
                // Slicing.cpp:560-561
                profile_new.pop();
                profile_new.pop();
            }
            // Slicing.cpp:563-564
            profile_new.push(zz);
            profile_new.push(height);
            // Slicing.cpp:565
            idx = layer_height_profile.len();
            break;
        }
        // Avoid entering a too short segment.
        // Slicing.cpp:569
        if profile_new[profile_new.len() - 2] + EPSILON < zz {
            // Slicing.cpp:570-571
            profile_new.push(zz);
            profile_new.push(height);
        }
        // Limit zz to the object height, so the next iteration the last profile point will be set.
        // Slicing.cpp:574
        zz = (zz + z_step).min(z_span_variable.1);
        // Slicing.cpp:575
        idx = next;
        // Slicing.cpp:576
        while idx < layer_height_profile.len() && layer_height_profile[idx] < zz {
            idx += 2;
        }
        // Slicing.cpp:578
        idx -= 2;
    }

    // Slicing.cpp:581
    idx += 2;
    debug_assert!(idx > 0); // Slicing.cpp:582
    // Slicing.cpp:583
    let i_resampled_end = profile_new.len();
    // Slicing.cpp:584
    if idx < layer_height_profile.len() {
        debug_assert!(zz >= layer_height_profile[idx - 2]); // Slicing.cpp:585
        debug_assert!(zz <= layer_height_profile[idx]); // Slicing.cpp:586
        // Slicing.cpp:587
        profile_new.extend_from_slice(&layer_height_profile[idx..]);
    }
    // Slicing.cpp:589
    else if profile_new[profile_new.len() - 2] + 0.5 * EPSILON < z_span_variable.1 {
        // Slicing.cpp:590
        let n = layer_height_profile.len();
        profile_new.extend_from_slice(&layer_height_profile[n - 2..]);
    }
    // Slicing.cpp:592
    *layer_height_profile = profile_new;

    // Slicing.cpp:594
    if action == LayerHeightEditActionType::Smooth {
        // Slicing.cpp:595-596
        let mut i_resampled_start = i_resampled_start;
        if i_resampled_start == 0 {
            i_resampled_start += 1;
        }
        // Slicing.cpp:597-598
        let mut i_resampled_end = i_resampled_end;
        if i_resampled_end == layer_height_profile.len() {
            i_resampled_end -= 2;
        }
        // Slicing.cpp:599
        let n_rounds = 6;
        // Slicing.cpp:600
        for _i_round in 0..n_rounds {
            // Slicing.cpp:601
            let profile_new = layer_height_profile.clone();
            // Slicing.cpp:602
            let mut i = i_resampled_start;
            while i < i_resampled_end {
                // Slicing.cpp:603
                let zz = profile_new[i];
                // Slicing.cpp:604
                let t = if (zz - z).abs() < 0.5 * band_width {
                    // `0.25 + 0.25 * cos(..)`, contracted.
                    0.25f64.mul_add((2.0 * std::f64::consts::PI * (zz - z) / band_width).cos(), 0.25)
                } else {
                    0.0
                };
                debug_assert!(t >= 0.0 && t <= 0.500_000_1); // Slicing.cpp:605
                // Slicing.cpp:606
                if i == 0 {
                    // Slicing.cpp:607
                    // `(1. - t) * a + t * b`: the left product contracted into the sum.
                    layer_height_profile[i + 1] = (1.0 - t).mul_add(profile_new[i + 1], t * profile_new[i + 3]);
                } else if i + 1 == profile_new.len() {
                    // Slicing.cpp:609
                    layer_height_profile[i + 1] = (1.0 - t).mul_add(profile_new[i + 1], t * profile_new[i - 1]);
                } else {
                    // Slicing.cpp:611
                    layer_height_profile[i + 1] =
                        (1.0 - t).mul_add(profile_new[i + 1], 0.5 * t * (profile_new[i - 1] + profile_new[i + 3]));
                }
                i += 2;
            }
        }
    }

    debug_assert!(layer_height_profile.len() > 2); // Slicing.cpp:616
    debug_assert!(layer_height_profile.len() % 2 == 0); // Slicing.cpp:617
    debug_assert!(layer_height_profile[0] == 0.0); // Slicing.cpp:618
    debug_assert!(
        // Slicing.cpp:619
        (layer_height_profile[layer_height_profile.len() - 2] - slicing_params.object_print_z_height()).abs()
            < EPSILON
    );
}

/// Adjust the last 5 layers so the layer series ends exactly at the object height.
/// Slicing.cpp:630-721
pub fn adjust_layer_series_to_align_object_height(
    slicing_params: &SlicingParams,
    layer_series: &mut [f64],
) -> bool {
    // Slicing.cpp:632
    let object_height = slicing_params.object_print_z_height();
    // Slicing.cpp:633
    if is_approx(*layer_series.last().unwrap(), object_height) {
        return true;
    }

    // need at least 5 + 1(first_layer) layers to adjust the height
    // Slicing.cpp:637
    let layer_size = layer_series.len();
    // Slicing.cpp:638
    if layer_size < 12 {
        return false;
    }

    // Slicing.cpp:641-644
    let mut last_5_layers_height: Vec<CoordF> = Vec::new();
    for i in 0..5 {
        last_5_layers_height.push(
            layer_series[layer_size - 10 + 2 * i + 1] - layer_series[layer_size - 10 + 2 * i],
        );
    }

    // Slicing.cpp:646
    let mut gap = (*layer_series.last().unwrap() - object_height).abs();
    // to record whether every layer can adjust layer height
    // Slicing.cpp:647
    let mut can_adjust = [true; 5];
    // Slicing.cpp:648
    let taller_than_object = *layer_series.last().unwrap() < object_height;

    // Slicing.cpp:650-656
    let get_valid_size = |can_adjust: &[bool; 5]| -> i32 {
        let mut valid_size = 0;
        for &b_adjust in can_adjust.iter() {
            valid_size += if b_adjust { 1 } else { 0 };
        }
        valid_size
    };

    // Slicing.cpp:658-697
    let adjust_layer_height = |gap: CoordF,
                               last_5_layers_height: &mut [CoordF],
                               can_adjust: &mut [bool; 5]|
     -> CoordF {
        // Slicing.cpp:659
        let delta_gap = gap / get_valid_size(can_adjust) as CoordF;
        // Slicing.cpp:660
        let mut remain_gap = 0.0;
        // Slicing.cpp:661
        for i in 0..last_5_layers_height.len() {
            // Slicing.cpp:662: coordf_t& l_height = last_5_layers_height[i];
            // Slicing.cpp:663
            if taller_than_object {
                // Slicing.cpp:664
                if can_adjust[i] && is_approx(last_5_layers_height[i], slicing_params.max_layer_height) {
                    // Slicing.cpp:665-666
                    remain_gap += delta_gap;
                    can_adjust[i] = false;
                    continue;
                }

                // Slicing.cpp:670
                if can_adjust[i]
                    && last_5_layers_height[i] + delta_gap > slicing_params.max_layer_height
                {
                    // Slicing.cpp:671-673
                    remain_gap += last_5_layers_height[i] + delta_gap - slicing_params.max_layer_height;
                    last_5_layers_height[i] = slicing_params.max_layer_height;
                    can_adjust[i] = false;
                } else {
                    // Slicing.cpp:676
                    last_5_layers_height[i] += delta_gap;
                }
            } else {
                // Slicing.cpp:680
                if can_adjust[i] && is_approx(last_5_layers_height[i], slicing_params.min_layer_height) {
                    // Slicing.cpp:681-682
                    remain_gap += delta_gap;
                    can_adjust[i] = false;
                    continue;
                }

                // Slicing.cpp:686
                if can_adjust[i]
                    && last_5_layers_height[i] - delta_gap < slicing_params.min_layer_height
                {
                    // Slicing.cpp:687-689
                    remain_gap += slicing_params.min_layer_height + delta_gap - last_5_layers_height[i];
                    last_5_layers_height[i] = slicing_params.min_layer_height;
                    can_adjust[i] = false;
                } else {
                    // Slicing.cpp:692
                    last_5_layers_height[i] -= delta_gap;
                }
            }
        }
        // Slicing.cpp:696
        remain_gap
    };

    // Slicing.cpp:699
    while gap > 0.0 {
        // Slicing.cpp:700
        let valid_size = get_valid_size(&can_adjust);
        // Slicing.cpp:701
        if valid_size == 0 {
            // 5 layers can not adjust z within valid layer height
            return false;
        }

        // Slicing.cpp:706
        gap = adjust_layer_height(gap, &mut last_5_layers_height, &mut can_adjust);
        // Slicing.cpp:707
        if is_approx(gap, 0.0) {
            // adjust succeed
            break;
        }
    }

    // Slicing.cpp:713-718
    for i in 0..last_5_layers_height.len() {
        // Slicing.cpp:714
        if i > 0 {
            // Slicing.cpp:715
            layer_series[layer_size - 10 + 2 * i] = layer_series[layer_size - 10 + 2 * i - 1];
        }
        // Slicing.cpp:717
        layer_series[layer_size - 10 + 2 * i + 1] =
            layer_series[layer_size - 10 + 2 * i] + last_5_layers_height[i];
    }

    true
}

/// Produce object layers as pairs of low / high layer boundaries, stored into a linear vector: Slicing.cpp
/// `generate_object_layers(...)` of the engine.
pub fn generate_object_layers(slicing_params: &SlicingParams, layer_height_profile: &[f64], is_precise_z_height: bool) -> Vec<f64> {
    crate::engine::engine().generate_object_layers(slicing_params, layer_height_profile, is_precise_z_height)
}

/// Produce object layers as pairs of low / high layer boundaries, stored into a linear vector.
/// Slicing.cpp:723-779
pub fn generate_object_layers_bambu(
    slicing_params: &SlicingParams,
    layer_height_profile: &[f64],
    is_precise_z_height: bool,
) -> Vec<f64> {
    debug_assert!(!layer_height_profile.is_empty()); // Slicing.cpp:729

    // Slicing.cpp:731-732
    let mut print_z: CoordF = 0.0;
    let mut height: CoordF;

    // Slicing.cpp:734
    let mut out: Vec<f64> = Vec::new();

    // Slicing.cpp:736
    if slicing_params.first_object_layer_height_fixed() {
        // Slicing.cpp:737
        out.push(0.0);
        // Slicing.cpp:738
        print_z = slicing_params.first_object_layer_height;
        // Slicing.cpp:739
        out.push(print_z);
    }

    // Slicing.cpp:742
    let mut idx_layer_height_profile: usize = 0;
    // loop until we have at least one layer and the max slice_z reaches the object height
    // Slicing.cpp:744
    let mut slice_z = print_z + 0.5 * slicing_params.min_layer_height;
    // Slicing.cpp:745
    while slice_z < slicing_params.object_print_z_height() {
        // Slicing.cpp:746
        height = slicing_params.min_layer_height;
        // Slicing.cpp:747
        if idx_layer_height_profile < layer_height_profile.len() {
            // Slicing.cpp:748
            let mut next = idx_layer_height_profile + 2;
            // Slicing.cpp:749
            loop {
                // Slicing.cpp:750
                if next >= layer_height_profile.len() || slice_z < layer_height_profile[next] {
                    break;
                }
                // Slicing.cpp:752-753
                idx_layer_height_profile = next;
                next += 2;
            }
            // Slicing.cpp:755-756
            let z1 = layer_height_profile[idx_layer_height_profile];
            let h1 = layer_height_profile[idx_layer_height_profile + 1];
            // Slicing.cpp:757
            height = h1;
            // Slicing.cpp:758
            if next < layer_height_profile.len() {
                // Slicing.cpp:759-760
                let z2 = layer_height_profile[next];
                let h2 = layer_height_profile[next + 1];
                // Slicing.cpp:761
                height = lerp(h1, h2, (slice_z - z1) / (z2 - z1));
                debug_assert!(
                    // Slicing.cpp:762
                    height >= slicing_params.min_layer_height - EPSILON
                        && height <= slicing_params.max_layer_height + EPSILON
                );
            }
        }
        // Slicing.cpp:765
        slice_z = print_z + 0.5 * height;
        // Slicing.cpp:766
        if slice_z >= slicing_params.object_print_z_height() {
            break;
        }
        debug_assert!(height > slicing_params.min_layer_height - EPSILON); // Slicing.cpp:768
        debug_assert!(height < slicing_params.max_layer_height + EPSILON); // Slicing.cpp:769
        // Slicing.cpp:770
        out.push(print_z);
        // Slicing.cpp:771
        print_z += height;
        // Slicing.cpp:772
        slice_z = print_z + 0.5 * slicing_params.min_layer_height;
        // Slicing.cpp:773
        out.push(print_z);
    }

    // Slicing.cpp:776
    if is_precise_z_height {
        adjust_layer_series_to_align_object_height(slicing_params, &mut out);
    }
    // Slicing.cpp:778
    out
}

/// Check whether the layer height profile describes a fixed layer height profile.
/// Slicing.cpp:782-813
pub fn check_object_layers_fixed(
    slicing_params: &SlicingParams,
    layer_height_profile: &[f64],
) -> bool {
    debug_assert!(layer_height_profile.len() >= 4); // Slicing.cpp:786
    debug_assert!(layer_height_profile.len() % 2 == 0); // Slicing.cpp:787
    debug_assert!(layer_height_profile[0] == 0.0); // Slicing.cpp:788

    // Slicing.cpp:790
    if layer_height_profile.len() != 4 && layer_height_profile.len() != 8 {
        return false;
    }

    // Slicing.cpp:793
    let fixed_step1 = is_approx(layer_height_profile[1], layer_height_profile[3]);
    // Slicing.cpp:794
    let fixed_step2 = layer_height_profile.len() == 4
        || (layer_height_profile[2] == layer_height_profile[4]
            && is_approx(layer_height_profile[5], layer_height_profile[7]));

    // Slicing.cpp:797
    if !fixed_step1 || !fixed_step2 {
        return false;
    }

    // Slicing.cpp:800
    if layer_height_profile[2] < 0.5 * slicing_params.first_object_layer_height + EPSILON
        || !is_approx(layer_height_profile[3], slicing_params.first_object_layer_height)
    {
        return false;
    }

    // Slicing.cpp:804
    let z_max = layer_height_profile[layer_height_profile.len() - 2];
    // Slicing.cpp:805
    let z_2nd = slicing_params.first_object_layer_height + 0.5 * slicing_params.layer_height;
    // Slicing.cpp:806
    if z_2nd > z_max {
        return true;
    }
    // Slicing.cpp:808
    if z_2nd < layer_height_profile[layer_height_profile.len() - 4] + EPSILON
        || !is_approx(*layer_height_profile.last().unwrap(), slicing_params.layer_height)
    {
        return false;
    }

    // Slicing.cpp:812
    true
}

/// Produce a 1D texture packed into a 2D texture describing in the RGBA format
/// the planned object layers.
/// Returns number of cells used by the texture of the 0th LOD level.
/// Slicing.cpp:815-925
pub fn generate_layer_height_texture(
    slicing_params: &SlicingParams,
    layers: &[CoordF],
    data: &mut [u8],
    rows: i32,
    cols: i32,
    level_of_detail_2nd_level: bool,
) -> i32 {
    // https://github.com/aschn/gnuplot-colorbrewer
    // Slicing.cpp:821-829. Vec3crd palette entries (hex int literals preserved).
    let palette_raw: [[i32; 3]; 8] = [
        [0x01A, 0x098, 0x050],
        [0x066, 0x0BD, 0x063],
        [0x0A6, 0x0D9, 0x06A],
        [0x0D9, 0x0F1, 0x0EB],
        [0x0FE, 0x0E6, 0x0EB],
        [0x0FD, 0x0AE, 0x061],
        [0x0F4, 0x06D, 0x043],
        [0x0D7, 0x030, 0x027],
    ];

    // Clear the main texture and the 2nd LOD level.
    // Slicing.cpp:832: memset is commented out upstream.
    // 2nd LOD level data start
    // Slicing.cpp:834: data1 = data + rows * cols * 4. Stored as an offset into `data`
    // so the negative-index pointer writes below can be expressed as buffer indices.
    let data1_offset = (rows * cols * 4) as usize;
    // Slicing.cpp:835
    let ncells = ((cols - 1) * rows).min(
        (16.0 * (slicing_params.object_print_z_height() / slicing_params.min_layer_height)).ceil()
            as i32,
    );
    // Slicing.cpp:836
    let ncells1 = ncells / 2;
    // Slicing.cpp:837
    let cols1 = cols / 2;
    // Slicing.cpp:838
    let z_to_cell = (ncells - 1) as CoordF / slicing_params.object_print_z_height();
    // Slicing.cpp:839
    let cell_to_z = slicing_params.object_print_z_height() / (ncells - 1) as CoordF;
    // Slicing.cpp:840
    let z_to_cell1 = (ncells1 - 1) as CoordF / slicing_params.object_print_z_height();
    // for color scaling
    // Slicing.cpp:842
    let mut hscale = 2.0
        * (slicing_params.max_layer_height - slicing_params.layer_height)
            .max(slicing_params.layer_height - slicing_params.min_layer_height);
    // Slicing.cpp:843
    if hscale == 0.0 {
        // All layers have the same height. Provide some height scale to avoid division by zero.
        // Slicing.cpp:845
        hscale = slicing_params.layer_height;
    }
    // Slicing.cpp:846
    let mut idx_layer = 0;
    while idx_layer < layers.len() {
        // Slicing.cpp:847-848
        let lo = layers[idx_layer];
        let mut hi = layers[idx_layer + 1];
        // Slicing.cpp:849
        let mid = 0.5 * (lo + hi);
        debug_assert!(mid <= slicing_params.object_print_z_height()); // Slicing.cpp:850
        // Slicing.cpp:851
        let h = hi - lo;
        // Slicing.cpp:852
        hi = hi.min(slicing_params.object_print_z_height());
        // Slicing.cpp:853
        let cell_first = ((lo * z_to_cell).ceil() as i32).clamp(0, ncells - 1);
        // Slicing.cpp:854
        let cell_last = ((hi * z_to_cell).floor() as i32).clamp(0, ncells - 1);
        // Slicing.cpp:855
        for cell in cell_first..=cell_last {
            // Slicing.cpp:856
            let idxf =
                (0.5 * hscale + (h - slicing_params.layer_height)) * (palette_raw.len() - 1) as CoordF / hscale;
            // Slicing.cpp:857
            let idx1 = (idxf.floor() as i32).clamp(0, (palette_raw.len() - 1) as i32);
            // Slicing.cpp:858
            let idx2 = ((palette_raw.len() - 1) as i32).min(idx1 + 1);
            // Slicing.cpp:859
            let t = idxf - idx1 as CoordF;
            // Slicing.cpp:860-861
            let color1 = palette_raw[idx1 as usize];
            let color2 = palette_raw[idx2 as usize];
            // Slicing.cpp:862
            let z = cell_to_z * cell as CoordF;
            debug_assert!(lo - EPSILON <= z && z <= hi + EPSILON); // Slicing.cpp:863
            // Intensity profile to visualize the layers.
            // Slicing.cpp:865
            let intensity = (std::f64::consts::PI * 0.7 * (mid - z) / h).cos();
            // Color mapping from layer height to RGB.
            // Slicing.cpp:867-870
            let color = [
                intensity * lerp(color1[0] as CoordF, color2[0] as CoordF, t),
                intensity * lerp(color1[1] as CoordF, color2[1] as CoordF, t),
                intensity * lerp(color1[2] as CoordF, color2[2] as CoordF, t),
            ];
            // Slicing.cpp:871
            let row = cell / (cols - 1);
            // Slicing.cpp:872
            let col = cell - row * (cols - 1);
            debug_assert!(row >= 0 && row < rows); // Slicing.cpp:873
            debug_assert!(col >= 0 && col < cols); // Slicing.cpp:874
            // Slicing.cpp:875: ptr = data + (row * cols + col) * 4
            let ptr = ((row * cols + col) * 4) as usize;
            // Slicing.cpp:876-879
            data[ptr] = (color[0] + 0.5).floor().clamp(0.0, 255.0) as u8;
            data[ptr + 1] = (color[1] + 0.5).floor().clamp(0.0, 255.0) as u8;
            data[ptr + 2] = (color[2] + 0.5).floor().clamp(0.0, 255.0) as u8;
            data[ptr + 3] = 255;
            // Slicing.cpp:880
            if col == 0 && row > 0 {
                // Duplicate the first value in a row as a last value of the preceding row.
                // Slicing.cpp:882-885: ptr[-4..-1]
                data[ptr - 4] = data[ptr];
                data[ptr - 3] = data[ptr + 1];
                data[ptr - 2] = data[ptr + 2];
                data[ptr - 1] = data[ptr + 3];
            }
        }
        // Slicing.cpp:888
        if level_of_detail_2nd_level {
            // Slicing.cpp:889
            let cell_first = ((lo * z_to_cell1).ceil() as i32).clamp(0, ncells1 - 1);
            // Slicing.cpp:890
            let cell_last = ((hi * z_to_cell1).floor() as i32).clamp(0, ncells1 - 1);
            // Slicing.cpp:891
            for cell in cell_first..=cell_last {
                // Slicing.cpp:892
                let idxf = (0.5 * hscale + (h - slicing_params.layer_height))
                    * (palette_raw.len() - 1) as CoordF
                    / hscale;
                // Slicing.cpp:893
                let idx1 = (idxf.floor() as i32).clamp(0, (palette_raw.len() - 1) as i32);
                // Slicing.cpp:894
                let idx2 = ((palette_raw.len() - 1) as i32).min(idx1 + 1);
                // Slicing.cpp:895
                let t = idxf - idx1 as CoordF;
                // Slicing.cpp:896-897
                let color1 = palette_raw[idx1 as usize];
                let color2 = palette_raw[idx2 as usize];
                // Color mapping from layer height to RGB.
                // Slicing.cpp:899-902
                let color = [
                    lerp(color1[0] as CoordF, color2[0] as CoordF, t),
                    lerp(color1[1] as CoordF, color2[1] as CoordF, t),
                    lerp(color1[2] as CoordF, color2[2] as CoordF, t),
                ];
                // Slicing.cpp:903
                let row = cell / (cols1 - 1);
                // Slicing.cpp:904
                let col = cell - row * (cols1 - 1);
                debug_assert!(row >= 0 && row < rows / 2); // Slicing.cpp:905
                debug_assert!(col >= 0 && col < cols / 2); // Slicing.cpp:906
                // Slicing.cpp:907: ptr = data1 + (row * cols1 + col) * 4
                let ptr = data1_offset + ((row * cols1 + col) * 4) as usize;
                // Slicing.cpp:908-911
                data[ptr] = (color[0] + 0.5).floor().clamp(0.0, 255.0) as u8;
                data[ptr + 1] = (color[1] + 0.5).floor().clamp(0.0, 255.0) as u8;
                data[ptr + 2] = (color[2] + 0.5).floor().clamp(0.0, 255.0) as u8;
                data[ptr + 3] = 255;
                // Slicing.cpp:912
                if col == 0 && row > 0 {
                    // Duplicate the first value in a row as a last value of the preceding row.
                    // Slicing.cpp:914-917: ptr[-4..-1]
                    data[ptr - 4] = data[ptr];
                    data[ptr - 3] = data[ptr + 1];
                    data[ptr - 2] = data[ptr + 2];
                    data[ptr - 1] = data[ptr + 3];
                }
            }
        }
        // Slicing.cpp:846
        idx_layer += 2;
    }

    // Returns number of cells of the 0th LOD level.
    // Slicing.cpp:924
    ncells
}

// ----------------------------------------------------------------------------------------------
// Slicing.cpp:29-312: the layer height limits of a nozzle, SlicingParameters::create_from_config,
// custom_layer_heights_within_limits and layer_height_profile_from_ranges.
// ----------------------------------------------------------------------------------------------

/// The static `PrintConfig` / `PrintObjectConfig` these functions take: a configuration holding
/// every member of the class.
pub type SlicingConfig = crate::print_config::config_def::DynamicPrintConfig;

/// `values.get_at(idx)` of a float vector option (Config.hpp: the first value past the end; an
/// index of -1 converted to `size_t` is past the end).
fn cfg_floats_get_at(config: &SlicingConfig, key: &str, idx: i32) -> CoordF {
    let values = crate::gcode::wipe_tower::cfg_floats(config, key);
    crate::gcode::wipe_tower::get_at(&values, idx as usize)
}

/// `config.<key>.value` of an int option.
fn cfg_int_value(config: &SlicingConfig, key: &str) -> i32 {
    use crate::config::ConfigOptionResolver;
    config.option(key).and_then(|o| o.get_int().ok()).unwrap_or(0)
}

/// Slicing.cpp:29-34 `inline coordf_t min_layer_height_from_nozzle(const PrintConfig &print_config, int idx_nozzle)`:
/// the minimum layer height for the variable layer height algorithm.
pub fn min_layer_height_from_nozzle(print_config: &SlicingConfig, idx_nozzle: i32) -> CoordF {
    let min_layer_height = cfg_floats_get_at(print_config, "min_layer_height", idx_nozzle - 1);
    if min_layer_height == 0. { MIN_LAYER_HEIGHT_DEFAULT } else { MIN_LAYER_HEIGHT.max(min_layer_height) }
}

/// Slicing.cpp:36-44 `inline coordf_t max_layer_height_from_nozzle(const PrintConfig &print_config, int idx_nozzle)`:
/// the maximum layer height for the variable layer height algorithm, 3/4 of a nozzle diameter by
/// default, not smaller than the minimum layer height.
pub fn max_layer_height_from_nozzle(print_config: &SlicingConfig, idx_nozzle: i32) -> CoordF {
    let min_layer_height = min_layer_height_from_nozzle(print_config, idx_nozzle);
    let max_layer_height = cfg_floats_get_at(print_config, "max_layer_height", idx_nozzle - 1);
    let nozzle_dmr = cfg_floats_get_at(print_config, "nozzle_diameter", idx_nozzle - 1);
    min_layer_height.max(if max_layer_height == 0. { 0.75 * nozzle_dmr } else { max_layer_height })
}

/// Slicing.hpp `namespace Slicing`: the layer height limits read from a `DynamicPrintConfig`.
#[allow(non_snake_case)]
pub mod Slicing {
    use super::{CoordF, SlicingConfig, MIN_LAYER_HEIGHT, MIN_LAYER_HEIGHT_DEFAULT};

    /// Slicing.cpp:46-51 `coordf_t Slicing::min_layer_height_from_nozzle(const DynamicPrintConfig &print_config, int idx_nozzle)`
    pub fn min_layer_height_from_nozzle(print_config: &SlicingConfig, idx_nozzle: i32) -> CoordF {
        // opt_float_nullable(key, idx): get_at of an unsigned index.
        let min_layer_height = super::cfg_floats_get_at(print_config, "min_layer_height", idx_nozzle - 1);
        if min_layer_height == 0. { MIN_LAYER_HEIGHT_DEFAULT } else { MIN_LAYER_HEIGHT.max(min_layer_height) }
    }

    /// Slicing.cpp:53-61 `coordf_t Slicing::max_layer_height_from_nozzle(const DynamicPrintConfig &print_config, int idx_nozzle)`
    pub fn max_layer_height_from_nozzle(print_config: &SlicingConfig, idx_nozzle: i32) -> CoordF {
        let min_layer_height = min_layer_height_from_nozzle(print_config, idx_nozzle);
        let max_layer_height = super::cfg_floats_get_at(print_config, "max_layer_height", idx_nozzle - 1);
        let nozzle_dmr = super::cfg_floats_get_at(print_config, "nozzle_diameter", idx_nozzle - 1);
        min_layer_height.max(if max_layer_height == 0. { 0.75 * nozzle_dmr } else { max_layer_height })
    }
}

impl SlicingParams {
    /// Slicing.cpp `SlicingParameters SlicingParameters::create_from_config(...)` of the engine.
    pub fn create_from_config(
        print_config: &SlicingConfig,
        object_config: &SlicingConfig,
        object_height: CoordF,
        object_extruders: &[u32],
        layer_grid_subdivision: i32,
        layer_grid_multiplier: i32,
        single_diameter_layering_nozzle: f64,
        object_shrinkage_compensation: &crate::geometry::geometry::Vec3d,
    ) -> SlicingParams {
        crate::engine::engine().slicing_parameters_create_from_config(
            print_config,
            object_config,
            object_height,
            object_extruders,
            layer_grid_subdivision,
            layer_grid_multiplier,
            single_diameter_layering_nozzle,
            object_shrinkage_compensation,
        )
    }

    /// [`Self::create_from_config`] with the two arguments Bambu Studio 02.09.02 adds (Slicing.hpp 46-48): the
    /// filament of an automatic raft and the nozzle diameter of the presets.
    pub fn create_from_config_with_raft(
        print_config: &SlicingConfig,
        object_config: &SlicingConfig,
        object_height: CoordF,
        object_extruders: &[u32],
        layer_grid_subdivision: i32,
        layer_grid_multiplier: i32,
        single_diameter_layering_nozzle: f64,
        object_shrinkage_compensation: &crate::geometry::geometry::Vec3d,
        raft_filament_id: i32,
        preset_nozzle_diameter: f64,
    ) -> SlicingParams {
        crate::engine::engine().slicing_parameters_create_from_config_with_raft(
            print_config,
            object_config,
            object_height,
            object_extruders,
            layer_grid_subdivision,
            layer_grid_multiplier,
            single_diameter_layering_nozzle,
            object_shrinkage_compensation,
            raft_filament_id,
            preset_nozzle_diameter,
        )
    }

    /// Slicing.cpp:63-209 `SlicingParameters SlicingParameters::create_from_config(const PrintConfig &print_config,
    /// const PrintObjectConfig &object_config, coordf_t object_height, const std::vector<unsigned int> &object_extruders,
    /// int layer_grid_subdivision, int layer_grid_multiplier, double single_diameter_layering_nozzle)`.
    /// Slicing.cpp 63-73 of 7aff212 adds `int raft_filament_id, double preset_nozzle_diameter`.
    pub fn create_from_config_bambu(
        print_config: &SlicingConfig,
        object_config: &SlicingConfig,
        object_height: CoordF,
        object_extruders: &[u32],
        layer_grid_subdivision: i32,
        layer_grid_multiplier: i32,
        single_diameter_layering_nozzle: f64,
        raft_filament_id: i32,
        preset_nozzle_diameter: f64,
    ) -> SlicingParams {
        use crate::adaptive_layer_merge::adaptive_layer_height_range;
        use crate::gcode::wipe_tower::cfg_float;
        use crate::print::faithful::nozzle_diameter_for_filament;

        let mut params = SlicingParams::zero_initialized();
        params.layer_grid_subdivision = 1.max(layer_grid_subdivision);
        params.layer_grid_multiplier = 1.max(layer_grid_multiplier);
        params.single_diameter_layering = single_diameter_layering_nozzle > EPSILON;
        let authored_initial_layer_height = if cfg_float(print_config, "initial_layer_print_height") <= 0. {
            cfg_float(object_config, "layer_height")
        } else {
            cfg_float(print_config, "initial_layer_print_height")
        };
        // The initial layer is scaled exactly like the regular layers.
        let initial_layer_print_height = params.to_base_layer_height(authored_initial_layer_height);
        // If object_config.support_filament == 0 resp. object_config.support_interface_filament == 0,
        // nozzle_diameter_for_filament returns the 0th nozzle diameter.
        let support_material_extruder_dmr: CoordF = if params.single_diameter_layering {
            single_diameter_layering_nozzle
        } else {
            nozzle_diameter_for_filament(print_config, cfg_int_value(object_config, "support_filament") as u32) as CoordF
        };
        let support_material_interface_extruder_dmr: CoordF = if params.single_diameter_layering {
            single_diameter_layering_nozzle
        } else {
            nozzle_diameter_for_filament(print_config, cfg_int_value(object_config, "support_interface_filament") as u32) as CoordF
        };
        let soluble_interface = cfg_float(object_config, "support_top_z_distance") == 0.;

        // BBS multi-diameter: the preset's layer height is divided out to the grid.
        params.layer_height = params.to_base_layer_height(cfg_float(object_config, "layer_height"));
        params.first_print_layer_height = initial_layer_print_height;
        params.first_object_layer_height = initial_layer_print_height;
        params.object_print_z_min = 0.;
        params.object_print_z_max = object_height;
        params.base_raft_layers = cfg_int_value(object_config, "raft_layers") as usize;
        params.soluble_interface = soluble_interface;

        // Miniumum/maximum of the minimum layer height over all extruders.
        params.min_layer_height = MIN_LAYER_HEIGHT;
        params.max_layer_height = f64::MAX;
        if object_config.opt_bool("enable_support") || params.base_raft_layers > 0 || cfg_int_value(object_config, "enforce_support_layers") > 0 {
            // Has some form of support. Add the support layers to the minimum / maximum layer height limits.
            if params.single_diameter_layering {
                let range = adaptive_layer_height_range(single_diameter_layering_nozzle);
                params.min_layer_height = range.min_height;
                params.max_layer_height = range.max_height;
            } else {
                let support_filament = cfg_int_value(object_config, "support_filament");
                let support_interface_filament = cfg_int_value(object_config, "support_interface_filament");
                params.min_layer_height = params
                    .to_layer_height_limit(min_layer_height_from_nozzle(print_config, support_filament))
                    .max(params.to_layer_height_limit(min_layer_height_from_nozzle(print_config, support_interface_filament)));
                params.max_layer_height = params
                    .to_layer_height_limit(max_layer_height_from_nozzle(print_config, support_filament))
                    .min(params.to_layer_height_limit(max_layer_height_from_nozzle(print_config, support_interface_filament)));
            }
            params.max_suport_layer_height = params.max_layer_height;
        }
        if params.single_diameter_layering {
            let range = adaptive_layer_height_range(single_diameter_layering_nozzle);
            params.min_layer_height = params.min_layer_height.max(range.min_height);
            params.max_layer_height = params.max_layer_height.min(range.max_height);
        } else if object_extruders.is_empty() {
            params.min_layer_height = params.min_layer_height.max(params.to_layer_height_limit(min_layer_height_from_nozzle(print_config, 0)));
            params.max_layer_height = params.max_layer_height.min(params.to_layer_height_limit(max_layer_height_from_nozzle(print_config, 0)));
        } else {
            for &extruder_id in object_extruders {
                params.min_layer_height =
                    params.min_layer_height.max(params.to_layer_height_limit(min_layer_height_from_nozzle(print_config, extruder_id as i32)));
                params.max_layer_height =
                    params.max_layer_height.min(params.to_layer_height_limit(max_layer_height_from_nozzle(print_config, extruder_id as i32)));
            }
        }
        params.min_layer_height = params.min_layer_height.min(params.layer_height);
        params.max_layer_height = params.max_layer_height.max(params.layer_height);

        params.gap_raft_object = if soluble_interface { 0. } else { cfg_float(object_config, "raft_contact_distance") };
        //BBS
        params.gap_object_support = cfg_float(object_config, "support_bottom_z_distance");
        params.gap_support_object = cfg_float(object_config, "support_top_z_distance");
        // Slicing.cpp:159-161 (pin 7aff212): a bottom distance of 0 means no gap. Negative values still fall back
        // to the top distance. The pin before fell back for 0 too.
        if if crate::pin_7aff212!("SLICING") { params.gap_object_support < 0. } else { params.gap_object_support <= 0. } {
            params.gap_object_support = params.gap_support_object;
        }

        if !print_config.opt_bool("independent_support_layer_height") {
            // Snap to the grid the layers are actually on.
            params.gap_raft_object = (params.gap_raft_object / params.layer_height + EPSILON).round() * params.layer_height;
            params.gap_object_support = (params.gap_object_support / params.layer_height + EPSILON).round() * params.layer_height;
            params.gap_support_object = (params.gap_support_object / params.layer_height + EPSILON).round() * params.layer_height;
        }

        if params.base_raft_layers > 0 {
            params.interface_raft_layers = (params.base_raft_layers + 1) / 2;
            params.base_raft_layers -= params.interface_raft_layers;
            // Use as large as possible layer height for the intermediate raft layers.
            params.base_raft_layer_height = params.layer_height.max(0.75 * support_material_extruder_dmr);
            params.interface_raft_layer_height = params.layer_height.max(0.75 * support_material_interface_extruder_dmr);
            params.first_object_layer_bridging = false;
            params.contact_raft_layer_height = params.layer_height.max(0.75 * support_material_interface_extruder_dmr);
            params.first_object_layer_height = params.layer_height;
        }
        // Slicing.cpp 181 (7aff212)
        params.raft_first_layer_height = initial_layer_print_height;

        // Slicing.cpp 183-209 (7aff212): the automatic raft of a multi-diameter print. Its layers take their heights
        // from the nozzle that was picked, the height worked out above from the finest nozzle being too thin for a
        // wide one; the first layer is the first layer height that was set, scaled by the ratio of the nozzles, as
        // the first layer of a tree support with a support filament of its own is.
        if params.raft_layers() > 0 && raft_filament_id > 0 && crate::pin_7aff212!("SLICING") {
            let raft_nozzle = nozzle_diameter_for_filament(print_config, raft_filament_id as u32) as f64;
            // An interface filament that was set prints the raft's interface layers, which still hold a body of the
            // raft filament: both nozzles must be able to print their height.
            let interface_filament = if cfg_int_value(object_config, "support_interface_filament") > 0 {
                cfg_int_value(object_config, "support_interface_filament")
            } else {
                raft_filament_id
            };
            let interface_nozzle = nozzle_diameter_for_filament(print_config, interface_filament as u32) as f64;
            let range = adaptive_layer_height_range(raft_nozzle);
            let interface_range = adaptive_layer_height_range(interface_nozzle);
            let interface_min = range.min_height.max(interface_range.min_height);
            let interface_max = range.max_height.min(interface_range.max_height);
            // No automatic choice for a raft of one layer, which is all interface, and for two nozzles without a
            // layer height in common.
            if raft_nozzle > EPSILON
                && interface_nozzle > EPSILON
                && interface_min <= interface_max + EPSILON
                && !(interface_filament != raft_filament_id && params.raft_layers() == 1)
            {
                let first = if preset_nozzle_diameter > EPSILON {
                    authored_initial_layer_height * raft_nozzle / preset_nozzle_diameter
                } else {
                    authored_initial_layer_height
                };
                params.raft_filament_id = raft_filament_id;
                params.raft_nozzle_diameter = raft_nozzle;
                params.raft_interface_filament_id = interface_filament;
                params.raft_interface_nozzle_diameter = interface_nozzle;
                // `std::clamp(v, lo, hi)`: `v < lo ? lo : hi < v ? hi : v`, also where `hi` is below `lo` by less than
                // EPSILON (f64::clamp panics there).
                let std_clamp = |v: f64, lo: f64, hi: f64| if v < lo { lo } else if hi < v { hi } else { v };
                params.raft_first_layer_height = std_clamp(first, range.min_height, range.max_height);
                params.base_raft_layer_height = std_clamp(0.75 * raft_nozzle, range.min_height, range.max_height);
                params.interface_raft_layer_height = std_clamp(0.75 * interface_nozzle, interface_min, interface_max);
                params.contact_raft_layer_height = params.interface_raft_layer_height;
            }
        }

        if params.has_raft() {
            // Raise first object layer Z by the thickness of the raft itself plus the extra distance required by the support material logic.
            // Slicing.cpp 222-230 (7aff212): `params.raft_first_layer_height` where the pin before had
            // `initial_layer_print_height`, which it equals without an automatic raft.
            let initial_layer_print_height = params.raft_first_layer_height;
            if params.raft_layers() == 1 {
                // There is only the contact layer.
                params.contact_raft_layer_height = initial_layer_print_height;
                params.interface_raft_layer_height = initial_layer_print_height;
                params.base_raft_layer_height = initial_layer_print_height;
                params.raft_contact_top_z = initial_layer_print_height;
            } else {
                debug_assert!(params.base_raft_layers > 0);
                debug_assert!(params.interface_raft_layers > 0);
                // Number of the base raft layers is decreased by the first layer.
                params.raft_base_top_z =
                    ((params.base_raft_layers - 1) as CoordF).mul_add(params.base_raft_layer_height, initial_layer_print_height);
                // Number of the interface raft layers is decreased by the contact layer.
                params.raft_interface_top_z =
                    ((params.interface_raft_layers - 1) as CoordF).mul_add(params.interface_raft_layer_height, params.raft_base_top_z);
                params.raft_contact_top_z = params.raft_interface_top_z + params.contact_raft_layer_height;
            }
            let print_z = params.raft_contact_top_z + params.gap_raft_object;
            params.object_print_z_min = print_z;
            params.object_print_z_max += print_z;
        }

        params.valid = true;
        params
    }
}

/// Slicing.cpp:211-231 `bool custom_layer_heights_within_limits(const SlicingParameters &slicing_params,
/// const std::vector<coordf_t> &layer_height_profile, const t_layer_config_ranges &layer_config_ranges)`
pub fn custom_layer_heights_within_limits(
    slicing_params: &SlicingParams,
    layer_height_profile: &[CoordF],
    layer_config_ranges: &crate::model::TLayerConfigRanges,
) -> bool {
    let within_limits = |authored_height: CoordF| {
        let height = slicing_params.to_base_layer_height(authored_height);
        height >= slicing_params.min_layer_height - EPSILON && height <= slicing_params.max_layer_height + EPSILON
    };
    // A profile overrides the heights of the ranges, which are laid only without one.
    if !layer_height_profile.is_empty() {
        let mut i = 1;
        while i < layer_height_profile.len() {
            if !within_limits(layer_height_profile[i]) {
                return false;
            }
            i += 2;
        }
        return true;
    }
    layer_config_ranges.iter().all(|range| within_limits(range.1.option("layer_height").and_then(|o| o.get_float().ok()).unwrap_or(0.)))
}

/// Slicing.cpp `std::vector<coordf_t> layer_height_profile_from_ranges(...)` of the engine.
pub fn layer_height_profile_from_ranges(slicing_params: &SlicingParams, layer_config_ranges: &crate::model::TLayerConfigRanges) -> Vec<CoordF> {
    crate::engine::engine().layer_height_profile_from_ranges(slicing_params, layer_config_ranges)
}

/// Slicing.cpp:233-309 `std::vector<coordf_t> layer_height_profile_from_ranges(const SlicingParameters& slicing_params,
/// const t_layer_config_ranges& layer_config_ranges)`: converts layer_config_ranges to a layer
/// height profile. Both are referenced to z=0.
pub fn layer_height_profile_from_ranges_bambu(
    slicing_params: &SlicingParams,
    layer_config_ranges: &crate::model::TLayerConfigRanges,
) -> Vec<CoordF> {
    // 1) If there are any height ranges, trim one by the other to make them non-overlapping. Insert the 1st layer if fixed.
    let mut ranges_non_overlapping: Vec<((CoordF, CoordF), CoordF)> = Vec::with_capacity(layer_config_ranges.len() * 4);
    if slicing_params.first_object_layer_height_fixed() {
        ranges_non_overlapping.push(((0., slicing_params.first_object_layer_height), slicing_params.first_object_layer_height));
    }
    // The height ranges are sorted lexicographically by low / high layer boundaries.
    for (range, config) in layer_config_ranges.iter() {
        let mut lo = range.0 .0;
        let hi = range.1 .0.min(slicing_params.object_print_z_height());
        let height = slicing_params.to_base_layer_height(config.option("layer_height").and_then(|o| o.get_float().ok()).unwrap_or(0.));
        if let Some(last) = ranges_non_overlapping.last() {
            // Trim current low with the last high.
            lo = lo.max(last.0 .1);
        }
        if lo + EPSILON < hi {
            // Ignore too narrow ranges.
            ranges_non_overlapping.push(((lo, hi), height));
        }
    }

    // 2) Convert the trimmed ranges to a height profile, fill in the undefined intervals between z=0 and
    // z=slicing_params.object_print_z_max() with slicing_params.layer_height
    let mut layer_height_profile: Vec<CoordF> = Vec::new();
    let last_z = |layer_height_profile: &Vec<CoordF>| -> CoordF {
        if layer_height_profile.is_empty() { 0. } else { layer_height_profile[layer_height_profile.len() - 2] }
    };
    let lh_append = |layer_height_profile: &mut Vec<CoordF>, z: CoordF, layer_height: CoordF| {
        if !layer_height_profile.is_empty() {
            let n = layer_height_profile.len();
            let last_z_matches = is_approx(layer_height_profile[n - 2], z);
            let last_h_matches = is_approx(layer_height_profile[n - 1], layer_height);
            if last_h_matches {
                if last_z_matches {
                    // Drop a duplicate.
                    return;
                }
                if n >= 4 && is_approx(layer_height_profile[n - 3], layer_height) {
                    // Third repetition of the same layer_height. Update z of the last entry.
                    layer_height_profile[n - 2] = z;
                    return;
                }
            }
        }
        layer_height_profile.push(z);
        layer_height_profile.push(layer_height);
    };

    for non_overlapping_range in &ranges_non_overlapping {
        let lo = non_overlapping_range.0 .0;
        let hi = non_overlapping_range.0 .1;
        let height = non_overlapping_range.1;
        let z = last_z(&layer_height_profile);
        if lo > z + EPSILON {
            // Insert a step of normal layer height.
            lh_append(&mut layer_height_profile, z, slicing_params.layer_height);
            lh_append(&mut layer_height_profile, lo, slicing_params.layer_height);
        }
        // Insert a step of the overriden layer height.
        lh_append(&mut layer_height_profile, lo, height);
        lh_append(&mut layer_height_profile, hi, height);
    }

    let z = last_z(&layer_height_profile);
    if z < slicing_params.object_print_z_height() {
        // Insert a step of normal layer height up to the object top.
        lh_append(&mut layer_height_profile, z, slicing_params.layer_height);
        lh_append(&mut layer_height_profile, slicing_params.object_print_z_height(), slicing_params.layer_height);
    }

    layer_height_profile
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_slicing_params_default() {
        let params = SlicingParams::default();
        assert!((params.layer_height - 0.2).abs() < 1e-6);
        assert!((params.first_print_layer_height - 0.2).abs() < 1e-6);
    }

    #[test]
    fn test_slicing_params_fields() {
        let mut params = SlicingParams::default();
        params.layer_height = 0.15;
        params.first_print_layer_height = 0.25;

        assert!((params.layer_height - 0.15).abs() < 1e-6);
        assert!((params.first_print_layer_height - 0.25).abs() < 1e-6);
    }

    #[test]
    fn test_slicing_params_raft() {
        let mut params = SlicingParams::default();
        assert!(!params.has_raft());
        assert_eq!(params.raft_layers(), 0);

        params.base_raft_layers = 2;
        params.interface_raft_layers = 1;
        assert!(params.has_raft());
        assert_eq!(params.raft_layers(), 3);
    }

    #[test]
    fn test_equal_layering() {
        let mut params1 = SlicingParams::default();
        params1.valid = true;
        let mut params2 = SlicingParams::default();
        params2.valid = true;
        assert!(equal_layering(&params1, &params2));

        let mut params3 = SlicingParams::default();
        params3.valid = true;
        params3.layer_height = 0.15;
        assert!(!equal_layering(&params1, &params3));
    }

    #[test]
    fn test_slicing_mode() {
        assert_eq!(SlicingMode::default(), SlicingMode::Regular);
    }
}
