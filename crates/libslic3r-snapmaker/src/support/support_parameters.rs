//! Support/SupportParameters.hpp.

use crate::config_access::ConfigAccess;
use crate::flow::{support_material_1st_layer_flow, support_material_flow, support_material_interface_flow};
use crate::infill_pattern::InfillPattern as OwnInfillPattern;
use crate::print::is_tree;
use crate::print_region;
use libslic3r::flow::{Flow, FlowResult, FlowRole};
use libslic3r::libslic3r::scaling_factor;
use libslic3r::print::faithful as pf;
use libslic3r::print_config::enums::{SupportMaterialInterfacePattern, SupportMaterialPattern, SupportMaterialStyle};
use libslic3r::print_config::InfillPattern;
use libslic3r::support::support_parameters::SupportParameters as SharedSupportParameters;
use std::f64::consts::PI;
use std::ops::{Deref, DerefMut};

/// SupportParameters.hpp:8-310 `struct SupportParameters`: the members Snapmaker Orca shares with Bambu Studio, which the
/// shared support code reads, and its own.
#[derive(Debug, Clone)]
pub struct SupportParameters {
    pub shared: SharedSupportParameters,
    pub ironing: bool,
    /// Flow at the interface ironing.
    pub ironing_flow: Flow,
    pub ironing_pattern: InfillPattern,
    pub ironing_spacing: f32,
}

impl Deref for SupportParameters {
    type Target = SharedSupportParameters;
    fn deref(&self) -> &SharedSupportParameters {
        &self.shared
    }
}

impl DerefMut for SupportParameters {
    fn deref_mut(&mut self) -> &mut SharedSupportParameters {
        &mut self.shared
    }
}

impl SupportParameters {
    /// SupportParameters.hpp:11-223 `SupportParameters(const PrintObject& object)`; `object.print()` is `print`.
    pub fn new(object: &pf::PrintObject, print: &pf::Print) -> FlowResult<Self> {
        let print_config = print.config();
        let object_config = object.config();
        let slicing_params = object.slicing_parameters();
        let mut this = SharedSupportParameters::default();

        let support_filament = object_config.int("support_filament");
        let support_interface_filament = object_config.int("support_interface_filament");
        let support_interface_top_layers = object_config.int("support_interface_top_layers");
        let support_interface_bottom_layers = object_config.int("support_interface_bottom_layers");
        let tree = is_tree(object_config.int("support_type"));
        let filament_soluble = |filament: i32| print_config.bool_at("filament_soluble", (filament - 1) as usize);

        this.soluble_interface = slicing_params.soluble_interface;
        this.soluble_interface_non_soluble_base =
            // Zero z-gap between the overhangs and the support interface.
            slicing_params.soluble_interface &&
            // Interface extruder soluble.
            support_interface_filament > 0 && filament_soluble(support_interface_filament) &&
            // Base extruder: Either "print with active extruder" not soluble.
            (support_filament == 0 || !filament_soluble(support_filament));

        {
            this.num_top_interface_layers = support_interface_top_layers.max(0) as usize;
            this.num_bottom_interface_layers =
                if support_interface_bottom_layers < 0 { this.num_top_interface_layers } else { support_interface_bottom_layers as usize };
            this.has_top_contacts = this.num_top_interface_layers > 0;
            this.has_bottom_contacts = this.num_bottom_interface_layers > 0;
            // BBS: if support interface and support base do not use the same filament, add a base layer to improve their adhesion
            // Note: support materials (such as Supp.W) can't be used as support base now, so support interface and base are still using different filaments even if
            // support_filament==0
            let differnt_support_interface_filament = support_interface_filament != 0 && support_interface_filament != support_filament;
            if tree {
                if this.soluble_interface_non_soluble_base {
                    // Try to support soluble dense interfaces with non-soluble dense interfaces.
                    this.num_top_base_interface_layers = (this.num_top_interface_layers as i32 / 2).min(2) as usize;
                    this.num_bottom_base_interface_layers = (this.num_bottom_interface_layers as i32 / 2).min(2) as usize;
                } else {
                    this.num_top_base_interface_layers = differnt_support_interface_filament as usize;
                    this.num_bottom_base_interface_layers = differnt_support_interface_filament as usize;
                }
            } else if this.soluble_interface_non_soluble_base {
                // Try to support soluble dense interfaces with non-soluble dense interfaces.
                this.num_top_base_interface_layers = if this.num_top_interface_layers > 0 { 2 } else { 0 };
                this.num_bottom_base_interface_layers = (this.num_bottom_interface_layers as i32 / 2).min(2) as usize;
            } else {
                this.num_top_base_interface_layers = if this.num_top_interface_layers > 0 {
                    if differnt_support_interface_filament { 2 } else { 1 }
                } else {
                    0
                };
                this.num_bottom_base_interface_layers = differnt_support_interface_filament as usize;
            }
        }
        this.first_layer_flow = support_material_1st_layer_flow(object, print, slicing_params.first_print_layer_height as f32)?;
        this.support_material_flow = support_material_flow(object, print, slicing_params.layer_height as f32)?;
        this.support_material_interface_flow = support_material_interface_flow(object, print, slicing_params.layer_height as f32)?;
        this.raft_interface_flow = this.support_material_interface_flow;

        let ironing = object_config.boolean("support_ironing");
        let interface_flow = this.support_material_interface_flow;
        let ironing_flow = interface_flow.with_height((interface_flow.height() * 0.01 * object_config.float("support_ironing_flow")) as f32 as f64)?;
        let ironing_spacing = object_config.float("support_ironing_spacing") as f32;
        let ironing_pattern = shared_infill_pattern(OwnInfillPattern::from_int(object_config.int("support_ironing_pattern")));

        // Calculate a minimum support layer height as a minimum over all extruders, but not smaller than 10um.
        // `scaled<coord_t>(0.01)`
        this.support_layer_height_min = (0.01 / scaling_factor()) as i64 as f64;
        for lh in print_config.floats("min_layer_height") {
            this.support_layer_height_min = this.support_layer_height_min.min(lh.max(0.01));
        }
        for layer in object.layers() {
            this.support_layer_height_min = this.support_layer_height_min.min(layer.height.max(0.01));
        }

        if support_interface_top_layers == 0 {
            // No interface layers allowed, print everything with the base support pattern.
            this.support_material_interface_flow = this.support_material_flow;
        }

        // Evaluate the XY gap between the object outer perimeters and the support structures.
        // `external_perimeter_width` is computed by the C++ and never read; the flow it reads may still refuse the width.
        let mut bridge_flow_ratio = 0.;
        for region_id in 0..object.num_printing_regions() {
            let region = object.printing_region(region_id);
            let region = region.borrow();
            print_region::flow_of(print_config, object_config, region.config(), FlowRole::ExternalPerimeter, slicing_params.layer_height, false)
                .map_err(libslic3r::flow::FlowError::InvalidArgument)?;
            bridge_flow_ratio += region.config().float("bridge_flow");
        }
        this.gap_xy = object_config.float("support_object_xy_distance");
        this.gap_xy_first_layer = object_config.float("support_object_first_layer_gap");
        bridge_flow_ratio /= object.num_printing_regions() as f64;

        this.support_material_bottom_interface_flow = if slicing_params.soluble_interface || !object_config.boolean("thick_bridges") {
            this.support_material_interface_flow.with_flow_ratio(bridge_flow_ratio)?
        } else {
            let nozzle_diameter = this.support_material_interface_flow.nozzle_diameter();
            Flow::bridging_flow((bridge_flow_ratio * nozzle_diameter) as f32 as f64, nozzle_diameter)
        };

        this.can_merge_support_regions = support_filament == support_interface_filament;
        if !this.can_merge_support_regions && (support_filament == 0 || support_interface_filament == 0) {
            // One of the support extruders is of "don't care" type.
            let object_extruders = crate::print_object::object_extruders(object, print);
            if object_extruders.len() == 1 && object_extruders[0] == support_filament.max(support_interface_filament) as u32 {
                // Object is printed with the same extruder as the support.
                this.can_merge_support_regions = true;
            }
        }

        // `Geometry::deg2rad(float)`: `T(PI) * angle / T(180.0)`
        let deg2rad = |angle: f32| std::f32::consts::PI * angle / 180.0f32;
        let support_angle = object_config.float("support_angle");
        this.base_angle = deg2rad(support_angle as f32);
        this.interface_angle = deg2rad((support_angle + 90.) as f32);
        // Orca: Force solid support interface when using support ironing
        let support_interface_spacing = if ironing { 0. } else { object_config.float("support_interface_spacing") };
        this.interface_spacing = support_interface_spacing + this.support_material_interface_flow.spacing();
        this.interface_density = (this.support_material_interface_flow.spacing() / this.interface_spacing).min(1.);
        // Orca: Force solid support interface when using support ironing
        let raft_interface_spacing = support_interface_spacing + this.raft_interface_flow.spacing();
        this.raft_interface_density = (this.raft_interface_flow.spacing() / raft_interface_spacing).min(1.);
        this.support_spacing = object_config.float("support_base_pattern_spacing") + this.support_material_flow.spacing();
        this.support_density = (this.support_material_flow.spacing() / this.support_spacing).min(1.);
        if support_interface_top_layers == 0 {
            // No interface layers allowed, print everything with the base support pattern.
            this.interface_spacing = this.support_spacing;
            this.interface_density = this.support_density;
        }

        let support_pattern = object_config.int("support_base_pattern");
        this.support_base_pattern = support_pattern;
        this.with_sheath = object_config.int("tree_support_wall_count") > 0;
        this.base_fill_pattern = if support_pattern == SupportMaterialPattern::SmpHoneycomb as i32 {
            InfillPattern::Honeycomb
        } else if this.support_density > 0.95 || this.with_sheath {
            InfillPattern::Rectilinear
        } else {
            InfillPattern::SupportBase
        };
        this.interface_fill_pattern = if this.interface_density > 0.95 { InfillPattern::Rectilinear } else { InfillPattern::SupportBase };
        this.raft_interface_fill_pattern = if this.raft_interface_density > 0.95 { InfillPattern::Rectilinear } else { InfillPattern::SupportBase };
        let support_interface_pattern = object_config.int("support_interface_pattern");
        this.contact_fill_pattern = if support_interface_pattern == SupportMaterialInterfacePattern::SmipGrid as i32 {
            InfillPattern::Grid
        } else if support_interface_pattern == SupportMaterialInterfacePattern::SmipRectilinearInterlaced as i32 {
            InfillPattern::Rectilinear
        } else {
            let interface_filament_soluble = support_interface_filament > 0 && filament_soluble(support_interface_filament);
            if (support_interface_pattern == SupportMaterialInterfacePattern::SmipAuto as i32 && interface_filament_soluble)
                || support_interface_pattern == SupportMaterialInterfacePattern::SmipConcentric as i32
            {
                InfillPattern::Concentric
            } else if this.interface_density > 0.95 {
                InfillPattern::Rectilinear
            } else {
                InfillPattern::SupportBase
            }
        };

        this.raft_angle_1st_layer = 0.;
        this.raft_angle_base = 0.;
        this.raft_angle_interface = 0.;
        if slicing_params.base_raft_layers > 1 {
            debug_assert!(slicing_params.raft_layers() >= 4);
            // There are all raft layer types (1st layer, base, interface & contact layers) available.
            this.raft_angle_1st_layer = this.interface_angle;
            this.raft_angle_base = this.base_angle;
            this.raft_angle_interface = this.interface_angle;
            if (slicing_params.interface_raft_layers & 1) == 0 {
                // Allign the 1st raft interface layer so that the object 1st layer is hatched perpendicularly to the raft contact interface.
                this.raft_angle_interface += (0.5 * PI) as f32;
            }
        } else if slicing_params.base_raft_layers == 1 || slicing_params.interface_raft_layers > 1 {
            debug_assert!(slicing_params.raft_layers() == 2 || slicing_params.raft_layers() == 3);
            // 1st layer, interface & contact layers available.
            this.raft_angle_1st_layer = this.base_angle;
            this.raft_angle_interface = (this.interface_angle as f64 + 0.5 * PI) as f32;
        } else if slicing_params.interface_raft_layers == 1 {
            // Only the contact raft layer is non-empty, which will be printed as the 1st layer.
            debug_assert!(slicing_params.base_raft_layers == 0);
            debug_assert!(slicing_params.raft_layers() == 1);
            this.raft_angle_1st_layer = (0.5 * PI) as f32;
            this.raft_angle_interface = this.raft_angle_1st_layer;
        } else {
            // No raft.
            debug_assert!(slicing_params.base_raft_layers == 0);
            debug_assert!(slicing_params.raft_layers() == 0);
        }

        let nozzle_diameter = print_config.float_at("nozzle_diameter", (support_interface_filament as i64 - 1) as usize);
        let extrusion_width = object_config.float_or_percent("line_width").get_abs_value(nozzle_diameter);
        this.support_extrusion_width = object_config.float_or_percent("support_line_width").get_abs_value(nozzle_diameter);
        this.support_extrusion_width = if this.support_extrusion_width > 0. { this.support_extrusion_width } else { extrusion_width };

        this.independent_layer_height = print_config.boolean("independent_support_layer_height");

        // force double walls everywhere if wall count is larger than 1
        let tree_support_wall_count = object_config.int("tree_support_wall_count");
        this.tree_branch_diameter_double_wall_area_scaled = if tree_support_wall_count > 1 {
            0.1
        } else if tree_support_wall_count == 0 {
            let scaled_5 = 5.0 / scaling_factor();
            0.25 * (scaled_5 * scaled_5) * PI
        } else {
            f64::MAX
        };

        const DEFAULT: i32 = SupportMaterialStyle::SmsDefault as i32;
        const GRID: i32 = SupportMaterialStyle::SmsGrid as i32;
        const SNUG: i32 = SupportMaterialStyle::SmsSnug as i32;
        const TREE_SLIM: i32 = SupportMaterialStyle::SmsTreeSlim as i32;
        const TREE_STRONG: i32 = SupportMaterialStyle::SmsTreeStrong as i32;
        const TREE_HYBRID: i32 = SupportMaterialStyle::SmsTreeHybrid as i32;
        const TREE_ORGANIC: i32 = SupportMaterialStyle::SmsTreeOrganic as i32;
        let mut support_style = object_config.int("support_style");
        if support_style != DEFAULT {
            if (support_style == SNUG || support_style == GRID) && tree {
                support_style = DEFAULT;
            }
            if (support_style == TREE_SLIM || support_style == TREE_STRONG || support_style == TREE_HYBRID || support_style == TREE_ORGANIC) && !tree {
                support_style = DEFAULT;
            }
        }
        if support_style == DEFAULT {
            support_style = if tree {
                // Align with Bambu Studio:
                // Organic for normal cases, Hybrid for variable layer height or soluble interface
                if object.model_object(print).has_custom_layering() || this.soluble_interface { TREE_HYBRID } else { TREE_ORGANIC }
            } else {
                GRID
            };
        }
        this.support_style = support_style;

        this.support_expansion = 0.;
        this.thresh_big_overhang = 10. / scaling_factor();

        Ok(SupportParameters { shared: this, ironing, ironing_flow, ironing_pattern, ironing_spacing })
    }

    /// SupportParameters.hpp:248. Bambu Studio subtracts the two `size_t` without the lower bound of zero.
    pub fn num_bottom_interface_layers_only(&self) -> usize {
        (self.num_bottom_interface_layers as i32 - self.num_bottom_base_interface_layers as i32).max(0) as usize
    }
}

/// The shared crate's name of an ironing pattern; `support_ironing_pattern` offers these two (PrintConfig.cpp:6014-6024).
fn shared_infill_pattern(pattern: OwnInfillPattern) -> InfillPattern {
    match pattern {
        OwnInfillPattern::Rectilinear => InfillPattern::Rectilinear,
        OwnInfillPattern::Concentric => InfillPattern::Concentric,
        pattern => panic!("support_ironing_pattern: {pattern:?} is no ironing pattern"),
    }
}
