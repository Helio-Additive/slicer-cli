//! TreeSupport.cpp:1532-1912 of OrcaSlicer: the paths of the areas draw_circles() left.

use super::{belt_floor, offset_ex, offset_ex_of, scale_};
use crate::brim::brim_flow;
use crate::flow::support_material_interface_flow;
use crate::infill_pattern::InfillPattern as OwnInfillPattern;
use crate::print_config::enums::SupportMaterialInterfacePattern;
use crate::print_config::{is_bbl_printer, nozzle_diameter_for_filament};
use crate::support::support_common::{fill_expolygons_with_sheath_generate_paths, generate_support_ironing, own_infill_pattern, tree_supports_generate_paths, SupportFiller};
use crate::support::support_parameters::SupportParameters;
use libslic3r::clipper::JoinType;
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionRole};
use libslic3r::flow::{Flow, FlowResult, FlowRole};
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print::faithful as pf;
use libslic3r::print_config::enums::SupportMaterialPattern;
use libslic3r::print_config::InfillPattern;
use libslic3r::shortest_path::{chain_and_reorder_extrusion_entities, chain_polylines};
use libslic3r::support::support_common::{cu, ExtrusionEntitiesPtr, SupportFill};
use libslic3r::support::tree_support::{
    cx, default_fill_params, extrusion_entities_append_loops, extrusion_entities_append_paths, f64_key, fill_expolygons_generate_paths, make_perimeter_and_inner_brim, point_from_f64,
    to_polygons, TreeSupport,
};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::support::tree_support::make_perimeter_and_infill;
use pf::{SupportLayer, SupportLayerAreaGroup, SupportLayerAreaType};
use std::f64::consts::FRAC_PI_2;

fn offset_ex_square(expolygons: &[ExPolygon], delta: f64) -> ExPolygons {
    cx::offset_ex(expolygons, delta as f32, JoinType::jtSquare, cx::DEFAULT_MITER_LIMIT)
}

fn offset_ex_square_of(expolygon: &ExPolygon, delta: f64) -> ExPolygons {
    cx::offset_ex_expolygon(expolygon, delta as f32, JoinType::jtSquare, cx::DEFAULT_MITER_LIMIT)
}

/// `Fill::new_from_type(pattern)` with its bounding box
fn new_filler(pattern: OwnInfillPattern, bbox: &BoundingBox) -> SupportFiller {
    let mut filler = SupportFiller::new(pattern);
    filler.fill_mut().bounding_box = *bbox;
    filler
}

/// `Fill::new_from_type(ipRectilinear)` with the angle and the spacing of a raft layer
fn raft_filler(angle: f32, flow: &Flow) -> SupportFiller {
    let mut filler = SupportFiller::new(OwnInfillPattern::Rectilinear);
    filler.fill_mut().angle = angle;
    filler.fill_mut().spacing = flow.spacing();
    filler
}

/// `FillParams` of a density, which is a float, with `dont_adjust`
fn params_of(density: f64) -> libslic3r::fill::FillParams {
    let mut fill_params = default_fill_params();
    fill_params.density = density as f32 as f64;
    fill_params.dont_adjust = true;
    fill_params
}

/// What generate_toolpaths() computes once for every layer.
struct Toolpaths<'a> {
    this: &'a TreeSupport<'a>,
    support_params: &'a SupportParameters,
    /// The lowest support layer of a belt printer rests on the moving, tilted belt, so it is not printed as one on a flat bed.
    belt_floor_active: bool,
    bbox_object: BoundingBox,
    support_extrusion_width: f64,
    nozzle_diameter: f64,
    wall_count: usize,
    interface_density: f64,
    bottom_interface_density: f64,
}

impl Toolpaths<'_> {
    fn support_flow(&self, layer: &SupportLayer) -> FlowResult<Flow> {
        Flow::new(self.support_extrusion_width, layer.layer.height, self.nozzle_diameter)
    }

    /// TreeSupport.cpp:1532-1665 the raft: its base, its interfaces and the layers between it and the object.
    fn raft(&self) -> FlowResult<Vec<ExtrusionEntitiesPtr>> {
        let this = self.this;
        let config = this.m_object.config();
        let layers = &this.m_object.m_support_layers;
        let expansion = config.float("raft_first_layer_expansion");
        let raft_first_layer_density = config.float("raft_first_layer_density") * 0.01;
        let mut out: Vec<ExtrusionEntitiesPtr> = Vec::new();

        // calculate fill areas for raft layers
        let object_first_layer: ExPolygons = this.m_object.layers().first().map(|layer| layer.lslices.clone()).unwrap_or_default();
        let mut raft_areas = object_first_layer.clone();
        if let Some(ts_layer) = layers.get(this.m_raft_layers) {
            raft_areas.extend(ts_layer.floor_areas.iter().chain(&ts_layer.roof_areas).chain(&ts_layer.base_areas).cloned());
        }
        raft_areas = offset_ex(&raft_areas, scale_(expansion));

        let n_base = this.m_slicing_params.base_raft_layers;
        let n_interface = n_base + this.m_slicing_params.interface_raft_layers;
        for (layer_nr, ts_layer) in layers.iter().enumerate().take(n_base) {
            let mut entities: ExtrusionEntitiesPtr = Vec::new();
            let mut raft_areas1 = offset_ex(&raft_areas, scale_(if layer_nr == 0 { expansion } else { 0. }));
            let support_flow = self.support_flow(ts_layer)?;
            let mut filler_raft = raft_filler(if layer_nr == 0 { FRAC_PI_2 as f32 } else { 0. }, &support_flow);
            let raft_density = (support_flow.spacing() / (config.float("support_base_pattern_spacing") + support_flow.spacing())).min(1.);
            let fill_params = params_of(if layer_nr == 0 { raft_first_layer_density } else { raft_density });

            // wall of first layer raft
            if layer_nr == 0 {
                extrusion_entities_append_loops(
                    &mut entities,
                    to_polygons(&raft_areas1),
                    ExtrusionRole::SupportMaterial,
                    support_flow.mm3_per_mm()? as f32 as f64,
                    support_flow.width() as f32,
                    support_flow.height() as f32,
                );
                raft_areas1 = offset_ex(&raft_areas1, -(support_flow.scaled_spacing() as f64) / 2.);
            }
            fill_expolygons_generate_paths(&mut entities, &mut raft_areas1, &mut filler_raft, &fill_params, ExtrusionRole::SupportMaterial, &support_flow)?;
            out.push(entities);
        }

        // subtract the non-raft support bases, otherwise we'll get support base on top of raft interfaces which is not stable
        let mut first_non_raft_base: ExPolygons = Vec::new();
        if let Some(layer) = layers.get(this.m_raft_layers) {
            first_non_raft_base.extend(layer.area_groups.iter().filter(|group| group.type_ == SupportLayerAreaType::BaseType).map(|group| layer.area_group_area(group).clone()));
        }
        // The width in mm is the delta, as the C++ has it.
        first_non_raft_base = offset_ex(&first_non_raft_base, self.support_extrusion_width);
        let mut raft_base_areas = cx::intersection_ex(&raft_areas, &first_non_raft_base);
        let mut raft_interface_areas = cx::diff_ex(&raft_areas, &raft_base_areas);

        // raft interfaces
        for (layer_nr, ts_layer) in layers.iter().enumerate().take(n_interface).skip(n_base) {
            let mut entities: ExtrusionEntitiesPtr = Vec::new();
            let support_flow = self.support_flow(ts_layer)?;
            // interface should be perpendicular to base
            let mut filler_interface = raft_filler(FRAC_PI_2 as f32, &support_flow);

            // ORCA: ironing runs over the top raft interface only, so fill just that layer solid like the organic raft contact does.
            let iron = self.support_params.ironing && layer_nr + 1 == n_interface;
            let fill_params = params_of(if iron { self.support_params.raft_interface_density } else { self.interface_density });
            fill_expolygons_generate_paths(&mut entities, &mut raft_interface_areas, &mut filler_interface, &fill_params, ExtrusionRole::SupportMaterialInterface, &support_flow)?;

            let fill_params = params_of(raft_first_layer_density);
            fill_expolygons_generate_paths(&mut entities, &mut raft_base_areas, &mut filler_interface, &fill_params, ExtrusionRole::SupportMaterial, &support_flow)?;

            // Iron the raft top under the object, the surface the object sits on, like the organic support does.
            if iron {
                let under_object = cx::intersection_ex(&raft_interface_areas, &offset_ex(&object_first_layer, scale_(expansion)));
                generate_support_ironing(
                    &mut entities,
                    offset_ex_square(&under_object, -0.5 * support_flow.scaled_spacing() as f64),
                    self.support_params,
                    &self.bbox_object,
                    ts_layer.layer.id(),
                    ts_layer.layer.print_z,
                    self.support_params.support_interface_angle(ts_layer.interface_id()),
                )?;
            }
            out.push(entities);
        }

        // layers between raft and object
        for ts_layer in layers.iter().take(this.m_raft_layers).skip(n_interface) {
            let mut entities: ExtrusionEntitiesPtr = Vec::new();
            let support_flow = self.support_flow(ts_layer)?;
            let mut filler_raft = raft_filler(FRAC_PI_2 as f32, &support_flow);
            for poly in &first_non_raft_base {
                make_perimeter_and_infill(&mut entities, poly, self.wall_count.min(1), &support_flow, ExtrusionRole::SupportMaterial, &mut filler_raft, self.interface_density, false)?;
            }
            out.push(entities);
        }
        Ok(out)
    }

    /// TreeSupport.cpp:1690-1909 the body of the loop over the support layers above the raft.
    fn layer(&self, layer_id: usize) -> FlowResult<ExtrusionEntitiesPtr> {
        let this = self.this;
        let config = this.m_object.config();
        let layers = &this.m_object.m_support_layers;
        let ts_layer = &layers[layer_id];
        let mut entities: ExtrusionEntitiesPtr = Vec::new();

        let support_flow = self.support_flow(ts_layer)?;
        // update flow using real support layer height
        let interface_flow = support_material_interface_flow(this.m_object, this.m_print, ts_layer.layer.height as f32)?;
        // ORCA: per-layer Fill instances to avoid shared-state races during interlaced interfaces.
        let mut filler_interface = new_filler(self.support_params.contact_fill_pattern, &self.bbox_object);
        let mut filler_roof1st_layer = new_filler(OwnInfillPattern::Rectilinear, &self.bbox_object);

        // ORCA: Like the organic pass in SupportCommon.cpp, iron only the top contact surface: the
        // roof area that no support layer directly above already covers.
        let mut support_above: ExPolygons = Vec::new();
        if self.support_params.ironing {
            if let Some(upper_layer) = layers.get(layer_id + 1).filter(|upper| upper.layer.bottom_z() <= ts_layer.layer.print_z + EPSILON) {
                support_above.extend(upper_layer.area_groups.iter().map(|group| upper_layer.area_group_area(group).clone()));
            }
        }
        // Roofs printed as base material do not touch the model, so they are not ironed.
        let iron_uncovered_roof = |entities: &mut ExtrusionEntitiesPtr, group: &SupportLayerAreaGroup| -> FlowResult<()> {
            if !self.support_params.ironing || group.interface_as_base {
                return Ok(());
            }
            let mut polys_to_iron = offset_ex_square_of(ts_layer.area_group_area(group), -0.5 * interface_flow.scaled_spacing() as f64);
            if !support_above.is_empty() {
                polys_to_iron = cx::diff_ex(&polys_to_iron, &support_above);
            }
            if polys_to_iron.is_empty() {
                return Ok(());
            }
            let angle = self.support_params.support_interface_angle(group.interface_id as usize);
            generate_support_ironing(entities, polys_to_iron, self.support_params, &self.bbox_object, ts_layer.layer.id(), ts_layer.layer.print_z, angle)
        };

        // Ironing needs a solid surface under it, so the roof is filled solid when it is on.
        let roof_density = if self.support_params.ironing { self.support_params.top_interface_density } else { self.interface_density };
        let pattern = config.int("support_interface_pattern");
        let is_interlaced = pattern == SupportMaterialInterfacePattern::SmipRectilinearInterlaced as i32;
        let fixed_angle = is_interlaced || pattern == SupportMaterialInterfacePattern::SmipRectilinear as i32;

        for area_group in &ts_layer.area_groups {
            let poly = ts_layer.area_group_area(area_group);
            if area_group.type_ == SupportLayerAreaType::BaseType {
                self.base_area(&mut entities, layer_id, poly, area_group, &support_flow)?;
                continue;
            }

            // interface
            let (flow, role) = if area_group.interface_as_base { (&support_flow, ExtrusionRole::SupportMaterial) } else { (&interface_flow, ExtrusionRole::SupportMaterialInterface) };
            let angle = self.support_params.support_interface_angle(area_group.interface_id as usize);
            let is_roof = area_group.type_ == SupportLayerAreaType::RoofType;
            let mut polys: ExPolygons = if layer_id == 0 && !self.belt_floor_active {
                let flow = if this.m_raft_layers == 0 { brim_flow(this.m_print)? } else { support_flow.clone() };
                let brim_role = if is_roof && !area_group.interface_as_base { ExtrusionRole::SupportMaterialInterface } else { ExtrusionRole::SupportMaterial };
                make_perimeter_and_inner_brim(&mut entities, poly, self.wall_count, &flow, brim_role)?;
                offset_ex_of(poly, -(flow.scaled_spacing() as f64))
            } else {
                vec![poly.clone()]
            };
            if area_group.type_ == SupportLayerAreaType::Roof1stLayer {
                // roof_1st_layer
                // ORCA: Roof1stLayer may be printed with base material when it acts as a contact layer.
                // Note: spacing means the separation between two lines as if they are tightly extruded
                filler_roof1st_layer.fill_mut().spacing = interface_flow.spacing();
                filler_roof1st_layer.fill_mut().angle = angle;
                filler_roof1st_layer.fill_mut().layer_id = usize::MAX;
                filler_roof1st_layer.0.fixed_angle = fixed_angle;
                // generate a perimeter first to support interface better
                let mut temp_support_fills = ExtrusionEntityCollection::new();
                make_perimeter_and_infill(&mut temp_support_fills.entities, poly, 1, flow, role, &mut filler_roof1st_layer, roof_density, false)?;
                temp_support_fills.no_sort = true; // make sure loops are first
                if !temp_support_fills.entities.is_empty() {
                    entities.push(ExtrusionEntityType::Collection(Box::new(temp_support_fills)));
                }
            } else {
                // floor_areas and roof_areas
                let mut fill_params = params_of(if is_roof { roof_density } else { self.bottom_interface_density });
                fill_params.dont_sort = pattern == SupportMaterialInterfacePattern::SmipGrid as i32 || is_interlaced;
                filler_interface.fill_mut().angle = angle;
                filler_interface.fill_mut().layer_id = usize::MAX;
                filler_interface.fill_mut().spacing = interface_flow.spacing();
                filler_interface.0.fixed_angle = fixed_angle;
                fill_expolygons_generate_paths(&mut entities, &mut polys, &mut filler_interface, &fill_params, role, flow)?;
            }
            if area_group.type_ != SupportLayerAreaType::FloorType {
                iron_uncovered_roof(&mut entities, area_group)?;
            }
        }
        Ok(entities)
    }

    /// TreeSupport.cpp:1812-1901 an area of the base of the support layer `layer_id`.
    fn base_area(&self, entities: &mut ExtrusionEntitiesPtr, layer_id: usize, poly: &ExPolygon, area_group: &SupportLayerAreaGroup, support_flow: &Flow) -> FlowResult<()> {
        let this = self.this;
        let config = this.m_object.config();
        let area = std::slice::from_ref(poly);
        let support_spacing = config.float("support_base_pattern_spacing") + support_flow.spacing();
        let support_density = (support_flow.spacing() / support_spacing).min(1.);
        let raft_first_layer_density = config.float("raft_first_layer_density") * 0.01;

        let support_base_on_bed = layer_id == 0 && this.m_raft_layers == 0 && !self.belt_floor_active;
        let flow = if support_base_on_bed { &self.support_params.first_layer_flow } else { support_flow };
        let mut need_infill = this.with_infill;
        if config.int("support_base_pattern") == SupportMaterialPattern::SmpDefault as i32 {
            need_infill &= area_group.need_infill;
        }
        // Orca: Use rectilinear for support base on the bed
        let base_fill_pattern = self.support_params.base_fill_pattern;
        let is_lightning = base_fill_pattern == InfillPattern::Lightning;
        let mut filler_support = new_filler(if support_base_on_bed { OwnInfillPattern::Rectilinear } else { own_infill_pattern(base_fill_pattern) }, &self.bbox_object);
        // Orca: On the bed-contacting support base layer, use first-layer flow spacing directly.
        // Else constant spacing to align support infill lines
        filler_support.fill_mut().spacing = if support_base_on_bed { flow.spacing() } else { support_spacing * support_density };
        filler_support.fill_mut().angle = (std::f64::consts::PI * config.float("support_angle") / 180.) as f32;

        let loops = to_polygons(area);
        //ORCA: Group base per area as no_sort to keep outline->fill together.
        let mut base_eec = ExtrusionEntityCollection::new();
        base_eec.no_sort = true;
        let base_dst = &mut base_eec.entities;
        if layer_id == 0 && !self.belt_floor_active {
            let density = raft_first_layer_density as f32;
            fill_expolygons_with_sheath_generate_paths(base_dst, &loops, &mut filler_support, density, ExtrusionRole::SupportMaterial, flow, self.support_params, true, false)?;
        } else if need_infill && !is_lightning {
            //ORCA: Force base walls before infill to keep outline->fill order.
            // allow infill-only mode if support is thick enough (so min_wall_count is 0);
            // otherwise must draw 1 wall
            // Don't need extra walls if we have infill. Extra walls may overlap with the infills.
            let is_thin = cu::offset_expolygon(poly, -scale_(support_spacing * 1.5) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT).is_empty();
            let wall_count = self.wall_count.max(usize::from(is_thin));
            make_perimeter_and_infill(base_dst, poly, wall_count, flow, ExtrusionRole::SupportMaterial, &mut filler_support, support_density, false)?;
        } else if area_group.need_extra_wall && config.int("tree_support_wall_count") == 0 {
            let mut support_params = self.support_params.clone();
            support_params.tree_branch_diameter_double_wall_area_scaled = 0.1;
            tree_supports_generate_paths(base_dst, &loops, flow, &support_params)?;
        } else {
            tree_supports_generate_paths(base_dst, &loops, flow, self.support_params)?;
        }

        //ORCA: Emit lightning infill per base area to avoid interleaving across islands.
        let print_z = this.m_object.m_support_layers[layer_id].layer.print_z;
        let lightning_layer = this.print_z_to_lightninglayer.get(&f64_key(print_z)).filter(|_| is_lightning);
        if let (Some(&idx), Some(generator)) = (lightning_layer, this.generator.as_ref()) {
            let lightning_layer = generator.get_trees_for_layer(idx);
            for area in offset_ex(area, -(flow.scaled_spacing() as f64)) {
                let mut polylines = lightning_layer.convert_to_lines(&to_polygons(std::slice::from_ref(&area)), 0);
                polylines.retain(|polyline| !(polyline.length() < scale_(1.0)));
                let mm3_per_mm = flow.mm3_per_mm()? as f32 as f64;
                extrusion_entities_append_paths(base_dst, chain_polylines(polylines, None), ExtrusionRole::SupportMaterial, mm3_per_mm, flow.width() as f32, flow.height() as f32);
            }
        }

        //ORCA: Keep per-area base paths grouped for outline->fill preservation.
        if !base_eec.entities.is_empty() {
            entities.push(ExtrusionEntityType::Collection(Box::new(base_eec)));
        }
        Ok(())
    }
}

/// TreeSupport.cpp:1532-1912 `void TreeSupport::generate_toolpaths()`. `support_params` is the object's
/// `SupportParameters`; the constructor's changes are in `m_support_params`.
///
/// FIDELITY-NOTE: the tbb::parallel_for over the support layers writes per layer state only; here the layers are taken in
/// order.
pub(super) fn generate_toolpaths(this: &mut TreeSupport<'_>, support_params: &SupportParameters) -> FlowResult<()> {
    if this.m_object.m_support_layers.is_empty() {
        return Ok(());
    }
    let support_params = SupportParameters { shared: this.m_support_params.clone(), ..support_params.clone() };
    let config = this.m_object.config();
    let nozzle_diameter = nozzle_diameter_for_filament(this.m_print.config(), config.int("support_filament"), is_bbl_printer(this.m_print.config()));
    // Check if set to zero, use default if so.
    let mut support_extrusion_width = support_params.support_extrusion_width;
    if support_extrusion_width <= 0. {
        support_extrusion_width = Flow::auto_extrusion_width(FlowRole::SupportMaterial, nozzle_diameter as f32 as f64) as f64;
    }
    // coconut: use same intensity settings as SupportMaterial.cpp
    let interface_flow = support_material_interface_flow(this.m_object, this.m_print, this.m_slicing_params.layer_height as f32)?;
    let density_of = |spacing: f64| (interface_flow.spacing() / (spacing + interface_flow.spacing())).min(1.);
    let toolpaths = Toolpaths {
        support_params: &support_params,
        belt_floor_active: belt_floor(this).is_some(),
        bbox_object: BoundingBox::from_points_minmax(point_from_f64(-scale_(1.), -scale_(1.)), point_from_f64(scale_(1.), scale_(1.))),
        support_extrusion_width,
        nozzle_diameter,
        wall_count: config.int("tree_support_wall_count") as i64 as usize,
        interface_density: density_of(config.float("support_interface_spacing")),
        bottom_interface_density: density_of(config.float("support_bottom_interface_spacing")),
        this,
    };

    let mut fills = toolpaths.raft()?;
    let n_raft = fills.len();
    for layer_id in this.m_raft_layers..this.m_object.m_support_layers.len() {
        if (this.canceled)() {
            break;
        }
        // sort extrusions to reduce travel, also make sure walls go before infills
        let mut entities = toolpaths.layer(layer_id)?;
        chain_and_reorder_extrusion_entities(&mut entities, None);
        fills.push(entities);
    }

    debug_assert_eq!(n_raft, this.m_raft_layers.min(this.m_object.m_support_layers.len()));
    for (ts_layer, entities) in this.m_object.m_support_layers.iter_mut().zip(fills) {
        ts_layer.support_fills.entities.extend(entities);
    }
    Ok(())
}
