//! Fill/Fill.cpp 688-1000: `Layer::make_fills` and `Layer::generate_sparse_infill_polylines_for_anchoring`.

use super::{group_fills_with_lower_internal_areas, SurfaceFill};
use crate::clipper_calls::intersection_ex_safety;
use crate::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType};
use crate::fill::fill_adaptive::Octree;
use crate::fill::fill_base::new_from_type::Filler;
use crate::fill::lightning::generator::Generator;
use crate::fill::{FillParams, LockRegionParam};
use crate::geometry::{ExPolygon, Polygon, Polyline};
use crate::layer::Layer;
use crate::libslic3r::scaling_factor;
use crate::print_config::InfillPattern;
use crate::surface::SurfaceType;
use crate::{Coord, Result};

/// PrintConfig.hpp `LOOP_CLIPPING_LENGTH_OVER_NOZZLE_DIAMETER`
const LOOP_CLIPPING_LENGTH_OVER_NOZZLE_DIAMETER: f64 = 0.15;

/// The generators of the object, as both functions take them.
#[derive(Clone, Copy, Default)]
pub struct InfillGenerators<'a> {
    pub adaptive_fill_octree: Option<&'a Octree>,
    pub support_fill_octree: Option<&'a Octree>,
    pub lightning_generator: Option<&'a Generator>,
}

/// ExPolygon.cpp:151-156 `ExPolygon::symmetric_y`, MultiPoint.cpp:472-477.
fn symmetric_y(expolygon: &mut ExPolygon, x_axis: Coord) {
    for polygon in std::iter::once(&mut expolygon.contour).chain(&mut expolygon.holes) {
        for pt in &mut polygon.points {
            pt.x = 2 * x_axis - pt.x;
        }
    }
}

impl Layer {
    /// Fill.cpp:697-705 and 772-787 (909-937 in the anchoring function): the filler object of a surface fill, with the members
    /// both functions set.
    fn new_filler<'a>(&'a self, surface_fill: &SurfaceFill, generators: InfillGenerators<'a>) -> Filler<'a> {
        let params = &surface_fill.params;
        // Create the filler object.
        let mut f = Filler::new_from_type(params.pattern);
        if let Some(bbox) = self.object_bounding_box() {
            f.base.set_bounding_box(&bbox);
        }
        f.base.layer_id = self.fill_layer_id(); // We need to subtract raft layers.
        f.base.lock_region_id = surface_fill.region_id;
        f.base.z = self.print_z;
        f.base.angle = params.angle;
        f.adapt_fill_octree =
            if params.pattern == InfillPattern::SupportCubic { generators.support_fill_octree } else { generators.adaptive_fill_octree };
        if params.pattern == InfillPattern::Lightning {
            f.generator = generators.lightning_generator;
        }
        // calculate flow spacing for infill pattern generation
        let mut link_max_length = 0.;
        if !params.bridge && params.density > 80. {
            // 80%. (The spacing of the new object is still 0.)
            link_max_length = 3. * f.base.spacing;
        }

        // Maximum length of the perimeter segment linking two infill lines.
        f.base.link_max_length = (link_max_length / scaling_factor()) as Coord;
        // Used by the concentric infill pattern to clip the loops to create extrusion paths.
        f.base.loop_clipping =
            ((params.flow.nozzle_diameter() / scaling_factor()) * LOOP_CLIPPING_LENGTH_OVER_NOZZLE_DIAMETER) as Coord;
        f
    }

    /// Fill.cpp:789-797, 803-813 (939-965 in the anchoring function): the parameters both functions set.
    fn new_fill_params(&self, surface_fill: &SurfaceFill) -> FillParams {
        // apply half spacing using this flow's own spacing and generate infill
        let mut params = FillParams::new();
        params.flow = crate::flow::Flow::default_constructed();
        params.extrusion_role = crate::extrusion_entity::ExtrusionRole::None;
        params.density = (0.01 * surface_fill.params.density as f64) as f32 as f64;
        params.multiline = surface_fill.params.multiline;
        params.dont_adjust = false; //  surface_fill.params.dont_adjust;
        params.anchor_length = surface_fill.params.anchor_length as f64;
        params.anchor_length_max = surface_fill.params.anchor_length_max as f64;
        params.resolution = self.object().print().config().resolution;
        params.use_arachne = false;
        params.layer_height = self.height;
        params.conformal = surface_fill.params.conformal_infill;
        params.conformal_stagger = surface_fill.params.conformal_stagger;
        params.conformal_link_keep_layers = surface_fill.params.conformal_link_keep_layers;
        params.conformal_link_flip_layers = surface_fill.params.conformal_link_flip_layers;
        params.conformal_pole = surface_fill.params.conformal_pole;
        params.conformal_ray_count = surface_fill.params.conformal_ray_count;
        params.conformal_hub_radius = surface_fill.params.conformal_hub_radius;
        if surface_fill.params.pattern == InfillPattern::Lattice2D {
            params.lattice_angle_1 = surface_fill.params.lattice_angle_1 as f64;
            params.lattice_angle_2 = surface_fill.params.lattice_angle_2 as f64;
        }
        params
    }

    /// Fill.cpp:688-862 `void Layer::make_fills(FillAdaptive::Octree* adaptive_fill_octree, FillAdaptive::Octree*
    /// support_fill_octree, FillLightning::Generator* lightning_generator)`.
    ///
    /// The layer below is not at hand here. What the C++ reads of it the caller passes: `lower_internal_areas`, the areas of its
    /// stInternal and stInternalVoid surfaces (Fill.cpp:546-551), and `lower_sparse_polys` and `lower_unsupport_expolys` of a
    /// FillFloatingConcentric (Fill.cpp:732-768). `object_base_z` is the bottom of the first layer of the object.
    pub fn make_fills_pin(
        &mut self,
        lower_internal_areas: &[ExPolygon],
        lower_sparse_polys: &[Polygon],
        lower_unsupport_expolys: &[ExPolygon],
        object_base_z: f64,
        generators: InfillGenerators,
    ) -> Result<()> {
        use InfillPattern::*;
        for layerm in self.regions_mut() {
            layerm.fills.entities.clear();
        }

        let mut lock_param = LockRegionParam::default();
        self.set_outlook_range(&mut lock_param);
        let surface_fills = group_fills_with_lower_internal_areas(self, lower_internal_areas, &mut lock_param, object_base_z)?;
        let mut fills: Vec<Vec<ExtrusionEntityType>> = vec![Vec::new(); self.regions().len()];
        let object = self.object();
        let (print_config, print_object_config) = (object.print().config(), object.config());

        for mut surface_fill in surface_fills {
            let pattern = surface_fill.params.pattern;
            let mut f = self.new_filler(&surface_fill, generators);
            // `f->layer_id / 2` is a size_t, the product a float; `-=` and `+=` are fused.
            let half_layers = (f.base.layer_id / 2) as f32;
            let layer_is_even = f.base.layer_id % 2 == 0;
            let shifted = |value: f32, step: f32| if layer_is_even { (-step).mul_add(half_layers, value) } else { step.mul_add(half_layers, value) };
            if pattern == ZigZag {
                f.base.angle = shifted(f.base.angle, surface_fill.params.infill_rotate_step);
            }
            match pattern {
                ConcentricInternal | Concentric | FloatingConcentric => {
                    f.print_config = Some(print_config);
                    f.print_object_config = Some(print_object_config);
                    if pattern == FloatingConcentric {
                        f.lower_sparse_polys = lower_sparse_polys.to_vec();
                        f.lower_layer_unsupport_areas = lower_unsupport_expolys.to_vec();
                    }
                }
                MonotonicLine | GlobalMonotonicLine => {
                    f.gap_compensation_ratio = surface_fill.params.monotonic_travel_into_wall * 0.01f32;
                }
                _ => {}
            }

            let mut params = self.new_fill_params(&surface_fill);
            params.pattern = pattern;
            params.use_arachne = matches!(pattern, Concentric | FloatingConcentric);

            // BBS
            params.flow = surface_fill.params.flow;
            params.extrusion_role = surface_fill.params.extrusion_role;
            params.using_internal_flow = !surface_fill.surface.is_solid() && !surface_fill.params.bridge;
            if pattern == LockedZag {
                params.locked_zag = true;
                f.lock_param = lock_param.clone();
                f.skin_pattern = surface_fill.params.skin_pattern;
                f.skeleton_pattern = surface_fill.params.skeleton_pattern;
            }
            if matches!(pattern, CrossZag | LockedZag) {
                params.horiz_move = shifted(params.horiz_move, surface_fill.params.infill_shift_step);
                params.symmetric_infill_y_axis = surface_fill.params.symmetric_infill_y_axis;
            } else if pattern == ZigZag {
                params.symmetric_infill_y_axis = surface_fill.params.symmetric_infill_y_axis;
            }

            if matches!(pattern, Grid | FloatingConcentric) {
                params.can_reverse = false;
            }
            for mut expoly in std::mem::take(&mut surface_fill.expolygons) {
                f.no_overlap_expolygons = intersection_ex_safety(surface_fill.no_overlap_expolygons.as_slice(), &expoly);
                if params.symmetric_infill_y_axis {
                    params.symmetric_y_axis = f.base.extended_object_bounding_box().center().x;
                    symmetric_y(&mut expoly, params.symmetric_y_axis);
                }

                // Spacing is modified by the filler to indicate adjustments. Reset it for each expolygon.
                f.base.spacing = surface_fill.params.spacing;
                surface_fill.surface.expolygon = expoly;
                // BBS: make fill
                f.fill_surface_extrusion(&surface_fill.surface, &params, &mut fills[surface_fill.region_id]);
            }
        }

        // add thin fill regions
        // Unpacks the collection, creates multiple collections per path.
        // The path type could be ExtrusionPath, ExtrusionLoop or ExtrusionEntityCollection.
        // Why the paths are unpacked?
        for (layerm, mut entities) in self.regions_mut().iter_mut().zip(fills) {
            for thin_fill in &layerm.thin_fills.entities {
                let mut collection = ExtrusionEntityCollection::new();
                collection.entities.push(thin_fill.clone());
                entities.push(ExtrusionEntityType::Collection(Box::new(collection)));
            }
            layerm.fills.entities = entities;
        }
        Ok(())
    }

    /// Fill.cpp:864-1000 `Polylines Layer::generate_sparse_infill_polylines_for_anchoring(FillAdaptive::Octree*
    /// adaptive_fill_octree, FillAdaptive::Octree* support_fill_octree, FillLightning::Generator* lightning_generator) const`
    pub fn generate_sparse_infill_polylines_for_anchoring_pin(&self, object_base_z: f64, generators: InfillGenerators) -> Result<Vec<Polyline>> {
        let mut sparse_infill_polylines = Vec::new();
        // Only an stInternal surface gives lines, and group_fills makes none.
        if !self.regions().iter().any(|layerm| layerm.fill_surfaces.surfaces.iter().any(|s| s.surface_type == SurfaceType::Internal)) {
            return Ok(sparse_infill_polylines);
        }

        let mut skin_inner_param = LockRegionParam::default();
        let surface_fills = group_fills_with_lower_internal_areas(self, &[], &mut skin_inner_param, object_base_z)?;

        for mut surface_fill in surface_fills {
            if surface_fill.surface.surface_type != SurfaceType::Internal || surface_fill.params.pattern == InfillPattern::SupportBase {
                continue;
            }

            let mut f = self.new_filler(&surface_fill, generators);
            let params = self.new_fill_params(&surface_fill);
            for expoly in std::mem::take(&mut surface_fill.expolygons) {
                // Spacing is modified by the filler to indicate adjustments. Reset it for each expolygon.
                f.base.spacing = surface_fill.params.spacing;
                surface_fill.surface.expolygon = expoly;
                sparse_infill_polylines.extend(f.fill_surface(&surface_fill.surface, &params));
            }
        }

        Ok(sparse_infill_polylines)
    }
}
