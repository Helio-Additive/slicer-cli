//! OrcaSlicer's `GCode/AvoidCrossingPerimeters.cpp`: travel moves that do not cross perimeters.
//!
//! The planning of a travel is the same text as Bambu Studio's and is the shared module's; here is what reads the print:
//! the boundaries of a layer and the spacing of its perimeters.

use libslic3r_snapmaker::clipper_utils::{diff_ex, expand, offset_ex, union_ex};
use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::g_code::GCode;
use crate::print::Print;
use libslic3r::gcode::avoid_crossing_perimeters::{
    get_external_perimeter_width, get_perimeter_spacing, get_perimeter_spacing_external, inner_offset_with_holes, ObjectBoundaryCache, PrintObjectsLayers, TravelContext,
};
use libslic3r::geometry::{ExPolygon, Point, PointF, Polygon, Polyline};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{scaling_factor, EPSILON};

/// AvoidCrossingPerimeters.cpp:1044: holes an offset of this many millimetres closes are removed from a boundary.
const HOLE_OFFSET: f32 = 0.1;

/// `dynamic_cast<const SupportLayer *>(&layer)`: the shared print's support layers are the ones that can hold support.
fn is_support_layer(layer: &Layer) -> bool {
    layer.support_fills.is_some()
}

fn has_slices(layer: &Layer) -> bool {
    !is_support_layer(layer) && layer.regions().iter().any(|layer_region| !layer_region.slices.is_empty())
}

impl PrintObjectsLayers for Print<'_> {
    fn layers_at_printz(&self, print_z: f64, epsilon: f64) -> Vec<&Layer> {
        self.objects().iter().filter_map(|object| object.get_layer_at_printz(print_z, epsilon).map(|idx| &object.layers[idx])).collect()
    }
}

/// `layer`, an object layer or a support layer of the object `object_idx`.
#[derive(Clone, Copy)]
struct LayerOf<'c> {
    print: &'c Print<'c>,
    layer: &'c Layer,
    object_idx: usize,
}

impl<'c> LayerOf<'c> {
    /// AvoidCrossingPerimeters.cpp:478-488. called by get_perimeter_spacing() / get_perimeter_spacing_external()
    fn get_default_perimeter_spacing(&self) -> f32 {
        let printing_extruders = self.print.object_extruders_of(self.object_idx);
        let mut avg_extruder = 0.0_f32;
        for &extruder_id in &printing_extruders {
            avg_extruder += (self.print.config().float_at("nozzle_diameter", extruder_id as usize) / scaling_factor()) as f32;
        }
        avg_extruder / printing_extruders.len() as f32
    }

    /// AvoidCrossingPerimeters.cpp:490-507. called by get_boundary() / avoid_perimeters_inner()
    fn get_perimeter_spacing(&self) -> f32 {
        if has_slices(self.layer) {
            get_perimeter_spacing(self.layer)
        } else {
            self.get_default_perimeter_spacing()
        }
    }

    /// AvoidCrossingPerimeters.cpp:509-529. called by get_boundary_external()
    fn get_perimeter_spacing_external(&self) -> f32 {
        if self.print.layers_at_printz(self.layer.print_z, EPSILON).into_iter().any(has_slices) {
            get_perimeter_spacing_external(self.layer, self.print)
        } else {
            self.get_default_perimeter_spacing()
        }
    }

    /// AvoidCrossingPerimeters.cpp:531-547
    fn get_external_perimeter_width(&self) -> f32 {
        if has_slices(self.layer) {
            get_external_perimeter_width(self.layer)
        } else {
            self.get_default_perimeter_spacing()
        }
    }

    /// The `lslices` of the highest object layer below a support layer.
    fn lslices_below(&self, object_idx: usize) -> Option<&'c [ExPolygon]> {
        let object = &self.print.objects()[object_idx];
        object.get_first_layer_bellow_printz(self.layer.print_z, EPSILON).map(|idx| &object.layers[idx].lslices[..])
    }

    /// AvoidCrossingPerimeters.cpp:1099-1133. called by AvoidCrossingPerimeters::travel_to()
    fn get_boundary(&self, perimeter_spacing: f32) -> Vec<ExPolygon> {
        let perimeter_offset = perimeter_spacing / 2.0;
        let offset_dis = 1.5 * perimeter_spacing as f64;
        // FIDELITY-NOTE: a support layer of the shared print keeps its islands where the C++ has no slices.
        let is_support_layer = is_support_layer(self.layer);
        let lslices: &[ExPolygon] = if is_support_layer { &[] } else { &self.layer.lslices };
        let mut boundary = union_ex(&inner_offset_with_holes(lslices, offset_dis, HOLE_OFFSET)[..]);
        if is_support_layer {
            if let Some(layer_below) = self.lslices_below(self.object_idx) {
                boundary.extend(inner_offset_with_holes(layer_below, offset_dis, HOLE_OFFSET));
            }
            // After calling inner_offset it is necessary to call union_ex because of the possibility of intersection ExPolygons
            return union_ex(&boundary[..]);
        }
        // Collect all top layers that will not be crossed.
        let top_layer_polygons: Vec<ExPolygon> = self
            .layer
            .regions()
            .iter()
            .flat_map(|layer_region| &layer_region.fill_surfaces.surfaces)
            .filter(|surface| surface.is_top())
            .map(|surface| surface.expolygon.clone())
            .collect();
        if top_layer_polygons.is_empty() {
            return boundary;
        }
        let top_layer_polygons = union_ex(&top_layer_polygons[..]);
        diff_ex(&boundary[..], &offset_ex(&top_layer_polygons[..], (-1.2 * perimeter_offset as f64) as f32)[..])
    }

    /// AvoidCrossingPerimeters.cpp:1135-1192. called by AvoidCrossingPerimeters::travel_to()
    fn get_boundary_external(&self) -> Vec<Polygon> {
        let perimeter_offset = self.get_perimeter_spacing_external() / 2.0;
        let mut boundary: Vec<Polygon> = Vec::new();
        // Collect all holes for all printed objects and their instances, which will be printed at the same time as passed "layer".
        for (object_idx, object) in self.print.objects().iter().enumerate() {
            let mut holes_per_obj: Vec<Polygon> = Vec::new();
            let mut append_holes = |lslices: &[ExPolygon]| holes_per_obj.extend(lslices.iter().flat_map(|island| island.holes.iter().cloned()));
            if let Some(idx) = object.get_layer_at_printz(self.layer.print_z, EPSILON) {
                append_holes(&object.layers[idx].lslices);
            }
            if is_support_layer(self.layer) {
                if let Some(layer_below) = self.lslices_below(object_idx) {
                    append_holes(layer_below);
                }
            }

            // After 7ff76d07684858fd937ef2f5d863f105a10f798e, when expand is called on CW polygons (holes), they are shrunk
            // instead of expanded because union that makes CCW from CW isn't called anymore. So let's make it CCW.
            holes_per_obj.iter_mut().for_each(Polygon::reverse);

            for instance in self.print.instances_of(object_idx) {
                for hole in &holes_per_obj {
                    let mut hole = hole.clone();
                    hole.translate(instance.shift);
                    boundary.push(hole);
                }
            }
        }

        // Used offset_ex for cases when another object will be in the hole of another polygon
        let mut boundary = expand(&boundary[..], perimeter_offset);
        // Reverse all polygons for making normals point from the polygon out.
        boundary.iter_mut().for_each(Polygon::reverse);
        boundary
    }
}

/// What the planning reads of `gcodegen`.
struct GCodeTravel<'c, 'a> {
    gcodegen: &'c GCode<'a>,
    of: LayerOf<'c>,
}

impl TravelContext for GCodeTravel<'_, '_> {
    fn origin(&self) -> PointF {
        self.gcodegen.origin()
    }

    fn last_pos(&self) -> Point {
        self.gcodegen.last_pos()
    }

    fn is_support_layer(&self) -> bool {
        is_support_layer(self.of.layer)
    }

    /// The option is Bambu Studio's.
    fn include_supports_in_boundary(&self) -> bool {
        false
    }

    fn max_travel_detour_distance(&self) -> (f64, bool) {
        let max_detour = self.gcodegen.config().float_or_percent("max_travel_detour_distance");
        (max_detour.value, max_detour.percent)
    }

    fn z_lift_enabled(&self) -> bool {
        self.gcodegen.config().float_at("z_hop", self.gcodegen.writer().extruder_id_or_0() as usize) > 0.0
    }

    fn get_perimeter_spacing(&self) -> f32 {
        self.of.get_perimeter_spacing()
    }

    fn get_boundary(&self, perimeter_spacing: f32, _include_supports_in_boundary: bool) -> Vec<ExPolygon> {
        self.of.get_boundary(perimeter_spacing)
    }

    fn get_boundary_external(&self, _include_supports_in_boundary: bool, _boundary_cache: &mut ObjectBoundaryCache) -> Vec<Polygon> {
        self.of.get_boundary_external()
    }
}

/// AvoidCrossingPerimeters.hpp:15-71
#[derive(Default)]
pub struct AvoidCrossingPerimeters {
    shared: libslic3r::gcode::avoid_crossing_perimeters::AvoidCrossingPerimeters,
}

impl AvoidCrossingPerimeters {
    pub fn use_external_mp(&mut self, use_: bool) {
        self.shared.use_external_mp(use_);
    }

    pub fn use_external_mp_once(&mut self) {
        self.shared.use_external_mp_once();
    }

    pub fn used_external_mp_once(&self) -> bool {
        self.shared.used_external_mp_once()
    }

    pub fn disable_once(&mut self) {
        self.shared.disable_once();
    }

    pub fn disabled_once(&self) -> bool {
        self.shared.disabled_once()
    }

    pub fn reset_once_modifiers(&mut self) {
        self.shared.reset_once_modifiers();
    }

    /// AvoidCrossingPerimeters.cpp:1315-1341
    pub fn init_layer(&mut self, print: &Print<'_>, layer: &Layer, object_idx: usize) {
        let lslices: &[ExPolygon] = if is_support_layer(layer) { &[] } else { &layer.lslices };
        self.shared.init_layer_from(lslices, &|| LayerOf { print, layer, object_idx }.get_external_perimeter_width());
    }
}

impl GCode<'_> {
    /// AvoidCrossingPerimeters.cpp:1237-1311 `AvoidCrossingPerimeters::travel_to`. Plan travel, which avoids perimeter
    /// crossings by following the boundaries of the layer.
    pub(crate) fn avoid_crossing_perimeters_travel_to(&mut self, point: Point, could_be_wipe_disabled: &mut bool) -> Polyline {
        let Some(layer) = self.layer() else { return Polyline::from_points(vec![self.last_pos(), point]) };
        let mut planner = std::mem::take(&mut self.m_avoid_crossing_perimeters);
        let of = LayerOf { print: self.print, layer, object_idx: self.m_layer_object_idx };
        let travel = planner.shared.travel_to_ctx(&GCodeTravel { gcodegen: self, of }, &point, could_be_wipe_disabled);
        self.m_avoid_crossing_perimeters = planner;
        travel
    }
}
