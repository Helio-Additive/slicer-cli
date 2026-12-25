//! The step `psSkirtBrim` of `Print::process` (Print.cpp:2609-2778) and `Print::_make_skirt` (2869-3059), on the
//! `Print` that `Print::apply` made, with the sliced layers in its objects.

use std::collections::{BTreeMap, HashMap};

use super::faithful::{getObjectExtruderMap, Print};
use crate::clipper::JoinType;
use crate::clipper_utils::cpp::{simplify_polygons, Offset, Union_};
use crate::config_access::ConfigAccess;
use crate::extrusion_entity::{
    ExtrusionEntity, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionPath, ExtrusionRole,
};
use crate::flow::{Flow, FlowError};
use crate::gcode::tool_ordering::{LayerTools, ToolOrdering};
use crate::geometry::{convex_hull_points, Point, Polygon};
use crate::libslic3r::{scaling_factor, EPSILON};
use crate::object_id::ObjectID;
use crate::print_config::enums::DraftShield;
use crate::shortest_path::ChainPrintObjectInstances;

/// libslic3r.h:63-64 `RESOLUTION` 0.0125 mm, scaled.
fn scaled_resolution() -> f64 {
    0.0125 / scaling_factor()
}

/// `float(scale_(v))`
fn scale_f(v: f64) -> f32 {
    (v / scaling_factor()) as f32
}

fn flow_error(error: FlowError) -> crate::Error {
    crate::Error::Slicing(match error {
        FlowError::InvalidArgument(text) => text,
        other => format!("{other:?}"),
    })
}

/// The skirt line `distance` around `hull`: the first polygon of the simplified offset (Print.cpp:2971-2978).
fn skirt_loop(hull: &Polygon, distance: f32) -> Option<Polygon> {
    let mut loops = hull.offset(distance, JoinType::jtRound, scale_f(0.1) as f64);
    // Geometry.cpp:58-71 `Geometry::simplify_polygons(loops, scale_(0.05), &loops)`
    for polygon in &mut loops {
        polygon.douglas_peucker(0.05 / scaling_factor());
    }
    simplify_polygons(&loops, false).into_iter().next()
}

/// The extrusion of a skirt line (Print.cpp:2980-2990). Its flow is overridden at G-code export time.
fn skirt_extrusion(line: &Polygon, flow: &Flow, height: f64) -> Result<ExtrusionEntityType, FlowError> {
    let mut path = ExtrusionPath::new(ExtrusionRole::Skirt);
    path.polyline = line.split_at_first_point();
    path.mm3_per_mm = flow.mm3_per_mm()? as f32 as f64;
    path.width = flow.width();
    path.height = height as f32 as f64;
    Ok(ExtrusionEntityType::Loop(ExtrusionLoop::from_path(path, ExtrusionLoopRole::SKIRT)))
}

/// Print.cpp:2869-3059 `void Print::_make_skirt()`
fn make_skirt(print: &mut Print) -> crate::Result<()> {
    // First off we need to decide how tall the skirt must be.
    // The skirt_height option from config is expressed in layers, but our object might have different layer heights, so
    // we need to find the print_z of the highest layer involved.
    let skirt_height = print.config().int("skirt_height").max(0) as usize;
    let mut skirt_height_z = 0.0f64;
    for object in &print.m_objects {
        let layers = object.m_layers.len();
        let skirt_layers = if print.has_infinite_skirt() { layers } else { skirt_height.min(layers) };
        if let Some(layer) = skirt_layers.checked_sub(1).and_then(|top| object.m_layers.get(top)) {
            skirt_height_z = skirt_height_z.max(layer.print_z);
        }
    }

    // Collect points from all layers contained in skirt height.
    let mut points: Vec<Point> = Vec::new();
    let mut object_convex_hulls: Vec<Polygon> = Vec::new();
    for object in &print.m_objects {
        let mut object_points: Vec<Point> = Vec::new();
        // Get object layers up to skirt_height_z. Collect the outer contour points only, ignore holes for the
        // calculation of the convex hull.
        for layer in object.m_layers.iter().take_while(|layer| layer.print_z <= skirt_height_z) {
            object_points.extend(layer.lslices.iter().flat_map(|expoly| &expoly.contour.points));
        }
        // Get support layers up to skirt_height_z.
        for layer in object.m_support_layers.iter().take_while(|layer| layer.layer.print_z <= skirt_height_z) {
            layer.support_fills.collect_points(&mut object_points);
        }
        // Repeat points for each object copy.
        for instance in object.instances() {
            points.extend(object_points.iter().map(|pt| *pt + instance.shift));
        }
        object_convex_hulls.push(convex_hull_points(object_points));
    }

    // Include the wipe tower.
    points.extend(print.first_layer_wipe_tower_corners(true));
    // Unless draft shield is enabled, include all brims as well.
    if print.config().int("draft_shield") == DraftShield::DsDisabled as i32 {
        points.extend_from_slice(&print.m_first_layer_convex_hull.points);
    }
    if points.len() < 3 {
        // At least three points required for a convex hull.
        return Ok(());
    }
    let convex_hull = convex_hull_points(points);

    // Skirt may be printed on several layers, having distinct layer heights,
    // but loops must be aligned so can't vary width/spacing
    let initial_layer_print_height = print.skirt_first_layer_height();
    let flow = print.skirt_flow().map_err(flow_error)?;
    let spacing = flow.spacing() as f32;

    // Number of skirt loops per skirt layer.
    let mut n_skirts = print.config().int("skirt_loops").max(0) as usize;
    if print.has_infinite_skirt() && n_skirts == 0 {
        n_skirts = 1;
    }

    // Initial offset of the brim inner edge from the object (possible with a support & raft).
    // The skirt will touch the brim if the brim is extruded.
    let skirt_distance = print.config().float("skirt_distance");
    let mut distance = scale_f(skirt_distance - (spacing / 2.) as f64);
    // Draw outlines from outside to inside. `Print::min_skirt_length` is 0 in every program: the skirt lenght is not
    // limited, extrude the skirt with the 1st extruder only.
    for _ in 0..n_skirts {
        // Offset the skirt outside.
        distance += scale_f(spacing as f64);
        // Generate the skirt centerline.
        let Some(line) = skirt_loop(&convex_hull, distance) else { break };
        print.m_skirt.entities.push(skirt_extrusion(&line, &flow, initial_layer_print_height).map_err(flow_error)?);
    }
    // Brims were generated inside out, reverse to print the outmost contour first.
    print.m_skirt.reverse();

    // Remember the outer edge of the last skirt line extruded as m_skirt_convex_hull.
    for polygon in convex_hull.offset(distance + 0.5 * scale_f(spacing as f64), JoinType::jtRound, scale_f(0.1) as f64) {
        print.m_skirt_convex_hull.extend(polygon.points);
    }

    // BBS: per-object skirt. Sequential (ByObject + multi-object) uses config skirt_loops/skirt_distance; otherwise one
    // loop at 1mm.
    let by_object = print.is_sequential_print() && print.config().boolean("skirt_per_object");
    let n_object_skirts = if by_object { (print.config().int("skirt_loops").max(0) as usize).max(1) } else { 1 };
    for (object_idx, hull) in object_convex_hulls.iter().enumerate() {
        let object = &print.m_objects[object_idx];
        let mut filament_id = match object.object_extruders(print).first() {
            Some(extruder) => extruder + 1,
            None => object.config().int("support_filament") as u32,
        };
        if by_object && print.uses_multiple_nozzle_diameters() && object.object_brim_filament > 0 {
            filament_id = object.object_brim_filament as u32;
        }
        let flow = if by_object {
            print.multi_diameter_skirt_flow_on_brim_layer(object, filament_id)
        } else {
            print.skirt_flow_for_object(object, filament_id)
        }
        .map_err(flow_error)?;
        let spacing = flow.spacing() as f32;
        let mut distance = if by_object { scale_f(skirt_distance - (spacing / 2.) as f64) } else { scale_f(1.0) };
        let mut skirt = ExtrusionEntityCollection::new();
        for i in 0..n_object_skirts {
            if by_object || i > 0 {
                distance += scale_f(spacing as f64);
            }
            let Some(line) = skirt_loop(hull, distance) else { break };
            skirt.entities.push(skirt_extrusion(&line, &flow, initial_layer_print_height).map_err(flow_error)?);
        }
        print.m_objects[object_idx].m_skirt.entities.extend(skirt.entities);
    }
    Ok(())
}

/// The tools of a layer of `ordering` that has `print_z`.
fn layer_tools_at(ordering: &ToolOrdering, print_z: f64) -> Option<&LayerTools> {
    ordering.layer_tools().iter().find(|tools| (tools.print_z - print_z).abs() < EPSILON)
}

/// Print.cpp:2689-2729: the 1-based filament of each object's brim, a mixed filament resolved to the component that
/// prints there.
fn object_extruder_map(print: &Print, orderings: &[ToolOrdering], sequential: bool) -> BTreeMap<ObjectID, u32> {
    let mut map = getObjectExtruderMap(print);
    for (object_idx, object) in print.m_objects.iter().enumerate() {
        let Some(filament) = map.get_mut(&object.id()).filter(|filament| **filament != 0) else { continue };
        let ordering = if sequential { orderings.get(object_idx) } else { orderings.first() };
        let Some(ordering) = ordering.filter(|ordering| !ordering.layer_tools().is_empty()) else { continue };
        // Multi-diameter brims may be printed above the first layer, resolve the slot where it is printed.
        // No matching layer leaves the slot unresolved rather than borrowing another layer's resolution.
        let tools = if print.uses_multiple_nozzle_diameters() && object.object_brim_filament > 0 && object.object_brim_print_z > EPSILON {
            layer_tools_at(ordering, object.object_brim_print_z)
        } else {
            ordering.layer_tools().first()
        };
        if let Some(resolved) = tools.and_then(|tools| tools.mixed_filament_resolution.get(&(*filament - 1))) {
            *filament = resolved + 1;
        }
    }
    map
}

/// `sort_remove_duplicates`
fn sorted(mut ids: Vec<u32>) -> Vec<u32> {
    ids.sort_unstable();
    ids.dedup();
    ids
}

/// Print.cpp:2640-2686: what the print keeps of the tool orderings. Gives the filaments of the first layer.
fn keep_used_filaments(print: &mut Print, orderings: &[ToolOrdering], sequential: bool, first_print_z: f64) -> Vec<u32> {
    if sequential {
        let printing = || orderings.iter().filter(|ordering| !ordering.layer_tools().is_empty());
        let first_layer = sorted(printing().flat_map(|ordering| ordering.first_layer_extruders()).collect());
        let used = sorted(printing().flat_map(|ordering| ordering.all_extruders().to_vec()).collect());
        print.set_slice_used_filaments(first_layer.clone(), used);
        print.set_slice_used_mixed_filaments(sorted(printing().flat_map(|ordering| ordering.used_mixed_filaments().to_vec()).collect()));
        print.set_slice_directly_used_filaments(sorted(
            printing().flat_map(|ordering| ordering.directly_used_filaments().to_vec()).collect(),
        ));
        return first_layer;
    }
    let Some(ordering) = orderings.first() else { return Vec::new() };
    print.set_slice_used_filaments(ordering.first_layer_extruders(), ordering.all_extruders().to_vec());
    print.set_slice_used_mixed_filaments(ordering.used_mixed_filaments().to_vec());
    print.set_slice_directly_used_filaments(ordering.directly_used_filaments().to_vec());
    ordering.tools_for_layer(first_print_z).extruders.clone()
}

/// Print.cpp:2609-2778, the step `psSkirtBrim`. `orderings` is the print's tool ordering with the custom G-codes assigned,
/// or the one of each object in a print by object.
pub(super) fn make_skirt_and_brim(print: &mut Print, orderings: &[ToolOrdering]) -> crate::Result<()> {
    print.m_skirt.entities.clear();
    print.m_skirt_convex_hull.clear();
    print.m_first_layer_convex_hull.points.clear();
    for object in &mut print.m_objects {
        object.m_skirt.entities.clear();
    }

    let draft_shield = print.config().int("draft_shield") != DraftShield::DsDisabled as i32;
    if print.has_skirt() && draft_shield {
        // In case that draft shield is active, generate skirt first so brim
        // can be trimmed to make room for it.
        make_skirt(print)?;
    }

    //BBS: get the objects' indices when GCodes are generated
    let first_print_z = {
        let layers = crate::g_code::do_export::collect_layers_to_print(print, super::faithful::PrintStep::psSkirtBrim as i32).map_err(|message| {
            crate::Error::Process(crate::app_slice::ExportSlicingError { kind: crate::app_slice::ExportSlicingError::SLICING_ERROR, message })
        })?;
        layers.first().map_or(0., |(print_z, _)| *print_z)
    };
    let sequential = print.is_sequential_print();
    let mut print_extruders = keep_used_filaments(print, orderings, sequential, first_print_z);

    let object_extruder_map = object_extruder_map(print, orderings, sequential);
    let mut obj_print_vec: Vec<(ObjectID, u32)> = Vec::new();
    for instance in print.chain_print_object_instances() {
        let id = print.m_objects[crate::g_code::process_layer::instance_at(print, instance).0].id();
        if let (false, Some(filament)) = (obj_print_vec.iter().any(|(seen, _)| *seen == id), object_extruder_map.get(&id)) {
            obj_print_vec.push((id, *filament));
        }
    }
    // BBS multi-diameter: the brim generator only visits objects whose brim filament is listed here, but a
    // coarse brim filament is not printed on the first grid layer. Append it behind the first-layer ones.
    if print.uses_multiple_nozzle_diameters() {
        for (_, filament) in &obj_print_vec {
            if *filament > 0 && !print_extruders.contains(&(filament - 1)) {
                print_extruders.push(filament - 1);
            }
        }
    }

    // BBS: m_brimMap and m_supportBrimMap are used instead of m_brim to generate brim of objs and supports seperately
    print.m_brimMap.clear();
    print.m_supportBrimMap.clear();
    print.m_first_layer_convex_hull.points.clear(); // BBS: plate offset is contained in this convexhull
    if print.has_brim() {
        let mut islands_area: Vec<Polygon> = Vec::new();
        let (mut brims, mut support_brims) = (BTreeMap::new(), BTreeMap::new());
        let (extruder_params, speed_map) = crate::brim::live::brim_parameters(print.full_print_config(), print.config());
        crate::engine::engine()
            .make_brim(
                print,
                &mut islands_area,
                &mut brims,
                &mut support_brims,
                &obj_print_vec,
                &print_extruders,
                &extruder_params,
                &speed_map,
            )
            .map_err(flow_error)?;
        let index_of: HashMap<ObjectID, usize> = print.m_objects.iter().enumerate().map(|(idx, object)| (object.id(), idx)).collect();
        let by_index = |brims: BTreeMap<ObjectID, ExtrusionEntityCollection>| {
            brims.into_iter().filter_map(|(id, brim)| index_of.get(&id).map(|idx| (*idx, brim))).collect()
        };
        print.m_brimMap = by_index(brims);
        print.m_supportBrimMap = by_index(support_brims);
        for polygon in islands_area.iter_mut().filter(|polygon| !polygon.points.is_empty()) {
            polygon.douglas_peucker(scaled_resolution());
        }
        for polygon in print.first_layer_islands().as_slice().union_(islands_area.as_slice()) {
            print.m_first_layer_convex_hull.points.extend(polygon.points);
        }
    }

    if print.has_skirt() && !draft_shield {
        // In case that draft shield is NOT active, generate skirt now.
        // It will be placed around the brim, so brim has to be ready.
        make_skirt(print)?;
    }
    print.finalize_first_layer_convex_hull();
    Ok(())
}
