//! Snapmaker Orca's `GCode/RetractWhenCrossingPerimeters.cpp`.

use crate::print::scaled_epsilon;
use libslic3r::aabb_tree_lines::tree2d;
use libslic3r::clipper_utils;
use libslic3r::geometry::{get_extents_expoly, ExPolygon, Polyline};
use libslic3r::layer::Layer;

/// RetractWhenCrossingPerimeters.hpp `class RetractWhenCrossingPerimeters`
#[derive(Default)]
pub struct RetractWhenCrossingPerimeters<'a> {
    /// Last object layer visited, for which a cache of internal islands was created.
    m_layer: Option<&'a Layer>,
    /// Internal islands only, referencing data owned by m_layer->regions()->surfaces().
    m_internal_islands: Vec<&'a ExPolygon>,
    /// Search structure over internal islands.
    m_aabbtree_internal_islands: tree2d::Tree,
}

impl<'a> RetractWhenCrossingPerimeters<'a> {
    /// RetractWhenCrossingPerimeters.cpp:10-52
    pub fn travel_inside_internal_regions(&mut self, layer: &'a Layer, travel: &Polyline) -> bool {
        if !self.m_layer.is_some_and(|cached| std::ptr::eq(cached, layer)) {
            // Update cache.
            self.m_layer = Some(layer);
            // Collect expolygons of internal slices.
            self.m_internal_islands = layer
                .regions()
                .iter()
                .flat_map(|layerm| &layerm.get_slices().surfaces)
                .filter(|surface| surface.is_internal())
                .map(|surface| &surface.expolygon)
                .collect();
            // Calculate bounding boxes of internal slices.
            let mut bboxes: Vec<tree2d::BoundingBoxWrapper> =
                self.m_internal_islands.iter().enumerate().map(|(i, island)| tree2d::BoundingBoxWrapper::new(i, &get_extents_expoly(island))).collect();
            // Build AABB tree over bounding boxes of internal slices.
            self.m_aabbtree_internal_islands.clear();
            self.m_aabbtree_internal_islands.build_modify_input(&mut bboxes);
        }

        let mut bbox_travel = travel.bounding_box();
        let bbox_travel_eigen = tree2d::BoundingBox {
            min: [bbox_travel.min.x as f64, bbox_travel.min.y as f64],
            max: [bbox_travel.max.x as f64, bbox_travel.max.y as f64],
        };
        bbox_travel.expand(scaled_epsilon() as i64);
        let islands = &self.m_internal_islands;
        let mut inside = false;
        tree2d::traverse(
            &self.m_aabbtree_internal_islands,
            |node: &tree2d::Node| bbox_travel_eigen.intersects(&node.bbox),
            |node: &tree2d::Node| {
                let clipped = clipper_utils::clip_clipper_polygons_with_subject_bbox_expolygon(islands[node.idx], &bbox_travel, false);
                if clipper_utils::diff_pl_clib(std::slice::from_ref(travel), &clipped).is_empty() {
                    // Travel path is completely inside an "internal" island. Don't retract.
                    inside = true;
                    // Stop traversal.
                    return false;
                }
                // Continue traversal.
                true
            },
        );
        inside
    }
}
