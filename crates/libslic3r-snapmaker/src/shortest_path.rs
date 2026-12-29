//! ShortestPath.cpp: what Snapmaker Orca does differently. The chaining itself is the shared one.

use ::libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionPath};

/// `extrusion_entity_has_endpoints()` (ShortestPath.cpp:19-42): an entity with an empty path at one of its ends cannot be
/// chained.
pub fn extrusion_entity_has_endpoints(entity: &ExtrusionEntityType) -> bool {
    let paths_have_endpoints = |paths: &[ExtrusionPath]| {
        !paths.is_empty() && !paths[0].polyline.points.is_empty() && !paths[paths.len() - 1].polyline.points.is_empty()
    };

    match entity {
        ExtrusionEntityType::Collection(collection) => {
            !collection.entities.is_empty()
                && extrusion_entity_has_endpoints(&collection.entities[0])
                && extrusion_entity_has_endpoints(&collection.entities[collection.entities.len() - 1])
        }
        ExtrusionEntityType::Path(path) => !path.polyline.points.is_empty(),
        ExtrusionEntityType::MultiPath(multipath) => paths_have_endpoints(&multipath.paths),
        ExtrusionEntityType::Loop(r#loop) => paths_have_endpoints(&r#loop.paths),
    }
}
