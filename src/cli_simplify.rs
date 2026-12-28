//! src/cli_simplify.cpp: the desktop's Simplify tool, headless, on the meshes of a run before its objects are placed.

use std::collections::BTreeSet;

use libslic3r::app_slice::emit_event;
use libslic3r::app_slice::run_steps::RunStepRefusal;
use libslic3r::model::{Model, ModelMesh, ModelVolume};
use serde_json::json;

use crate::cli_options::Simplify;
use crate::cli_engine_info::unknown_object_ids_refusal;

/// A detail level of the dialog, and the maximal quadric error it allows (GLGizmoSimplify.cpp 301-307 and 317-321).
pub(crate) struct DetailLevel {
    pub name: &'static str,
    pub max_error: f32,
}

/// `kDetailLevels` (cli_simplify.cpp 34-40)
pub(crate) const DETAIL_LEVELS: [DetailLevel; 5] = [
    DetailLevel { name: "extra-high", max_error: 1e-3 },
    DetailLevel { name: "high", max_error: 1e-2 },
    DetailLevel { name: "medium", max_error: 0.1 },
    DetailLevel { name: "low", max_error: 0.5 },
    DetailLevel { name: "extra-low", max_error: 1. },
];

/// cli_simplify.cpp 54-56 `wanted_count_by_ratio`
fn wanted_count_by_ratio(triangle_count: usize, decimate_ratio: f64) -> u32 {
    (triangle_count as f64 * (100. - decimate_ratio) / 100.).round() as u32
}

/// cli_simplify.cpp 62-65 `has_any_painting`
fn has_any_painting(volume: &ModelVolume) -> bool {
    !volume.mmu_segmentation_facets.is_empty() || !volume.supported_facets.is_empty() || !volume.seam_facets.is_empty() || !volume.fuzzy_skin_facets.is_empty()
}

/// cli_simplify.cpp 74-76 `modes_given`
fn modes_given(simplify: &Simplify) -> usize {
    usize::from(!simplify.level.is_empty()) + usize::from(simplify.ratio >= 0.) + usize::from(simplify.triangles >= 0)
}

/// cli_simplify.cpp 79-92 `simplify_keep_paint_refusal`: empty for an engine that carries paint onto a changed mesh.
pub(crate) fn simplify_keep_paint_refusal() -> &'static str {
    if crate::engine_choice::current().is_snapmaker() {
        "--simplify-keep-paint is not available in slicer_cli-snapmaker: its engine has no way to carry paint onto a changed mesh. Drop the flag to \
         simplify without the paint, or keep it with slicer_cli-orcaslicer (OrcaSlicer) for a file an Orca printer can take, or slicer_cli \
         (BambuStudio) for a Bambu Studio project"
    } else {
        ""
    }
}

/// cli_simplify.cpp 97-112 `simplify_flags_refusal`: what the flags of a run cannot ask for, before anything loads.
pub(crate) fn simplify_flags_refusal(simplify: &Simplify) -> Option<&'static str> {
    match modes_given(simplify) {
        0 if simplify.objects_given => Some("--simplify-objects needs --simplify, --simplify-ratio or --simplify-triangles"),
        0 if simplify.keep_paint => Some("--simplify-keep-paint needs --simplify, --simplify-ratio or --simplify-triangles"),
        0 => None,
        1 if simplify.keep_paint => Some(simplify_keep_paint_refusal()).filter(|why| !why.is_empty()),
        1 => None,
        _ => Some("--simplify, --simplify-ratio and --simplify-triangles are mutually exclusive; give one of them"),
    }
}

/// cli_simplify.cpp 114-241 `simplify_meshes`
pub(crate) fn simplify_meshes(simplify: &Simplify, model: &mut Model, known_object_ids: &BTreeSet<i32>) -> Result<(), RunStepRefusal> {
    if modes_given(simplify) == 0 {
        return Ok(());
    }
    // --simplify-objects: an id no object has is a mistake, not a no-op.
    let wanted: BTreeSet<i32> = simplify.objects.iter().copied().collect();
    let why = unknown_object_ids_refusal("--simplify-objects", &simplify.objects, known_object_ids);
    if !why.is_empty() {
        return Err(RunStepRefusal::new(libslic3r::utils::CLI_INVALID_PARAMS, why));
    }
    let level = DETAIL_LEVELS.iter().find(|level| level.name == simplify.level);
    let mode = if level.is_some() {
        "level"
    } else if simplify.ratio >= 0. {
        "ratio"
    } else {
        "triangles"
    };

    for object in &mut model.objects {
        if !wanted.is_empty() && !object.instances.iter().any(|instance| wanted.contains(&(instance.loaded_id as i32))) {
            continue;
        }
        let mut changed = false;
        for index in 0..object.volumes.len() {
            let volume = &object.volumes[index];
            // The dialog works on a model part; modifiers, supports and negative volumes are not offered.
            if !volume.is_model_part() {
                continue;
            }
            let before = volume.mesh().its.indices.len();
            // The count mode sets only the wanted count, the error mode only the maximal error.
            let mut count = 0u32;
            let mut max_error = f32::MAX;
            let mut event = json!({"event": "mesh_simplified", "object": object.name, "volume": volume.name, "mode": mode, "triangles_before": before});
            if let Some(level) = level {
                max_error = level.max_error;
                event["level"] = level.name.into();
            } else if simplify.ratio >= 0. {
                count = wanted_count_by_ratio(before, simplify.ratio);
                event["ratio"] = simplify.ratio.into();
                event["target_triangles"] = count.into();
            } else {
                count = simplify.triangles as u32;
                event["target_triangles"] = count.into();
            }
            let name = volume.name.clone();
            if level.is_none() && count as usize >= before {
                // The collapse returns at once (QuadricEdgeCollapse.cpp 173).
                event["tag"] = "SimplifySkipped".into();
                event["triangles_after"] = before.into();
                event["message"] = format!("'{name}' has {before} triangles, not more than the {count} asked for; left as it is").into();
                emit_event(&event);
                continue;
            }

            let mut its = volume.mesh().to_triangle_mesh();
            libslic3r::quadric_edge_collapse::its_quadric_edge_collapse(&mut its, count, &mut Some(max_error), None, None);
            let mesh = ModelMesh::from_triangle_mesh(&its);
            let after = mesh.its.indices.len();
            if after == before {
                // Nothing collapsed within the error bound: the part stays as it is, paint and all.
                event["tag"] = "SimplifySkipped".into();
                event["triangles_after"] = before.into();
                event["message"] = format!("'{name}' keeps its {before} triangles: nothing to collapse at this detail level; left as it is").into();
                emit_event(&event);
                continue;
            }

            // Apply as the dialog does (GLGizmoSimplify.cpp 609-700).
            let keep = simplify.keep_paint && has_any_painting(volume);
            if keep {
                carry_paint(object, index, mesh)?;
            } else {
                // Paint made for the old triangles means nothing on the new ones.
                let volume = &mut object.volumes[index];
                volume.reset_extra_facets();
                volume.set_mesh(mesh);
            }
            let volume = &mut object.volumes[index];
            volume.calculate_convex_hull();
            volume.invalidate_convex_hull_2d();
            volume.set_new_unique_id();
            changed = true;

            event["tag"] = "MeshSimplified".into();
            event["triangles_after"] = after.into();
            event["paint_kept"] = keep.into();
            event["message"] = format!("Simplified '{name}' from {before} to {after} triangles").into();
            emit_event(&event);
        }
        if changed {
            object.invalidate_bounding_box();
            object.ensure_on_bed(false);
        }
    }
    Ok(())
}

/// cli_simplify.cpp 184-213: the paint of part `index` carried onto its new mesh, as each engine's own tool does it.
fn carry_paint(object: &mut libslic3r::model::ModelObject, index: usize, mesh: ModelMesh) -> Result<(), RunStepRefusal> {
    let name = &object.volumes[index].name;
    if crate::engine_choice::current().name != "bambu" {
        // PARTIAL: OrcaSlicer's `save_painting` / `restore_painting` (Model.cpp, TriangleSelector) have no port yet.
        return Err(RunStepRefusal::new(
            libslic3r::utils::CLI_UNSUPPORTED_OPERATION,
            format!(
                "--simplify-keep-paint: '{name}' has paint, and slicer_cli-rust does not carry it onto a simplified mesh as OrcaSlicer does yet; \
                 use slicer_cli-orcaslicer for it"
            ),
        ));
    }
    let mut prepared = libslic3r::paint_reproject::PaintKeepPrepared::default();
    if !object.volumes[index].reproject_paint_keep(&mesh, &mut prepared, None, None, Some(&*object)) {
        return Err(RunStepRefusal::new(
            libslic3r::utils::CLI_UNSUPPORTED_OPERATION,
            format!("--simplify-keep-paint: the paint on '{name}' could not be carried onto the simplified mesh; drop the flag to simplify without it"),
        ));
    }
    prepared.mesh = mesh.its;
    object.volumes[index].commit_mesh_keep_paint(prepared);
    Ok(())
}

/// cli_simplify.cpp 243-263 `warn_large_meshes`: a single-part object of a million triangles or more
/// (`needs_simplify_suggestion`, GLGizmoSimplify.cpp 97-101).
pub(crate) fn warn_large_meshes(model: &Model) {
    const TRIANGLES_TO_SUGGEST_SIMPLIFY: usize = 1_000_000;
    for object in &model.objects {
        let [volume] = object.volumes.as_slice() else { continue };
        let triangles = volume.mesh().its.indices.len();
        if triangles < TRIANGLES_TO_SUGGEST_SIMPLIFY {
            continue;
        }
        emit_event(&json!({"event": "warning", "tag": "LargeMesh", "object": object.name, "triangle_count": triangles,
            "message": format!(
                "Processing model '{}' with more than 1M triangles could be slow. It is highly recommended to simplify the model: pass \
                 --simplify medium, or --simplify-ratio or --simplify-triangles for a chosen size",
                object.name
            ),
            "remedy_flags": ["--simplify", "--simplify-ratio", "--simplify-triangles"]}));
    }
}
