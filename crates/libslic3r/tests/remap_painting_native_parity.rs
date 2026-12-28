//! `TriangleSelector::remap_painting` against OrcaSlicer's own: `tests/data/remap_painting_orca.json.gz` has painted
//! meshes as `slicer_cli-orcaslicer --export-3mf` writes them, before (`source`) and after (`target`) a simplify with
//! `--simplify-keep-paint`: the vertices, the faces and the paint string of each face.

use libslic3r::model::FacetsAnnotation;
use libslic3r::triangle_mesh::{indexed_triangle_set, ModelMesh, TriangleMesh, Vec3f, Vec3i};
use libslic3r::triangle_selector::TriangleSelector;
use serde_json::Value;

fn mesh(value: &Value) -> TriangleMesh {
    let mut its = indexed_triangle_set::default();
    for v in value["vertices"].as_array().unwrap() {
        its.vertices.push(Vec3f::new(v[0].as_f64().unwrap() as f32, v[1].as_f64().unwrap() as f32, v[2].as_f64().unwrap() as f32));
    }
    for f in value["faces"].as_array().unwrap() {
        its.indices.push(Vec3i::new(f[0].as_i64().unwrap() as i32, f[1].as_i64().unwrap() as i32, f[2].as_i64().unwrap() as i32));
    }
    ModelMesh::from_its(its).to_triangle_mesh()
}

#[test]
fn paint_is_carried_as_orcaslicer_carries_it() {
    use std::io::Read as _;
    let path = format!("{}/tests/data/remap_painting_orca.json.gz", env!("CARGO_MANIFEST_DIR"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).unwrap()).read_to_string(&mut text).unwrap();
    let cases: Value = serde_json::from_str(&text).unwrap();
    let mut wrong = Vec::new();
    for case in cases.as_array().unwrap() {
        for layer in ["color", "supports", "seam", "fuzzy_skin"] {
            let strings = |side: &str| -> Vec<String> { case[side]["paint"][layer].as_array().unwrap().iter().map(|s| s.as_str().unwrap().to_owned()).collect() };
            let mut source = FacetsAnnotation::default();
            for (i, paint) in strings("source").iter().enumerate().filter(|(_, paint)| !paint.is_empty()) {
                source.set_triangle_from_string(i as i32, paint);
            }
            let data = TriangleSelector::remap_painting(mesh(&case["source"]), &source.data, mesh(&case["target"]));
            let carried = FacetsAnnotation { data };
            let expected = strings("target");
            assert!(expected.iter().any(|paint| !paint.is_empty()));
            let differ = expected.iter().enumerate().filter(|(i, paint)| carried.get_triangle_as_string(*i as i32) != **paint).count();
            if differ > 0 {
                wrong.push(format!("{} {layer}: {differ} of {} triangles", case["name"], expected.len()));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}
