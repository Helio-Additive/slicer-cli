//! Format/3mf.cpp `store_3mf` and `load_3mf` against the pin (tests/data/three_mf_store: gen.cpp builds a Model of two
//! objects (one of two instances, one with a modifier), object and volume settings and a three-key print config,
//! stores it with the pin's store_3mf, prints every archive entry, then loads that file with the pin's load_3mf and
//! prints what comes back). The port stores the same Model: every entry's text must equal the pin's, except the
//! two dates of the model file's metadata. The port loads the pin's own pin.3mf: the config, objects, instances and
//! volumes must equal what the pin printed (the source file name is the path each was given).
//! R1045: format/three_mf.rs's store and load sides are ported onto the live Model (ModelObject::volumes,
//! ModelVolume::source, ModelConfig).

use libslic3r::config::{ConfigBase, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
use libslic3r::format::three_mf::{load_3mf, store_3mf};
use libslic3r::geometry::geometry::{Transform3d, Vec3d};
use libslic3r::model::{Model, ModelConfig, ModelVolumeType};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::triangle_mesh::{its_make_cube, ModelMesh, Vec3f};
use std::io::Read;

fn data_dir() -> String {
    format!("{}/tests/data/three_mf_store", env!("CARGO_MANIFEST_DIR"))
}

fn box_its(sx: f64, sy: f64, sz: f64, ox: f32, oy: f32, oz: f32) -> indexed_triangle_set {
    let mut its = its_make_cube(sx, sy, sz);
    for v in &mut its.vertices {
        *v += Vec3f::new(ox, oy, oz);
    }
    its
}

fn matrix(tag: &str, t: &Transform3d) -> String {
    let mut s = tag.to_string();
    for r in 0..3 {
        for c in 0..4 {
            s.push_str(&format!(" {}", g17(t[(r, c)])));
        }
    }
    s
}

/// printf("%.17g"): 17 significant digits, fixed notation for exponents -4..16, trailing zeros dropped.
fn g17(v: f64) -> String {
    if v == 0.0 {
        return if v.is_sign_negative() { "-0".into() } else { "0".into() };
    }
    let sci = format!("{:.16e}", v);
    let (mantissa, exp) = sci.split_once('e').unwrap();
    let exp: i32 = exp.parse().unwrap();
    let strip = |s: String| if s.contains('.') { s.trim_end_matches('0').trim_end_matches('.').to_owned() } else { s };
    if exp < -4 || exp >= 17 {
        format!("{}e{}{:02}", strip(mantissa.to_owned()), if exp < 0 { '-' } else { '+' }, exp.abs())
    } else {
        strip(format!("{:.*}", (16 - exp).max(0) as usize, v))
    }
}

fn config_line(tag: &str, config: &ModelConfig) -> String {
    let mut keys = config.keys();
    keys.sort();
    let mut s = format!("{} {}", tag, keys.len());
    for key in &keys {
        s.push_str(&format!(" {}={}", key, config.option(key).and_then(|o| o.serialize().ok()).unwrap_or_default()));
    }
    s
}

fn build_model() -> (Model, DynamicPrintConfig) {
    let mut subs = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
    let mut model = Model::new();
    {
        let ob = model.add_object_new();
        ob.name = "box".into();
        ob.input_file = "box.stl".into();
        ob.config.set_deserialize("layer_height", "0.12", &mut subs, false).unwrap();
        let v = ob.add_volume_mesh(ModelMesh::from_its(box_its(10.0, 20.0, 30.0, 5.0, -3.0, 2.0)), ModelVolumeType::ModelPart, true);
        v.name = "box_v".into();
        v.config.set_deserialize("wall_loops", "3", &mut subs, false).unwrap();
        let i0 = ob.add_instance();
        i0.set_offset(&Vec3d::new(20.0, 30.0, 15.0));
        i0.set_rotation(&Vec3d::new(0.0, 0.0, 0.5));
        ob.add_instance().set_offset(&Vec3d::new(-40.0, 10.0, 15.0));
        // R1046: a layer height profile and two layer config ranges.
        ob.layer_height_profile.set(&[0.0, 0.2, 10.0, 0.3, 30.0, 0.2]);
        let key = |a: f64, b: f64| (ordered_float::OrderedFloat(a), ordered_float::OrderedFloat(b));
        let r0 = ob.layer_config_ranges.entry(key(2.0, 5.5)).or_default();
        r0.set_deserialize("layer_height", "0.1", &mut subs, false).unwrap();
        r0.set_deserialize("wall_loops", "3", &mut subs, false).unwrap();
        let r1 = ob.layer_config_ranges.entry(key(10.25, 12.125)).or_default();
        r1.set_deserialize("sparse_infill_density", "30%", &mut subs, false).unwrap();
    }
    {
        let ob = model.add_object_new();
        ob.name = "two".into();
        ob.add_volume_mesh(ModelMesh::from_its(box_its(4.0, 4.0, 4.0, 0.0, 0.0, 0.0)), ModelVolumeType::ModelPart, true).name =
            "part".into();
        let m = ob.add_volume_mesh(ModelMesh::from_its(box_its(2.0, 3.0, 1.0, 1.0, 1.0, 1.0)), ModelVolumeType::ParameterModifier, true);
        m.name = "modifier".into();
        m.set_offset(&Vec3d::new(1.5, -0.5, 0.25));
        m.config.set_deserialize("sparse_infill_density", "40%", &mut subs, false).unwrap();
        ob.add_instance().set_offset(&Vec3d::new(60.0, 60.0, 2.0));
    }
    let mut config = DynamicPrintConfig::new();
    config.set_deserialize_strict("layer_height", "0.2", false).unwrap();
    config.set_deserialize_strict("wall_loops", "2", false).unwrap();
    config.set_deserialize_strict("filament_colour", "#FF0000;#00FF00", false).unwrap();
    (model, config)
}

fn pin_lines() -> Vec<String> {
    std::fs::read_to_string(format!("{}/vectors.txt", data_dir())).expect("vectors").lines().map(str::to_owned).collect()
}

fn unhex(s: &str) -> Vec<u8> {
    if s == "-" {
        return Vec::new();
    }
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
}

/// The model file's two dates are the day it was written.
fn without_dates(text: &str) -> String {
    text.lines()
        .filter(|l| !l.contains("<metadata name=\"CreationDate\">") && !l.contains("<metadata name=\"ModificationDate\">"))
        .collect::<Vec<_>>()
        .join("\n")
}

#[test]
fn store_3mf_writes_the_pins_entries() {
    let (model, config) = build_model();
    let dir = tempfile::tempdir().unwrap();
    // The file's stem is the model file's Title and Description.
    let path = dir.path().join("pin.3mf");
    assert!(store_3mf(path.to_str().unwrap(), &model, Some(&config), false, None, true));
    let mut archive = zip::ZipArchive::new(std::fs::File::open(&path).unwrap()).unwrap();
    let mut ours: Vec<(String, String)> = Vec::new();
    for k in 0..archive.len() {
        let mut entry = archive.by_index(k).unwrap();
        let mut text = String::new();
        entry.read_to_string(&mut text).unwrap();
        ours.push((entry.name().to_owned(), text));
    }
    let pin: Vec<(String, String)> = pin_lines()
        .iter()
        .filter_map(|l| l.strip_prefix("entry "))
        .map(|rest| {
            let (name, hex) = rest.split_once(' ').unwrap();
            (name.to_owned(), String::from_utf8(unhex(hex)).unwrap())
        })
        .collect();
    assert_eq!(pin.len(), 7);
    assert_eq!(ours.iter().map(|(n, _)| n.as_str()).collect::<Vec<_>>(), pin.iter().map(|(n, _)| n.as_str()).collect::<Vec<_>>());
    for ((name, text), (_, want)) in ours.iter().zip(&pin) {
        assert_eq!(without_dates(text), without_dates(want), "{name}");
    }
}

#[test]
fn load_3mf_reads_the_pins_file_as_the_pin() {
    let path = format!("{}/pin.3mf", data_dir());
    let mut model = Model::new();
    // The pin's 3mf.cpp 791-794 has the print config read commented out, so nothing reaches the config: "config 0".
    let mut config = DynamicPrintConfig::new();
    let mut subs = libslic3r::format::bbs_3mf::ConfigSubstitutionContext::new();
    let ok = load_3mf(&path, &mut config, &mut subs, &mut model, false).expect("load_3mf");
    let mut out = vec![format!("load {} objects {}", ok as i32, model.objects.len())];
    out.push("config 0".to_owned());
    for ob in &model.objects {
        out.push(format!("object {} volumes {} instances {}", ob.name, ob.volumes.len(), ob.instances.len()));
        out.push(config_line("object_config", &ob.config));
        for inst in &ob.instances {
            out.push(matrix("instance", &inst.get_matrix(false, false, false, false)));
        }
        for v in &ob.volumes {
            let mesh = v.mesh();
            let bb = mesh.bounding_box();
            out.push(format!(
                "volume {} type {} facets {} vertices {} bbox {} {} {} {} {} {}",
                v.name,
                v.type_() as i32,
                mesh.facets_count(),
                mesh.its.vertices.len(),
                g17(bb.min.x),
                g17(bb.min.y),
                g17(bb.min.z),
                g17(bb.max.x),
                g17(bb.max.y),
                g17(bb.max.z)
            ));
            out.push(config_line("volume_config", &v.config));
            out.push(matrix("volume_matrix", &v.get_matrix(false, false, false, false)));
            let file = if v.source.input_file.is_empty() { "-".to_owned() } else { v.source.input_file.replace(&path, "./pin.3mf") };
            out.push(format!(
                "source {} {} {} {} {} {}",
                file,
                v.source.object_idx,
                v.source.volume_idx,
                g17(v.source.mesh_offset.x),
                g17(v.source.mesh_offset.y),
                g17(v.source.mesh_offset.z)
            ));
        }
    }
    let pin: Vec<String> =
        pin_lines().into_iter().skip_while(|l| !l.starts_with("load ")).take_while(|l| !l.starts_with("legacy ")).collect();
    assert_eq!(out, pin);
}

/// 3mf.cpp 3244-3253 `handle_legacy_project_loaded`, run by load_3mf on the config it is given: brim_object_gap takes
/// elefant_foot_compensation's value when the config has no brim_object_gap.
#[test]
fn load_3mf_converts_the_legacy_brim_gap_as_the_pin() {
    let path = format!("{}/pin.3mf", data_dir());
    let mut out = Vec::new();
    for with_gap in 0..2 {
        let mut legacy = DynamicPrintConfig::new();
        legacy.set_deserialize_strict("elefant_foot_compensation", "0.15", false).unwrap();
        if with_gap == 1 {
            legacy.set_deserialize_strict("brim_object_gap", "0.3", false).unwrap();
        }
        let mut again = Model::new();
        let mut subs = libslic3r::format::bbs_3mf::ConfigSubstitutionContext::new();
        load_3mf(&path, &mut legacy, &mut subs, &mut again, false).expect("load_3mf");
        let mut keys = legacy.keys();
        keys.sort();
        let mut line = format!("legacy {}", with_gap);
        for key in &keys {
            line.push_str(&format!(" {}={}", key, legacy.opt_serialize(key).unwrap()));
        }
        out.push(line);
    }
    let pin: Vec<String> = pin_lines().into_iter().filter(|l| l.starts_with("legacy ")).collect();
    assert_eq!(out, pin);
}
