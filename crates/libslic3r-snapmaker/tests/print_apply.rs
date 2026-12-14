//! Snapmaker Orca's `Print::apply()` in parts, against the C++ at the pin: the differences of two configurations with
//! the filaments' overrides of the retraction, the configuration of an object, and the regions of an object's parts,
//! modifiers and painted filaments with their configurations (PrintApply.cpp, PrintObject.cpp).
//!
//! `tests/data/print_apply/print_apply.txt.gz` is the output of `gen.cpp` beside it, whose header describes its lines.
//!
//! SNAP_PRINT_APPLY_VECTORS names another file to read.

use libslic3r::config::*;
use libslic3r::geometry::geometry::{Transform3d, Vec3d};
use libslic3r::model::{Model, ModelObject, ModelVolumeType};
use libslic3r::print::faithful::{static_config_defaults, PrintRegionPtr};
use libslic3r::print_apply::{generate_print_object_regions, object_config_from_model_object, LayerRanges};
use libslic3r::print_config::config_def::{static_print_config_members, DynamicPrintConfig};
use libslic3r::triangle_mesh::make_cube;
use libslic3r_snapmaker::print_apply::{full_print_config_diffs, print_config_diffs};
use std::io::Read;

fn read_vectors() -> String {
    if let Ok(path) = std::env::var("SNAP_PRINT_APPLY_VECTORS") {
        return std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    }
    let path = format!("{}/tests/data/print_apply/print_apply.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

/// `<key> <value>`
fn set(config: &mut DynamicPrintConfig, option: &str) {
    let (key, value) = option.split_once(' ').expect("a key and a value");
    config.set_deserialize_strict(key, value, false).unwrap_or_else(|e| panic!("{option}: {e}"));
}

fn keys_line(tag: &str, keys: &[String]) -> String {
    keys.iter().fold(tag.to_string(), |line, key| line + " " + key)
}

fn numbers(text: &str) -> Vec<f64> {
    text.split_whitespace().map(|number| number.parse().expect("a number")).collect()
}

/// `printf("%g")` of the heights of the vectors.
fn height(z: f64) -> String {
    if z == f64::MAX { "1.79769e+308".to_string() } else { z.to_string() }
}

/// gen.cpp `diffs`
fn diffs(plate: &str, input: &[&str]) -> Vec<String> {
    let plate_index: usize = plate.parse().expect("a plate");
    let mut current = DynamicPrintConfig::new();
    for (_, key) in static_print_config_members("FullPrintConfig") {
        current.option_mut(key, true).expect("an option");
    }
    let mut full = current.clone();
    for line in input {
        match line.split_once(' ').expect("a tag") {
            ("cur", option) => set(&mut current, option),
            ("new", option) => set(&mut full, option),
            (other, _) => panic!("{other}"),
        }
    }
    let mut config = static_config_defaults("PrintConfig");
    let keys = config.keys();
    config.apply_only(&current, &keys, true).expect("apply");
    let mut overrides = DynamicPrintConfig::new();
    let print_diff = print_config_diffs(&config, &full, &mut overrides, plate_index).expect("print_config_diffs");
    let mut out = vec![keys_line("print", &print_diff)];
    for key in overrides.keys() {
        out.push(format!("override {key} {}", overrides.opt_serialize(&key).expect("a value")));
    }
    out.push(keys_line("full", &full_print_config_diffs(&current, &full, plate_index).expect("full_print_config_diffs")));
    out
}

/// gen.cpp `regions`
fn regions(what: &str, input: &[&str]) -> Vec<String> {
    let parameters = numbers(what);
    let (filaments, fuzzy, xy) = (parameters[0] as usize, parameters[1] != 0., parameters[2] as f32);
    let painted: Vec<u32> = parameters[3..].iter().map(|&filament| filament as u32).collect();

    let mut default_region_config = static_config_defaults("PrintRegionConfig");
    let mut model = Model::new();
    let mut object = ModelObject::new_for_model();
    let (mut object_values, mut material_values) = (DynamicPrintConfig::new(), DynamicPrintConfig::new());
    let mut range = None;
    for line in input {
        let (tag, rest) = line.split_once(' ').expect("a tag");
        match tag {
            "default" => set(&mut default_region_config, rest),
            "object" => set(&mut object_values, rest),
            "material" => set(&mut material_values, rest),
            "range" => {
                let z = numbers(rest);
                let key = (z[0].into(), z[1].into());
                object.layer_config_ranges.insert(key, Default::default());
                range = Some(key);
            }
            "r" => {
                let config = object.layer_config_ranges.get_mut(&range.expect("a range")).expect("a range");
                let mut values = config.get().clone();
                set(&mut values, rest);
                config.assign_config_data(&values);
            }
            "volume" => {
                let n = numbers(rest);
                let types = [ModelVolumeType::ModelPart, ModelVolumeType::NegativeVolume, ModelVolumeType::ParameterModifier, ModelVolumeType::SupportBlocker];
                let volume = object.add_volume_mesh(make_cube(n[4], n[5], n[6]), types[n[0] as usize], false);
                volume.set_offset(&Vec3d::new(n[1], n[2], n[3]));
                if n[7] != 0. {
                    volume.mmu_segmentation_facets.set_triangle_from_string(0, "8");
                }
                if n[8] != 0. {
                    volume.set_material_id("m".to_string(), &mut model.materials);
                }
            }
            "v" => {
                let volume = object.volumes.last_mut().expect("a volume");
                let mut values = volume.config.get().clone();
                set(&mut values, rest);
                volume.config.assign_config_data(&values);
            }
            other => panic!("{other}"),
        }
    }
    object.config.assign_config_data(&object_values);
    model.add_material("m").config.assign_config_data(&material_values);

    let mut out = Vec::new();
    let mut write_changes = |tag: &str, config: &DynamicPrintConfig, defaults: &DynamicPrintConfig, out: &mut Vec<String>| {
        for key in config.keys() {
            let opt = config.option(&key).expect("a key of the configuration");
            if defaults.option(&key).is_none_or(|default| opt.operator_ne(default).expect("of the same type")) {
                out.push(format!("{tag} {key} {}", config.opt_serialize(&key).expect("a value")));
            }
        }
    };
    let object_defaults = static_config_defaults("PrintObjectConfig");
    write_changes("o", &object_config_from_model_object(&object_defaults, &object, filaments, &mut Vec::new()), &object_defaults, &mut out);

    let identity = Transform3d::identity();
    let made = generate_print_object_regions(
        None,
        &object,
        Some(&model),
        &LayerRanges::new(&object.layer_config_ranges),
        &default_region_config,
        &identity,
        filaments,
        xy,
        &painted,
        &mut Vec::new(),
        fuzzy,
        &[],
    );
    let made = made.borrow();
    for region in &made.all_regions {
        let region = region.borrow();
        out.push(format!("region {}", region.print_object_region_id()));
        write_changes("c", region.config(), &default_region_config, &mut out);
    }
    let id = |region: &Option<PrintRegionPtr>| region.as_ref().map_or(-1, |region| region.borrow().print_object_region_id());
    for layers in &made.layer_ranges {
        out.push(format!("layers {} {}", height(layers.layer_height_range.0), height(layers.layer_height_range.1)));
        for region in &layers.volume_regions {
            out.push(format!("vr {} {} {}", region.model_volume.expect("a volume"), region.parent, id(&region.region)));
        }
        for region in &layers.painted_regions {
            out.push(format!("pr {} {} {}", region.extruder_id, region.parent, id(&region.region)));
        }
        for region in &layers.fuzzy_skin_painted_regions {
            out.push(format!("fr {} {} {}", region.parent_type.clone() as i32, region.parent, id(&region.region)));
        }
    }
    out
}

#[test]
fn print_apply_like_the_cpp() {
    libslic3r_snapmaker::install().expect("install");
    let vectors = read_vectors();
    let (mut cases, mut wrong) = (0, 0);
    let is_input = |line: &&str| ["cur ", "new ", "default ", "object ", "material ", "range ", "r ", "volume ", "v "].iter().any(|tag| line.starts_with(tag));
    for case in vectors.split("end\n").filter(|case| !case.is_empty()) {
        let mut lines = case.lines();
        let what = lines.next().and_then(|line| line.strip_prefix("case ")).expect("a case");
        let (input, expected): (Vec<&str>, Vec<&str>) = lines.partition(is_input);
        let (kind, parameters) = what.split_once(' ').expect("the parameters");
        let got = if kind == "diffs" { diffs(parameters, &input) } else { regions(parameters, &input) };
        cases += 1;
        if got != expected {
            wrong += 1;
            if wrong <= 10 {
                println!("case {cases} {what}");
                for line in expected.iter().filter(|line| !got.iter().any(|g| g == *line)).take(8) {
                    println!("  C++  {line}");
                }
                for line in got.iter().filter(|line| !expected.contains(&line.as_str())).take(8) {
                    println!("  Rust {line}");
                }
            }
        }
    }
    assert!(cases > 1000, "{cases} cases");
    assert_eq!(wrong, 0, "cases that differ, of {cases}");
}
