//! Snapmaker Orca's `Print::validate()` against the C++ at the pin: the refusal and the warning of a print with their
//! settings, and the hulls of the objects that would collide in a print by object (Print.cpp, GCode.cpp, Slicing.cpp).
//!
//! `tests/data/validate/validate.txt.gz` is the output of `gen.cpp` beside it, whose header describes its lines.
//!
//! SNAP_VALIDATE_VECTORS names another file to read, SNAP_VALIDATE_SHOW the number of wrong cases to print.

use libslic3r::config::*;
use libslic3r::geometry::geometry::Vec3d;
use libslic3r::geometry::Polygon;
use libslic3r::model::{Model, ModelObject, ModelVolumeType};
use libslic3r::print_base::{StringExceptionType, StringObjectException};
use libslic3r::print_config::config_def::{static_print_config_members, DynamicPrintConfig};
use libslic3r::triangle_mesh::make_cube;
use libslic3r_snapmaker::print::validate::{by_object_collisions, validate_model};
use std::io::Read;

fn read_vectors() -> String {
    if let Ok(path) = std::env::var("SNAP_VALIDATE_VECTORS") {
        return std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    }
    let path = format!("{}/tests/data/validate/validate.txt.gz", env!("CARGO_MANIFEST_DIR"));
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

fn numbers(text: &str) -> Vec<f64> {
    text.split_whitespace().map(|number| number.parse().expect("a number")).collect()
}

fn vec3(n: &[f64]) -> Vec3d {
    Vec3d::new(n[0], n[1], n[2])
}

/// The model and the full configuration of a case.
fn input_of(input: &[&str]) -> (Model, DynamicPrintConfig) {
    let mut config = DynamicPrintConfig::new();
    for (_, key) in static_print_config_members("FullPrintConfig") {
        config.option_mut(key, true).expect("an option");
    }
    let mut model = Model::new();
    for line in input {
        let (tag, rest) = line.split_once(' ').expect("a tag");
        if tag == "set" {
            set(&mut config, rest);
            continue;
        }
        if tag == "object" {
            let mut object = ModelObject::new_for_model();
            object.name = rest.to_string();
            model.add_object(object);
            continue;
        }
        let object = model.objects.last_mut().expect("an object");
        match tag {
            "ocfg" => {
                let mut values = object.config.get().clone();
                set(&mut values, rest);
                object.config.assign_config_data(&values);
            }
            "range" => {
                let n = numbers(rest);
                let mut values = DynamicPrintConfig::new();
                values.option_mut("layer_height", true).expect("an option");
                set(&mut values, &format!("layer_height {}", n[2]));
                object.layer_config_ranges.entry((n[0].into(), n[1].into())).or_default().assign_config_data(&values);
            }
            "profile" => {
                object.layer_height_profile.set(&numbers(rest));
            }
            "volume" => {
                let n = numbers(rest);
                let volume_type = match n[0] as i32 {
                    0 => ModelVolumeType::ModelPart,
                    2 => ModelVolumeType::ParameterModifier,
                    4 => ModelVolumeType::SupportEnforcer,
                    other => panic!("volume type {other}"),
                };
                let volume = object.add_volume_mesh(make_cube(n[4], n[5], n[6]), volume_type, false);
                volume.set_offset(&vec3(&n[1..]));
                if n[7] != 0. {
                    volume.supported_facets.set_triangle_from_string(0, "4");
                }
                volume.calculate_convex_hull();
            }
            "v" => {
                let volume = object.volumes.last_mut().expect("a volume");
                let mut values = volume.config.get().clone();
                set(&mut values, rest);
                volume.config.assign_config_data(&values);
            }
            "instance" => {
                let n = numbers(rest);
                let instance = object.add_instance();
                instance.set_offset(&vec3(&n));
                instance.set_rotation(&vec3(&n[3..]));
            }
            other => panic!("{other}"),
        }
    }
    (model, config)
}

/// The lines gen.cpp writes for what `Print::validate()` gives.
fn validated(input: &[&str], is_bbl_printer: bool) -> Vec<String> {
    let (model, config) = input_of(input);
    let mut warning = StringObjectException::default();
    let error = validate_model(&model, &config, is_bbl_printer, &mut warning);
    let mut out = Vec::new();
    let finding = |exception: &StringObjectException| {
        let opt_key = if exception.opt_key.is_empty() { "-" } else { &exception.opt_key };
        format!("{opt_key} {}", exception.string.replace('\n', "\\n"))
    };
    if !error.string.is_empty() {
        let r#type = match error.r#type {
            StringExceptionType::StringExceptFilamentNotMatchBedType => 1,
            StringExceptionType::StringExceptObjectCollisionInSeqPrint => 3,
            StringExceptionType::StringExceptObjectCollisionInLayerPrint => 4,
            _ => 0,
        };
        out.push(format!("error {} {}", r#type, finding(&error)));
        out.extend(error.params.iter().map(|param| format!("param {param}")));
    }
    if !warning.string.is_empty() {
        out.push(format!("warning {}", finding(&warning)));
    }
    if config.opt_serialize("print_sequence").expect("a value") == "by object" {
        let points = |polygon: &Polygon| polygon.points.iter().fold(String::new(), |line, point| format!("{line} {} {}", point.x, point.y));
        let collisions = by_object_collisions(&model, &config);
        out.extend(collisions.polygons.iter().map(|polygon| format!("polygon{}", points(polygon))));
        out.extend(collisions.height_polygons.iter().map(|(polygon, height)| format!("tall {height}{}", points(polygon))));
    }
    out
}

/// The lines without the order of the objects that are too tall, which the C++ takes from the addresses of their instances
/// (a map by pointer, Print.cpp:1364), and with the heights as numbers of the same text.
fn without_address_order<T: AsRef<str>>(lines: &[T]) -> Vec<String> {
    let mut out = Vec::new();
    let mut tall = Vec::new();
    for line in lines.iter().map(AsRef::as_ref) {
        if let Some((height, points)) = line.strip_prefix("tall ").and_then(|rest| rest.split_once(' ')) {
            tall.push(format!("tall {} {points}", height.parse::<f32>().expect("a height")));
        } else if line.starts_with("error 3 ") {
            let (mut too_tall, mut others): (Vec<&str>, Vec<&str>) =
                line.splitn(4, ' ').last().expect("a sentence").split("\\n").partition(|sentence| sentence.contains("is too tall"));
            too_tall.sort_unstable();
            others.append(&mut too_tall);
            out.push(format!("error 3 {}", others.join("\\n")));
        } else {
            out.push(line.to_string());
        }
    }
    tall.sort_unstable();
    out.append(&mut tall);
    out
}

#[test]
fn print_validate_like_the_cpp() {
    libslic3r_snapmaker::install().expect("install");
    let vectors = read_vectors();
    let show: usize = std::env::var("SNAP_VALIDATE_SHOW").ok().and_then(|n| n.parse().ok()).unwrap_or(10);
    let (mut cases, mut wrong) = (0, 0);
    let is_output = |line: &&str| ["error ", "param ", "warning ", "polygon", "tall ", "thrown "].iter().any(|tag| line.starts_with(tag));
    for case in vectors.split("end\n").filter(|case| !case.is_empty()) {
        let mut lines = case.lines();
        let what = lines.next().and_then(|line| line.strip_prefix("case ")).expect("a case");
        let (expected, input): (Vec<&str>, Vec<&str>) = lines.partition(is_output);
        let (expected, got) = (without_address_order(&expected), without_address_order(&validated(&input, what.ends_with('1'))));
        cases += 1;
        if got != expected {
            wrong += 1;
            if wrong <= show {
                println!("case {cases} {what}");
                for line in expected.iter().filter(|line| !got.contains(line)).take(4) {
                    println!("  C++  {line}");
                }
                for line in got.iter().filter(|line| !expected.contains(line)).take(4) {
                    println!("  Rust {line}");
                }
            }
        }
    }
    assert!(cases > 2000, "{cases} cases");
    assert_eq!(wrong, 0, "cases that differ, of {cases}");
}
