//! OrcaSlicer's GCode/GCodeStatistics.cpp: the statistics of a plate's G-code as JSON, in seconds, millimeters and grams, of
//! `--export-statistics`. The front end writes the file.

use super::g_code_processor::{ExtrusionRole, GCodeProcessorResult, ObjectMass, DEFAULT_FILAMENT_DENSITY, NORMAL};
use crate::libslic3r_version::{SLIC3R_APP_NAME, SOFTFEVER_VERSION};
use libslic3r::gcode::g_code_processor::EMoveType;
use serde_json::Value;
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// `nlohmann::ordered_json`: the keys of an object stay in the order they are given.
enum Json {
    Value(Value),
    Array(Vec<Json>),
    Object(Vec<(&'static str, Json)>),
}

impl<T: Into<Value>> From<T> for Json {
    fn from(value: T) -> Self {
        Json::Value(value.into())
    }
}

impl Json {
    /// `dump(2)`
    fn dump(&self, indent: usize, out: &mut String) {
        let mut lines = |open: char, close: char, items: &mut dyn Iterator<Item = (Option<&str>, &Json)>| {
            out.push(open);
            let mut empty = true;
            for (key, item) in items {
                out.push_str(if empty { "\n" } else { ",\n" });
                empty = false;
                out.push_str(&" ".repeat(indent + 2));
                if let Some(key) = key {
                    out.push_str(&libslic3r::app_slice::json_dump(&Value::from(key)));
                    out.push_str(": ");
                }
                item.dump(indent + 2, out);
            }
            if !empty {
                out.push('\n');
                out.push_str(&" ".repeat(indent));
            }
            out.push(close);
        };
        match self {
            Json::Value(value) => out.push_str(&libslic3r::app_slice::json_dump(value)),
            Json::Array(items) => lines('[', ']', &mut items.iter().map(|item| (None, item))),
            Json::Object(items) => lines('{', '}', &mut items.iter().map(|(key, item)| (Some(*key), item))),
        }
    }
}

/// Lines 28-32
fn rounded(value: f64, decimals: i32) -> f64 {
    let scale = 10f64.powi(decimals);
    (value * scale).round() / scale
}

/// Lines 34-41: as the object masses weigh it, at the default density for a filament without one.
fn weight_of(result: &GCodeProcessorResult, filament: usize, volume: f64) -> f64 {
    let density = result.filament_densities.get(filament).copied().filter(|density| *density > 0.0).unwrap_or(DEFAULT_FILAMENT_DENSITY);
    // mm³ at g/cm³ weigh mg.
    0.001 * volume * f64::from(density)
}

/// Lines 43-57 `struct Usage`
#[derive(Default, Clone, Copy)]
struct Usage {
    time: f64,
    volume: f64,
    weight: f64,
}

impl Usage {
    fn add(&mut self, other: &Usage) {
        self.time += other.time;
        self.volume += other.volume;
        self.weight += other.weight;
    }

    fn to_json(self) -> Json {
        Json::Object(vec![
            ("time", rounded(self.time, 3).into()),
            ("volume", rounded(self.volume, 3).into()),
            ("weight", rounded(self.weight, 4).into()),
        ])
    }
}

type Features = BTreeMap<usize, (ExtrusionRole, Usage)>;

fn add_feature(features: &mut Features, role: ExtrusionRole, usage: &Usage) {
    features.entry(role as usize).or_insert((role, Usage::default())).1.add(usage);
}

/// Lines 59-65
fn features_json(features: &Features) -> Json {
    Json::Object(features.values().map(|(role, usage)| (role.to_str(), usage.to_json())).collect())
}

#[derive(Default)]
struct Layer {
    z: f32,
    travel_time: f64,
    total: Usage,
    features: Features,
}

/// Lines 69-183 `std::string gcode_statistics_json(const GCodeProcessorResult &result)`. The masses of the objects and of their
/// supports are `object_masses` and `support_masses` of the result.
pub fn gcode_statistics_json(result: &GCodeProcessorResult, object_masses: &[ObjectMass], support_masses: &[ObjectMass]) -> String {
    let cross_section = |filament: usize| {
        let radius = 0.5 * f64::from(result.filament_diameters[filament]);
        PI * (radius * radius)
    };
    let mut layers: Vec<Layer> = Vec::new();
    let mut features = Features::new();
    let mut travel_time = 0.0;

    // As the preview sums them: a layer takes the time of all its moves, a feature that of its extrusions.
    for (vertex, &role) in result.moves.iter().zip(&result.move_roles) {
        // The number of the layer, for good (`layer_id`).
        let layer_id = (vertex.layer_duration as usize).max(1) - 1;
        if layers.len() <= layer_id {
            layers.resize_with(layer_id + 1, Layer::default);
        }
        let layer = &mut layers[layer_id];
        let time = f64::from(vertex.time[NORMAL]);
        layer.total.time += time;
        if vertex.move_type == EMoveType::Travel {
            layer.travel_time += time;
            travel_time += time;
        }
        // A vertex added inside a move to show its acceleration repeats the move's extrusion.
        if vertex.move_type != EMoveType::Extrude || vertex.internal_only {
            continue;
        }
        if role != ExtrusionRole::Custom {
            layer.z = vertex.position[2];
        }
        let filament = vertex.extruder_id as usize;
        let radius = 0.5 * f64::from(result.filament_diameters[filament]);
        let volume = f64::from(vertex.delta_extruder) * PI * (radius * radius);
        let usage = Usage { time, volume, weight: weight_of(result, filament, volume) };
        layer.total.volume += usage.volume;
        layer.total.weight += usage.weight;
        add_feature(&mut layer.features, role, &usage);
        add_feature(&mut features, role, &usage);
    }

    // As the preview's filament table, which counts the flush too.
    let stats = &result.print_statistics;
    let (mut volume, mut weight, mut cost) = (0.0, 0.0, 0.0);
    let mut filaments = Vec::new();
    for (&filament, &filament_volume) in &stats.total_volumes_per_extruder {
        let used = |volumes: Option<&f64>| {
            let used = volumes.copied().unwrap_or(0.0);
            Json::Object(vec![("volume", rounded(used, 3).into()), ("weight", rounded(weight_of(result, filament, used), 4).into())])
        };
        let filament_weight = weight_of(result, filament, filament_volume);
        // Priced per kilogram.
        let filament_cost = result.filament_costs.get(filament).map_or(0.0, |cost| 0.001 * filament_weight * f64::from(*cost));
        volume += filament_volume;
        weight += filament_weight;
        cost += filament_cost;
        filaments.push(Json::Object(vec![
            ("id", (filament + 1).into()),
            ("length", rounded(filament_volume / cross_section(filament), 2).into()),
            ("volume", rounded(filament_volume, 3).into()),
            ("weight", rounded(filament_weight, 4).into()),
            ("cost", rounded(filament_cost, 2).into()),
            ("model", used(stats.model_volumes_per_extruder.get(&filament))),
            ("support", used(stats.support_volumes_per_extruder.get(&filament))),
            ("prime_tower", used(stats.wipe_tower_volumes_per_extruder.get(&filament))),
            ("flush", used(stats.flush_per_filament.get(&filament))),
        ]));
    }

    let summary = Json::Object(vec![
        ("time", rounded(result.times[NORMAL], 3).into()),
        ("prepare_time", rounded(f64::from(stats.modes[NORMAL].prepare_time), 3).into()),
        ("travel_time", rounded(travel_time, 3).into()),
        ("travel_distance", rounded(f64::from(result.total_travel_distance), 2).into()),
        ("layer_count", layers.len().into()),
        ("volume", rounded(volume, 3).into()),
        ("weight", rounded(weight, 4).into()),
        ("filament_cost", rounded(cost, 2).into()),
        ("filament_changes", stats.total_filament_changes.into()),
        ("filaments", Json::Array(filaments)),
        ("features", features_json(&features)),
    ]);

    let layers = layers.iter().map(|layer| {
        Json::Object(vec![
            ("z", rounded(f64::from(layer.z), 3).into()),
            ("time", rounded(layer.total.time, 3).into()),
            ("travel_time", rounded(layer.travel_time, 3).into()),
            ("volume", rounded(layer.total.volume, 3).into()),
            ("weight", rounded(layer.total.weight, 4).into()),
            ("features", features_json(&layer.features)),
        ])
    });
    let layers = Json::Array(layers.collect());

    // The supports of an instance are numbered as the instance.
    let objects = object_masses.iter().enumerate().map(|(i, object)| {
        let part = object.total();
        let support = support_masses.get(i).map(ObjectMass::total).unwrap_or_default();
        // In mg, as volumes in mm³ at g/cm³.
        Json::Object(vec![
            ("name", object.name.clone().into()),
            ("instance", object.instance.into()),
            ("volume", rounded(part.volume, 3).into()),
            ("weight", rounded(0.001 * part.mass, 4).into()),
            ("support_volume", rounded(support.volume, 3).into()),
            ("support_weight", rounded(0.001 * support.mass, 4).into()),
        ])
    });
    let objects = Json::Array(objects.collect());

    // The version goes up only when a key is removed, renamed or changes meaning.
    let units = [("time", "s"), ("length", "mm"), ("volume", "mm3"), ("weight", "g")];
    let out = Json::Object(vec![
        ("version", 1.into()),
        ("generator", format!("{SLIC3R_APP_NAME} {SOFTFEVER_VERSION}").into()),
        ("units", Json::Object(units.into_iter().map(|(key, unit)| (key, unit.into())).collect())),
        ("summary", summary),
        ("layers", layers),
        ("objects", objects),
    ]);
    let mut text = String::new();
    out.dump(0, &mut text);
    text
}
