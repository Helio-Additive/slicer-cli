//! src/cli_plate_scope.cpp: a plate's own settings. The scope itself (`PlateScope`, the plate's instances in the
//! plate's frame) is `project::PlateLayout`.

use super::DynamicPrintConfig;
use crate::config::ConfigBase;
use crate::format::bbs_3mf::PlateData;

/// src/cli_plate_scope.cpp:85-96 `plate_own_settings`: the selected plate's own settings, as the command line lays
/// them over the project's for that plate: the plate's `PlateData::config` without the filament-map keys (the
/// plate's filament-map step takes the mode always and the map in a manual mode) and without keys the engine does
/// not define. Empty without a named plate: plate 0 is a load of the whole file, not one plate.
pub(super) fn plate_own_settings(plates: &[PlateData], plate_id: i32) -> DynamicPrintConfig {
    let mut plate_config = DynamicPrintConfig::new();
    if plate_id <= 0 || (plates.len() as i32) < plate_id {
        return plate_config;
    }
    plate_config = plates[plate_id as usize - 1].config.clone();
    for key in ["filament_map_mode", "filament_map", "filament_volume_map"] {
        plate_config.base.erase(key);
    }
    for key in plate_config.keys() {
        if crate::print_config::config_def::print_config_def().get(&key).is_none() {
            plate_config.base.erase(&key);
        }
    }
    plate_config
}

/// src/cli_plate_settings.cpp:508-517: the plate's own settings over the run's, and the event that names them
/// (`config_normalized`, tag `PlateSettingsApplied`). `settings` is the run's settings in the form of a settings
/// file. Returns the event, `None` for a plate without settings of its own.
pub(super) fn apply_plate_own_settings(settings: &mut serde_json::Value, plates: &[PlateData], plate_id: i32) -> Option<serde_json::Value> {
    let plate_config = plate_own_settings(plates, plate_id);
    let keys = plate_config.keys();
    if keys.is_empty() {
        return None;
    }
    if let (Some(to), serde_json::Value::Object(from)) = (settings.as_object_mut(), super::project_presets::settings_of_config(&plate_config)) {
        to.extend(from);
    }
    Some(serde_json::json!({
        "event": "config_normalized",
        "tag": "PlateSettingsApplied",
        "plate_id": plate_id,
        "keys": keys,
        "message": format!("Applied plate {plate_id}'s own settings: {}", keys.join(", ")),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{ConfigOptionInts, ConfigOptionString};

    fn plate(index: i32, options: Vec<(&str, Box<dyn crate::config::ConfigOption>)>) -> PlateData {
        let mut data = PlateData { plate_index: index, ..Default::default() };
        for (key, option) in options {
            data.config.set_key_value(key, option);
        }
        data
    }

    #[test]
    fn a_plate_gives_its_settings_only_when_it_is_named() {
        let plates = vec![
            plate(0, vec![]),
            plate(
                1,
                vec![
                    ("first_layer_print_sequence", Box::new(ConfigOptionInts::from_values(vec![2, 1]))),
                    ("filament_map", Box::new(ConfigOptionInts::from_values(vec![1, 2]))),
                    ("not_a_setting_of_the_engine", Box::new(ConfigOptionString::with_value("x".to_owned()))),
                ],
            ),
        ];
        // The whole file, a plate without settings, a plate past the last.
        for plate_id in [0, 1, 3] {
            assert!(plate_own_settings(&plates, plate_id).keys().is_empty(), "plate {plate_id}");
        }
        // The filament map is the filament-map step's; a key without a definition is dropped.
        assert_eq!(plate_own_settings(&plates, 2).keys(), vec!["first_layer_print_sequence".to_owned()]);

        let mut settings = serde_json::json!({"first_layer_print_sequence": ["0"], "layer_height": "0.2"});
        assert!(apply_plate_own_settings(&mut settings, &plates, 1).is_none());
        let event = apply_plate_own_settings(&mut settings, &plates, 2).expect("plate 2 has settings");
        assert_eq!(settings, serde_json::json!({"first_layer_print_sequence": ["2", "1"], "layer_height": "0.2"}));
        assert_eq!(
            event.to_string(),
            "{\"event\":\"config_normalized\",\"keys\":[\"first_layer_print_sequence\"],\"message\":\"Applied plate 2's own settings: \
             first_layer_print_sequence\",\"plate_id\":2,\"tag\":\"PlateSettingsApplied\"}"
        );
    }
}
