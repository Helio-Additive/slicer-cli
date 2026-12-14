//! The per-layer filament order of a printer with two extruders (Bambu Lab H2D, the Majora job, 8
//! filaments, filament_map_mode "Auto For Flush") against the pin: ToolOrdering.cpp:3510-3548
//! (get_recommended_filament_maps :2511-2690) and :2844-2873 (execute_filament_ordering ->
//! reorder_filaments_for_minimum_flush_volume, ToolOrderUtils.cpp:1120-1297), through
//! `reorder_extruders_for_minimum_flush_volume_multi_extruder`, which the live export calls under
//! H2D_GROUP_ORDER.
//!
//! Data (tests/data/tool_ordering/h2d_majora_order.txt.gz): `C key value` the job's full
//! configuration as the port's export holds it (template options left out: the ordering reads
//! none), `L layer filaments` the LayerTools' filaments the ordering is handed (layer 0 in the
//! first-layer order, the others sorted), `E layer filaments` the tool changes of slicer_cli's
//! G-code for the same job, in order (`M620 S<n>A` per `; CHANGE_LAYER`; the first filament of the
//! print is loaded before the first layer change).
use libslic3r::config::ConfigBase;
use libslic3r::gcode::tool_ordering::{reorder_extruders_for_minimum_flush_volume_multi_extruder, ToolOrderingPrintConfig};
use std::io::Read;

#[test]
fn h2d_majora_layer_order_equals_pin() {
    let (cfg, layers, expected) = load_h2d_vectors();
    assert_eq!(layers.len(), 985);
    assert_eq!(expected.len(), 983);
    // prepare_ordering_context(reorder_first_layer = false): Print::process builds ToolOrdering(*this, -1).
    let (seqs, maps) = reorder_extruders_for_minimum_flush_volume_multi_extruder(&cfg, &layers, false).expect("grouping");
    // slicer_cli's header: filament_map = 1,2,2,1,2,2,2,1
    assert_eq!(maps, vec![0, 1, 1, 0, 1, 1, 1, 0]);
    assert_eq!(seqs.len(), layers.len());
    // The port prints two layers more than slicer_cli on this job (slicing); the first 983 are compared.
    let mut prev: Option<u32> = seqs[0].first().copied();
    let mut mismatches = Vec::new();
    for (i, exp) in expected.iter().enumerate() {
        let seq = &seqs[i];
        let changes: Vec<u32> = if !seq.is_empty() && Some(seq[0]) == prev { seq[1..].to_vec() } else { seq.clone() };
        if let Some(&last) = seq.last() {
            prev = Some(last);
        }
        if &changes != exp {
            mismatches.push((i, changes, exp.clone()));
        }
    }
    assert!(mismatches.is_empty(), "{} of {} layers differ, first {:?}", mismatches.len(), expected.len(), mismatches.first());
}

/// The job's configuration, layers and slicer_cli's tool changes from the vectors. The `C` lines are
/// read into a fresh configuration, whose options are made from their definitions, and every option
/// they do not give takes its default, as `ConfigBase::load_from_json` and then the print's
/// PrintConfig do (Config.cpp:296-325, 885-1243; PrintConfig.cpp:8667-8670; the port's
/// `full_print_config_from_settings` in print.rs). An option made from its definition reads an enum
/// vector by its names (`nozzle_volume_type`, `extruder_type`, `z_hop_types`, ... : worker C's
/// tests/print_config_enum_vectors_native_parity.rs); the clones of `full_print_config()` have no
/// keys map, in the pin too. A key the configuration does not know is left out, as the loader
/// leaves it.
fn load_h2d_vectors() -> (ToolOrderingPrintConfig, Vec<Vec<u32>>, Vec<Vec<u32>>) {
    use libslic3r::config::{ConfigOptionResolver, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/tool_ordering/h2d_majora_order.txt.gz");
    let mut s = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut s).expect("gzip");
    let mut cfg = ToolOrderingPrintConfig::new();
    let defaults = ToolOrderingPrintConfig::full_print_config();
    let mut ctxt = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut layers: Vec<Vec<u32>> = Vec::new();
    let mut expected: Vec<Vec<u32>> = Vec::new();
    let mut failed: Vec<String> = Vec::new();
    let nums = |v: &str| -> Vec<u32> { v.split_whitespace().map(|x| x.parse::<u32>().expect("filament")).collect() };
    for line in s.lines() {
        let mut it = line.splitn(3, '\t');
        let (tag, key, value) = (it.next().unwrap_or(""), it.next().unwrap_or(""), it.next().unwrap_or(""));
        match tag {
            "C" => {
                if !matches!(cfg.set_deserialize_nothrow(key, value, &mut ctxt, false), Ok(true)) {
                    failed.push(key.to_string());
                }
            }
            "L" => layers.push(nums(value)),
            "E" => expected.push(nums(value)),
            _ => {}
        }
    }
    let missing: Vec<String> = defaults.keys().into_iter().filter(|k| !cfg.has(k)).collect();
    let _ = cfg.apply_only(&defaults, &missing, true);
    // Every option of the job loads, the enum vectors included.
    for key in ["nozzle_volume_type", "extruder_type", "z_hop_types", "extruder_nozzle_volume_type"] {
        assert!(!failed.iter().any(|k| k == key), "{key} not loaded: {failed:?}");
    }
    (cfg, layers, expected)
}

/// ToolOrdering.cpp:3601-3614 hands the grouping to `Print::update_filament_maps_to_config`
/// (Print.cpp:3241-3320); the live export writes the maps back (H2D_FILAMENT_MAPS_TO_CONFIG). The
/// maps and what the port's `Print::update_filament_maps_to_config` makes of them against
/// slicer_cli's CONFIG_BLOCK for the same job: `filament_map = 1,2,2,1,2,2,2,1`,
/// `filament_map_2 = 0,1,1,0,1,1,1,0`, `filament_nozzle_map = 0,1,1,0,1,1,1,0`,
/// `filament_volume_map = 0,0,0,0,0,0,0,0`.
#[test]
fn h2d_majora_filament_maps_to_config_equal_pin_block() {
    use libslic3r::config::ConfigOptionResolver;
    let (cfg, layers, _) = load_h2d_vectors();
    let (_, _, maps) =
        libslic3r::gcode::tool_ordering::reorder_extruders_for_minimum_flush_volume_multi_extruder_with_maps(&cfg, &layers, false)
            .expect("grouping");
    let maps = maps.expect("update_filament_maps_to_config called");
    assert_eq!(maps.f_maps, vec![1, 2, 2, 1, 2, 2, 2, 1]);
    assert_eq!(maps.f_nozzle_maps, vec![0, 1, 1, 0, 1, 1, 1, 0]);
    assert_eq!(maps.f_volume_maps, vec![0, 0, 0, 0, 0, 0, 0, 0]);
    let mut fp = libslic3r::print::faithful::Print::new();
    fp.base.base.m_ori_full_print_config = cfg.clone();
    fp.base.base.m_full_print_config = cfg.clone();
    let keys: Vec<String> = fp.m_config.keys().into_iter().filter(|k| cfg.has(k)).collect();
    let _ = fp.m_config.apply_only(&cfg, &keys, true);
    fp.update_filament_maps_to_config(maps.f_maps.clone(), maps.f_volume_maps.clone(), maps.f_nozzle_maps.clone());
    let ints = |key: &str| -> String { fp.m_config.opt_serialize(key).expect(key) };
    assert_eq!(ints("filament_map"), "1,2,2,1,2,2,2,1");
    assert_eq!(ints("filament_map_2"), "0,1,1,0,1,1,1,0");
    assert_eq!(ints("filament_nozzle_map"), "0,1,1,0,1,1,1,0");
    assert_eq!(ints("filament_volume_map"), "0,0,0,0,0,0,0,0");
}
