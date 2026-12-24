//! `libslic3r::print_config::config_def` and `libslic3r::print_config::enums` (the port of the
//! definitions of libslic3r/PrintConfig.hpp and PrintConfig.cpp) against the C++ at the pin.
//!
//! `tests/data/print_config/*.txt.gz` are the output of `gen.cpp` beside them (gzip -9n), which
//! links the pin's PrintConfig.cpp and dumps the static key maps of the enums, every definition of
//! `print_config_def` with its default value, and PrintConfigDef::handle_legacy over a set of keys
//! and values that runs through every branch of it. The header of gen.cpp describes the lines.
//! What the Rust gives has to be the same line, byte for byte.

mod pin_vectors;

use libslic3r::config::*;
use libslic3r::print_config::config_def::{print_config_def, PrintConfigDef};
use libslic3r::print_config::enums;

mod print_config_def_lines;
use print_config_def_lines::{
    b, class_name, compare, dbl, def_lines, hex, push_config_classes, push_list, static_class_lines, unhex, Numbers,
};

fn read_vectors(name: &str) -> String {
    pin_vectors::read_pin_vectors(&format!("print_config/{}.txt.gz", name))
}

// ---------------------------------------------------------------------------------------------
// enums.txt
// ---------------------------------------------------------------------------------------------

fn enum_maps(name: &str) -> (&'static t_config_enum_values, &'static t_config_enum_names) {
    macro_rules! maps {
        ($($t:ident),* $(,)?) => {
            match name {
                $(stringify!($t) => (<enums::$t as ConfigEnum>::get_enum_values(), <enums::$t as ConfigEnum>::get_enum_names()),)*
                _ => panic!("enum {name} is not ported"),
            }
        };
    }
    maps!(
        PrinterTechnology, PrintHostType, AuthorizationType, GCodeFlavor, BedTempFormula, FuzzySkinType, NoiseType,
        FuzzySkinMode, InfillPattern, IroningType, ConformalStagger, ConformalPole, TopOneWallType, WallInfillOrder,
        WallSequence, EnsureVerticalThicknessLevel, PrintSequence, SlicingMode, SupportMaterialPattern,
        SupportMaterialStyle, SupportMaterialInterfacePattern, SupportType, SeamPosition, SeamScarfType,
        SLADisplayOrientation, SLAPillarConnectionMode, SLAMaterialSpeed, BrimType, TimelapseType, SideScrapeFace,
        DraftShield, ForwardCompatibilitySubstitutionRule, OverhangFanThreshold, OverhangThresholdParticipatingCooling,
        CoolingSlowdownLogicType, BedType, LayerSeq, NozzleType, FanDirection, PrinterStructure, PerimeterGeneratorType,
        ZHopType, ExtruderType, NozzleVolumeType, FilamentMapMode, PrimeVolumeMode, ReduceInfillRetractionMode,
        FilamentMetalStickiness, CounterboreHoleBridgingOption,
    )
}

#[test]
fn enum_static_maps() {
    let text = read_vectors("enums");
    let expected: Vec<String> = text.lines().map(|l| l.to_string()).collect();
    let mut got = Vec::new();
    for line in &expected {
        let name = line.split(' ').nth(1).expect("name");
        let (values, names) = enum_maps(name);
        let mut l = vec!["enum".to_string(), name.to_string(), values.len().to_string()];
        for (k, v) in values {
            l.push(hex(k));
            l.push(v.to_string());
        }
        push_list(&mut l, names);
        got.push(l.join(" "));
    }
    assert_eq!(expected.len(), 49);
    compare("enums", &expected, &got);
}

// ---------------------------------------------------------------------------------------------
// print_config_def.txt
// ---------------------------------------------------------------------------------------------

#[test]
fn print_config_def_options() {
    let text = read_vectors("print_config_def");
    let expected: Vec<String> = text.lines().map(|l| l.to_string()).collect();
    let got = def_lines(print_config_def(), &Numbers::bambu());
    assert_eq!(expected.iter().filter(|l| l.starts_with("def ")).count(), pin_vectors::pin_value(741, 733));
    compare("print_config_def", &expected, &got);
}

// ---------------------------------------------------------------------------------------------
// functions.txt
// ---------------------------------------------------------------------------------------------

#[test]
fn handle_legacy() {
    let text = read_vectors("functions");
    let mut expected = Vec::new();
    let mut got = Vec::new();
    let mut n = 0usize;
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        if t[0] != "legacy" {
            continue;
        }
        n += 1;
        let mut k = unhex(t[1]);
        let mut v = unhex(t[2]);
        PrintConfigDef::handle_legacy(&mut k, &mut v);
        expected.push(line.to_string());
        got.push(format!("legacy {} {} => {} {}", t[1], t[2], hex(&k), hex(&v)));
    }
    assert!(n > 900, "{n} handle_legacy cases");
    compare("handle_legacy", &expected, &got);
}

// ---------------------------------------------------------------------------------------------
// functions.txt: the free functions and DynamicPrintConfig (gen.cpp gen_functions()).
// ---------------------------------------------------------------------------------------------

mod functions {
    use super::*;
    use libslic3r::print_config::config_def::*;
    use libslic3r::print_config::enums::{
        BedType, ExtruderType, FilamentMapMode, NozzleVolumeType, SupportMaterialStyle, SupportType,
    };

    fn nvt(v: i32) -> NozzleVolumeType {
        NozzleVolumeType::from_i32(v)
    }
    fn et(v: i32) -> ExtruderType {
        <ExtruderType as ConfigEnum>::from_int(v)
    }
    fn strs(v: &[&str]) -> Vec<String> {
        v.iter().map(|s| s.to_string()).collect()
    }
    fn lst(l: &mut Vec<String>, v: &[String]) {
        push_list(l, v);
    }

    /// gen.cpp make_config()
    fn make_config(sc: &[(String, String)]) -> DynamicPrintConfig {
        let mut cfg = DynamicPrintConfig::new();
        for (k, v) in sc {
            if let Some(k) = k.strip_prefix('!') {
                let mut o = ConfigOptionStrings::new();
                o.deserialize(v, false).expect("deserialize");
                cfg.set_key_value(k, Box::new(o));
            } else {
                cfg.set_deserialize_strict(k, v, false).expect("set_deserialize_strict");
            }
        }
        cfg
    }

    /// gen.cpp push_config()
    fn push_config(l: &mut Vec<String>, cfg: &DynamicPrintConfig) {
        let keys = cfg.keys();
        l.push(keys.len().to_string());
        for k in &keys {
            l.push(hex(k));
            match cfg.option(k).unwrap().serialize() {
                Ok(s) => l.push(hex(&s)),
                Err(e) => l.push(format!("!{}", hex(e.what()))),
            }
        }
    }

    fn nvts(v: &[NozzleVolumeType]) -> String {
        let mut s = v.len().to_string();
        for t in v {
            s += &format!(",{}", *t as i32);
        }
        s
    }

    fn pure_lines(out: &mut Vec<String>) {
        let mut emit = |l: Vec<String>| out.push(l.join(" "));
        {
            let counts: Vec<Vec<i32>> = vec![vec![], vec![1], vec![2, 0], vec![1, 1], vec![-1, 3], vec![6]];
            let diams: Vec<Vec<f64>> = vec![vec![], vec![0.4], vec![0.4, 0.6], vec![0.2, 0.4, 0.6, 0.8, 0.4, 0.4], vec![0.4, 0.4, 0.4]];
            for h in 0..2 {
                for c in 0..counts.len() {
                    for d in 0..diams.len() {
                        emit(vec![
                            "fn".into(),
                            "has_authoritative_per_slot_nozzle_diameters".into(),
                            h.to_string(),
                            c.to_string(),
                            d.to_string(),
                            "=>".into(),
                            b(has_authoritative_per_slot_nozzle_diameters(h != 0, &counts[c], &diams[d])),
                        ]);
                    }
                }
            }
        }
        // The multi-diameter values: from resources/info/multi_nozzle_rules.json for the config's printer model at
        // 7aff212 (PrintConfig.cpp 227-416), from tables in the code at 56a57d0.
        libslic3r::utils::set_resources_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../references/BambuStudio/resources"));
        const RULE_DIAMETERS: [f64; 14] = [0.2, 0.4, 0.6, 0.8, 0.2005, 0.199, 0.401, 0.3, 1.0, 0.0, 0.4009, 0.39901, 0.8010, -0.2];
        if pin_vectors::pin_7aff212() {
            for model in ["Bambu Lab H3C", "Bambu Lab P3C", "Bambu Lab H2D", "Bambu Lab H2D Pro", "Bambu Lab X1 Carbon", ""] {
                let mut c = libslic3r::print_config::config_def::DynamicPrintConfig::new();
                c.set_key_value("printer_model", Box::new(ConfigOptionString::with_value(model)));
                emit(vec![
                    "fn".into(),
                    "supports_multi_nozzle_diameter_mode".into(),
                    hex(model),
                    "=>".into(),
                    b(supports_multi_nozzle_diameter_mode(&c).unwrap()),
                ]);
                let d1 = |r: Result<f64, ConfigurationError>| r.map(dbl).unwrap_or_else(|e| format!("!{}", hex(e.what())));
                let n1 = |r: Result<i32, ConfigurationError>| r.map(|n| n.to_string()).unwrap_or_else(|e| format!("!{}", hex(e.what())));
                for d in RULE_DIAMETERS {
                    emit(vec![
                        "fn".into(),
                        "multi_nozzle_double".into(),
                        hex(model),
                        dbl(d),
                        "=>".into(),
                        d1(multi_nozzle_retraction_length(&c, d, 0, 9.5)),
                        d1(multi_nozzle_retraction_length(&c, d, 1, 9.5)),
                        d1(multi_nozzle_ironing_inset(&c, d, 9.5)),
                        d1(multi_nozzle_top_shell_thickness(&c, d, 9.5)),
                        d1(multi_nozzle_bottom_shell_thickness(&c, d, 9.5)),
                        d1(multi_nozzle_support_top_z_distance(&c, d, 9.5)),
                        d1(multi_nozzle_support_bottom_z_distance(&c, d, 9.5)),
                        d1(multi_nozzle_prime_tower_line_width(&c, d, 9.5)),
                        d1(multi_nozzle_prime_tower_ramming_line_width(&c, d, 9.5)),
                        d1(multi_nozzle_prime_tower_feedrate_factor(&c, d, 9.5)),
                    ]);
                    emit(vec![
                        "fn".into(),
                        "multi_nozzle_int".into(),
                        hex(model),
                        dbl(d),
                        "=>".into(),
                        n1(multi_nozzle_wall_loops(&c, d, 99)),
                        n1(multi_nozzle_top_shell_layers(&c, d, 99)),
                        n1(multi_nozzle_bottom_shell_layers(&c, d, 99)),
                        n1(multi_nozzle_top_color_penetration_layers(&c, d, 99)),
                        n1(multi_nozzle_bottom_color_penetration_layers(&c, d, 99)),
                    ]);
                }
            }
        } else {
            let c = libslic3r::print_config::config_def::DynamicPrintConfig::new();
            for d in RULE_DIAMETERS {
            emit(vec![
                    "fn".into(),
                    "multi_nozzle_double".into(),
                    dbl(d),
                    "=>".into(),
                    dbl(multi_nozzle_retraction_length(&c, d, 0, 9.5).unwrap()),
                    dbl(multi_nozzle_ironing_inset(&c, d, 9.5).unwrap()),
                    dbl(multi_nozzle_top_shell_thickness(&c, d, 9.5).unwrap()),
                    dbl(multi_nozzle_bottom_shell_thickness(&c, d, 9.5).unwrap()),
                    dbl(multi_nozzle_support_z_distance(d, 9.5)),
                    dbl(multi_nozzle_prime_tower_line_width(&c, d, 9.5).unwrap()),
                    dbl(multi_nozzle_prime_tower_ramming_line_width(&c, d, 9.5).unwrap()),
                    dbl(multi_nozzle_prime_tower_feedrate_factor(&c, d, 9.5).unwrap()),
                ]);
                emit(vec![
                    "fn".into(),
                    "multi_nozzle_int".into(),
                    dbl(d),
                    "=>".into(),
                    multi_nozzle_wall_loops(&c, d, 99).unwrap().to_string(),
                    multi_nozzle_top_shell_layers(&c, d, 99).unwrap().to_string(),
                    multi_nozzle_bottom_shell_layers(&c, d, 99).unwrap().to_string(),
                    multi_nozzle_top_color_penetration_layers(&c, d, 99).unwrap().to_string(),
                    multi_nozzle_bottom_color_penetration_layers(&c, d, 99).unwrap().to_string(),
                ]);
            }
        }
        for k in [
            "retraction_length", "min_layer_height", "max_layer_height", "ironing_inset", "wall_loops", "top_shell_layers",
            "bottom_shell_layers", "top_shell_thickness", "bottom_shell_thickness", "top_color_penetration_layers",
            "bottom_color_penetration_layers", "support_top_z_distance", "support_bottom_z_distance", "prime_tower_feedrate_factor",
            "prime_tower_line_width", "prime_tower_ramming_line_width", "wall_loops#2", "retraction_length#", "#wall_loops",
            "layer_height", "", "#", "wall_loops#1#2", "Wall_loops",
        ] {
            emit(vec!["fn".into(), "is_multi_nozzle_auto_option".into(), hex(k), "=>".into(), b(is_multi_nozzle_auto_option(k))]);
        }
        for t in 0..4 {
            let st_ = SupportType::from_i32(t);
            emit(vec!["fn".into(), "is_tree".into(), t.to_string(), "=>".into(), b(is_tree(st_)), b(is_auto(st_))]);
            for st in 0..7 {
                emit(vec![
                    "fn".into(),
                    "is_tree_slim".into(),
                    t.to_string(),
                    st.to_string(),
                    "=>".into(),
                    b(is_tree_slim(st_, SupportMaterialStyle::from_i32(st))),
                ]);
            }
        }
        for m in 0..6 {
            emit(vec!["fn".into(), "is_auto_filament_map_mode".into(), m.to_string(), "=>".into(), b(is_auto_filament_map_mode(FilamentMapMode::from_i32(m)))]);
        }
        for v in 0..=NozzleVolumeType::NvtCount as i32 {
            let mut l = vec![
                "fn".into(),
                "nozzle_volume_type".into(),
                v.to_string(),
                "=>".into(),
                (legacy_fallback_nozzle_volume_type(nvt(v)) as i32).to_string(),
                hex(&get_nozzle_volume_type_string(nvt(v))),
            ];
            for e in 0..2 {
                let name = get_extruder_variant_string(et(e), nvt(v));
                if v < NozzleVolumeType::NvtCount as i32 {
                    let volume = libslic3r::extruder::NozzleVolumeType::from_i32(v);
                    assert_eq!(libslic3r::extruder::get_extruder_variant_string(et(e), volume), name);
                }
                l.push(hex(&name));
            }
            emit(l);
        }
        {
            let mut l = vec!["fn".into(), "get_valid_nozzle_volume_type".into(), "=>".into()];
            let valid = get_valid_nozzle_volume_type();
            assert_eq!(libslic3r::extruder::get_valid_nozzle_volume_type(), valid.iter().map(|&v| v as i32).collect());
            for t in valid {
                l.push((t as i32).to_string());
            }
            emit(l);
        }
        // PrintConfig.hpp 303-311: `btCount` is 6 at 56a57d0 and 7 at 7aff212 (`bt3DEffect` came in between). The lines
        // are those of the pin the gate picks: one per bed type and one for `btCount`, the value of "no bed type".
        let bt_count = if libslic3r::faithful_gate("PIN_7AFF212_CONFIG") { BedType::BtCount as i32 } else { 6 };
        for bt in 0..=bt_count {
            let t = if bt == bt_count { BedType::BtCount } else { BedType::from_i32(bt) };
            emit(vec![
                "fn".into(),
                "bed_type".into(),
                bt.to_string(),
                "=>".into(),
                hex(&bed_type_to_gcode_string(t)),
                hex(&get_bed_temp_key(t)),
                hex(&get_bed_temp_1st_layer_key(t)),
            ]);
        }
        {
            let variants =
                strs(&["Direct Drive Standard", "Direct Drive High Flow", "Direct Drive Standard", "Bowden Standard", "Direct Drive High Flow"]);
            let ids = vec![1, 1, 2, 2, 3];
            for v in 0..NozzleVolumeType::NvtCount as i32 {
                for e in 0..2 {
                    for id in 0..=4 {
                        let row = get_config_index_base(nvt(v), et(e), id, &variants, &ids);
                        // The extruder and pre-cooling paths must return the same native row
                        // for every nozzle type their representation accepts.
                        if v <= libslic3r::extruder::NVT_MAX_NOZZLE_VOLUME_TYPE {
                            let volume = libslic3r::extruder::NozzleVolumeType::from_i32(v);
                            assert_eq!(libslic3r::extruder::get_config_index_base(volume, et(e), id, &variants, &ids),
                                       row, "volume {v}, extruder {e}, owner {id}");
                        }
                        emit(vec![
                            "fn".into(),
                            "get_config_index_base".into(),
                            v.to_string(),
                            e.to_string(),
                            id.to_string(),
                            "=>".into(),
                            row.to_string(),
                        ]);
                    }
                }
            }
        }
        for a in -1..=4 {
            emit(vec![
                "fn".into(),
                "ams".into(),
                a.to_string(),
                "=>".into(),
                hex(&get_ams_type_name(a)),
                hex(&get_ams_type_display_name(a)),
                hex(&get_ams_load_time_key(a)),
                hex(&get_ams_unload_time_key(a)),
            ]);
        }
        {
            let mut l = vec!["fn".into(), "get_ams_time_types".into(), "=>".into()];
            for t in get_ams_time_types() {
                l.push(t.to_string());
            }
            emit(l);
        }
        for names in [vec![], strs(&["AMS"]), strs(&["N3F_S", "AMS", "AMS"]), strs(&["AMS_LITE", "ams", "X", "N3F_S", "AMS_LITE"]), strs(&[""])] {
            let mut l = vec!["fn".into(), "get_supported_ams_time_types".into()];
            lst(&mut l, &names);
            l.push("=>".into());
            for t in get_supported_ams_time_types(&names) {
                l.push(t.to_string());
            }
            emit(l);
        }
        for s in [vec![], strs(&[""]), strs(&["1#0|4#1"]), strs(&["4#2|1#3", "", "2#5|2#7"]), strs(&[" 3#+4", "-1#-2|0#0"])] {
            let mut l = vec!["fn".into(), "get_extruder_ams_count".into()];
            lst(&mut l, &s);
            l.push("=>".into());
            for m in get_extruder_ams_count(&s) {
                let mut e = m.len().to_string();
                for (k, v) in &m {
                    e += &format!(",{}:{}", k, v);
                }
                l.push(e);
            }
            lst(&mut l, &save_extruder_ams_count_to_string(&get_extruder_ams_count(&s)));
            emit(l);
        }
        for s in [
            vec![],
            strs(&[""]),
            strs(&["Standard#1|High Flow#2"]),
            strs(&["TPU285#1|Bogus#2|Standard#3", "E3D High Flow#x"]),
            strs(&["Hybrid#1|malformed|#5|Standard#-1", "High Flow# 7|High Flow#2"]),
            strs(&["Standard"]),
        ] {
            let mut l = vec!["fn".into(), "get_extruder_nozzle_stats".into()];
            lst(&mut l, &s);
            l.push("=>".into());
            let stats = get_extruder_nozzle_stats(&s);
            for m in &stats {
                let mut e = m.len().to_string();
                for (k, v) in m {
                    e += &format!(",{}:{}", *k as i32, v);
                }
                l.push(e);
            }
            let saved = save_extruder_nozzle_stats_to_string(&stats);
            let extruder_stats = libslic3r::print_config::get_extruder_nozzle_stats(&s);
            assert_eq!(libslic3r::print_config::save_extruder_nozzle_stats_to_string(&extruder_stats), saved);
            lst(&mut l, &saved);
            emit(l);
        }
        for n in ["Standard", "High Flow", "TPU High Flow", "TPU285", "Hybrid", "E3D High Flow", "standard", "", "Normal"] {
            emit(vec!["fn".into(), "nozzle_volume_type_from_string".into(), hex(n), "=>".into(), (nozzle_volume_type_from_string(n) as i32).to_string()]);
        }
        let variants = strs(&[
            "Direct Drive Standard", "Bowden High Flow", " Direct Drive TPU High Flow\t", "Direct DriveTPU285", "Direct Drive Hybrid",
            "Bowden E3D High Flow", "Standard", "", "Direct Drive", "Bowden Direct Drive Standard", "Direct Drive Standard Bowden",
            "High Flow Direct Drive", "Direct Drive  Standard ", "Bowden\nStandard",
        ]);
        for v in &variants {
            let volume = convert_to_nvt_type(v) as i32;
            assert_eq!(libslic3r::print_config::convert_to_nvt_type(v) as i32, volume);
            emit(vec!["fn".into(), "convert_to_nvt_type".into(), hex(v), "=>".into(), volume.to_string()]);
        }
        {
            let lists = vec![
                vec![],
                strs(&["Direct Drive Standard"]),
                strs(&["Direct Drive TPU285"]),
                strs(&["Bowden High Flow", "Direct Drive TPU285"]),
                strs(&["Direct Drive E3D High Flow", "x"]),
            ];
            for v in 0..NozzleVolumeType::NvtCount as i32 {
                for i in 0..lists.len() {
                    for c in 0..2 {
                        emit(vec![
                            "fn".into(),
                            "is_nozzle_printable_for_filament".into(),
                            v.to_string(),
                            i.to_string(),
                            c.to_string(),
                            "=>".into(),
                            b(is_nozzle_printable_for_filament(nvt(v), &lists[i], c != 0)),
                        ]);
                    }
                }
            }
        }
    }

    fn scenario_lines(si: usize, sc: &[(String, String)], out: &mut Vec<String>) {
        let mut emit = |l: Vec<String>| out.push(l.join(" "));
        {
            let mut l = vec!["scenario".to_string(), si.to_string(), sc.len().to_string()];
            for (k, v) in sc {
                l.push(hex(k));
                l.push(hex(v));
            }
            emit(l);
        }
        let cfg = make_config(sc);
        let s = si.to_string();
        emit(vec![
            "fn".into(),
            "config".into(),
            s.clone(),
            "=>".into(),
            b(multi_nozzle_diameter_mode_enabled(&cfg)),
            hex(&printer_nozzle_diameter_mode_tag(&cfg)),
            b(has_multiple_configured_nozzle_diameters(&cfg)),
            dbl(layer_grid_nozzle_diameter(&cfg)),
            layer_grid_subdivision(&cfg).to_string(),
            dbl(primary_nozzle_diameter(&cfg)),
            get_effective_ams_nozzle_idx(&cfg).to_string(),
            b(is_single_ext_multi_nozzle(&cfg)),
            dbl(min_object_distance(&cfg)),
        ]);
        {
            let mut l = vec!["fn".into(), "ams_times".into(), s.clone(), "=>".into()];
            for t in get_ams_load_times(&cfg) {
                l.push(dbl(t));
            }
            l.push("|".into());
            for t in get_ams_unload_times(&cfg) {
                l.push(dbl(t));
            }
            emit(l);
        }
        for e in -1..=3 {
            let mut l = vec![
                "fn".into(),
                "default_nozzle_volume".into(),
                s.clone(),
                e.to_string(),
                "=>".into(),
                (get_extruder_default_nozzle_volume_type(&cfg, e) as i32).to_string(),
            ];
            for n in -1..=6 {
                l.push((get_default_nozzle_volume_type(&cfg, e, n) as i32).to_string());
            }
            let mut sup = String::new();
            for t in get_extruder_supported_nozzle_volume_types(&cfg, e) {
                sup += &format!("{},", t as i32);
            }
            l.push(if sup.is_empty() { "-".into() } else { sup });
            emit(l);
        }
        for v in ["Direct Drive Standard", "Direct Drive High Flow", "", "Bowden Standard"] {
            emit(vec!["fn".into(), "find_printer_variant_index".into(), s.clone(), hex(v), "=>".into(), find_printer_variant_index(&cfg, v).to_string()]);
        }
        {
            let mut l = vec!["fn".into(), "collect_aux_fan_slots".into(), s.clone(), "=>".into()];
            for a in collect_aux_fan_slots(&cfg) {
                l.push(b(a.optional));
                l.push(a.gcode_index.to_string());
                l.push(b(a.independent));
            }
            emit(l);
        }
        let c = cfg.clone();
        for k in ["retraction_length", "machine_max_speed_x", "filament_flow_ratio", "outer_wall_speed", "nozzle_diameter", "x"] {
            emit(vec!["fn".into(), "get_parameter_size".into(), s.clone(), hex(k), "=>".into(), c.get_parameter_size(k, 3).to_string()]);
        }
        for id in 0..4 {
            let mut displayed = "?".to_string();
            let t = c.get_filament_type_displayed(&mut displayed, id);
            emit(vec!["fn".into(), "get_filament_type".into(), s.clone(), id.to_string(), "=>".into(), hex(&t), hex(&displayed)]);
        }
        {
            let mut ec = -7;
            let sd = c.support_different_extruders(&mut ec);
            emit(vec![
                "fn".into(),
                "extruders".into(),
                s.clone(),
                "=>".into(),
                b(c.is_using_different_extruders()),
                b(sd),
                ec.to_string(),
                hex(&cfg.get_filament_vendor()),
                hex(&cfg.get_filament_type()),
            ]);
        }
        for ec in 1..=2 {
            let mut types: Vec<Vec<NozzleVolumeType>> = vec![vec![NozzleVolumeType::NvtHybrid]];
            let n = cfg.get_extruder_nozzle_volume_count(ec, &mut types);
            let mut l = vec!["fn".into(), "get_extruder_nozzle_volume_count".into(), s.clone(), ec.to_string(), "=>".into(), n.to_string()];
            for t in &types {
                l.push(nvts(t));
            }
            emit(l);
        }
        for vn in ["printer_extruder_variant", "print_extruder_variant", "filament_extruder_variant"] {
            for idn in ["", "printer_extruder_id", "filament_self_index"] {
                for id in 0..=2 {
                    for e in 0..2 {
                        for v in 0..NozzleVolumeType::NvtCount as i32 {
                            emit(vec![
                                "fn".into(),
                                "get_index_for_extruder".into(),
                                s.clone(),
                                hex(vn),
                                hex(idn),
                                id.to_string(),
                                e.to_string(),
                                v.to_string(),
                                "=>".into(),
                                cfg.get_index_for_extruder(id, idn, et(e), nvt(v), vn, 2).to_string(),
                            ]);
                        }
                    }
                }
            }
        }

        let mut after = |name: &str, f: &dyn Fn(&mut DynamicPrintConfig) -> Result<String, ConfigurationError>| {
            let mut c = cfg.clone();
            let mut l = vec!["fn".to_string(), name.to_string(), s.clone(), "=>".to_string()];
            match f(&mut c) {
                Ok(r) => l.push(r),
                Err(e) => l.push(format!("!{}", hex(e.what()))),
            }
            push_config(&mut l, &c);
            emit(l);
        };
        after("sync_mixed_filament_nozzle_diameters", &|c| {
            sync_mixed_filament_nozzle_diameters(c);
            Ok("-".into())
        });
        for sup in [vec![], strs(&["0.4;0.6", "", "0.8", "0.2;0.4;abc", "0.6", "0.2"])] {
            after("complete_filament_nozzle_diameter_selections", &|c| Ok(b(complete_filament_nozzle_diameter_selections(c, &sup))));
        }
        after("sync_nozzle_volume_type_to_extruder_count_0", &|c| {
            sync_nozzle_volume_type_to_extruder_count(c, false);
            Ok("-".into())
        });
        after("sync_nozzle_volume_type_to_extruder_count_1", &|c| {
            sync_nozzle_volume_type_to_extruder_count(c, true);
            Ok("-".into())
        });
        after("split_nozzle_stats_for_export", &|c| {
            split_nozzle_stats_for_export(c);
            Ok("-".into())
        });
        after("repair_invalid_filament_extrusion_parameters", &|c| {
            c.repair_invalid_filament_extrusion_parameters();
            Ok("-".into())
        });
        after("normalize_fdm", &|c| {
            c.normalize_fdm()?;
            Ok("-".into())
        });
        after("normalize_fdm_1", &|c| {
            c.normalize_fdm_1()?;
            Ok("-".into())
        });
        after("normalize_fdm_2", &|c| {
            let mut r = String::new();
            for k in c.normalize_fdm_2(1, 1, None)? {
                r += &k;
                r += ";";
            }
            r += "|";
            let mut ori = DynamicConfig::new();
            for k in c.normalize_fdm_2(2, 2, Some(&mut ori))? {
                r += &k;
                r += ";";
            }
            r += "|";
            for k in c.normalize_fdm_2(2, 1, Some(&mut ori))? {
                r += &k;
                r += ";";
            }
            r += "|";
            for k in c.normalize_fdm_2(1, 3, Some(&mut ori))? {
                r += &k;
                r += ";";
            }
            r += &format!("|{}", ori.size());
            Ok(hex(&r))
        });
        after("handle_legacy_sla", &|c| {
            handle_legacy_sla(c)?;
            Ok("-".into())
        });
    }

    /// gen.cpp gen_static_configs()
    fn static_lines(out: &mut Vec<String>) {
        out.extend(static_class_lines());
        {
            let mut l = vec!["fn".to_string(), "full_print_config".to_string(), "=>".to_string()];
            push_config_classes(&mut l, &DynamicPrintConfig::full_print_config());
            out.push(l.join(" "));
        }
        let mut keys: Vec<String> = print_config_def().extruder_option_keys().clone();
        for k in [
            "printer_extruder_variant", "filament_extruder_variant", "print_extruder_variant", "brim_type", "printhost_apikey",
            "z_hop_types", "nozzle_volume_type", "machine_max_speed_x", "filament_flow_ratio",
        ] {
            keys.push(k.to_string());
        }
        let base = DynamicPrintConfig::new_from_defaults_keys(&keys).expect("new_from_defaults_keys");
        {
            let mut l = vec!["fn".to_string(), "new_from_defaults_keys".to_string(), "=>".to_string()];
            push_config_classes(&mut l, &base);
            out.push(l.join(" "));
        }
        for variants in ["", "\"Direct Drive Standard\";\"Direct Drive High Flow\";\"Bowden Standard\""] {
            let mut with = (*base).clone();
            if !variants.is_empty() {
                with.set_deserialize_strict("printer_extruder_variant", variants, false).unwrap();
                with.set_deserialize_strict("filament_extruder_variant", variants, false).unwrap();
                with.set_deserialize_strict("retraction_length", "1,2", false).unwrap();
                with.set_deserialize_strict("nozzle_diameter", "0.4,0.6,0.8,1.0", false).unwrap();
            }
            for n in [0u32, 1, 2, 3] {
                let mut c = with.clone();
                let mut l = vec!["fn".to_string(), "set_num_extruders".to_string(), hex(variants), n.to_string(), "=>".to_string()];
                match c.set_num_extruders(n).and_then(|_| c.set_num_filaments(n)) {
                    Ok(()) => l.push("-".to_string()),
                    Err(e) => l.push(format!("!{}", hex(e.what()))),
                }
                push_config_classes(&mut l, &c);
                out.push(l.join(" "));
            }
        }
    }

    /// gen.cpp gen_update_values()
    #[test]
    fn update_values_from_single_and_multi_to_multi() {
        let text = read_vectors("functions");
        let mut ps: Vec<Vec<(String, String)>> = Vec::new();
        let mut expected = Vec::new();
        for line in text.lines() {
            let t: Vec<&str> = line.split(' ').collect();
            if t[0] == "process" {
                let n: usize = t[2].parse().unwrap();
                ps.push((0..n).map(|i| (unhex(t[3 + 2 * i]), unhex(t[4 + 2 * i]))).collect());
            } else if line.starts_with("fn update_values_from_") {
                expected.push(line.to_string());
            }
        }
        let key_set: std::collections::BTreeSet<String> = [
            "outer_wall_speed", "inner_wall_speed", "small_perimeter_speed", "sparse_infill_acceleration", "enable_overhang_speed",
            "print_extruder_id", "print_extruder_variant", "top_solid_infill_flow_ratio", "wall_loops", "not_a_key", "filament_type",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        let new_variants: Vec<Vec<String>> = vec![
            strs(&["Direct Drive Standard", "Direct Drive High Flow"]),
            strs(&["Direct Drive High Flow", "Direct Drive High Flow"]),
            strs(&["Bowden Standard"]),
            vec![],
        ];
        let mut got = Vec::new();
        for a in 0..ps.len() {
            for b2 in 0..ps.len() {
                {
                    let mut c = make_config(&ps[a]);
                    let multi = make_config(&ps[b2]);
                    let mut l = vec!["fn".to_string(), "update_values_from_single_to_multi".into(), a.to_string(), b2.to_string(), "=>".into()];
                    match c.update_values_from_single_to_multi(&multi, &key_set, "print_extruder_id", "print_extruder_variant") {
                        Ok(r) => l.push(r.to_string()),
                        Err(e) => l.push(format!("!{}", hex(e.what()))),
                    }
                    push_config(&mut l, &c);
                    got.push(l.join(" "));
                }
                {
                    let mut c = make_config(&ps[a]);
                    let dst = make_config(&ps[b2]);
                    let ks: std::collections::BTreeSet<String> = [
                        "outer_wall_speed", "inner_wall_speed", "small_perimeter_speed", "sparse_infill_acceleration", "enable_overhang_speed",
                        "wall_loops", "print_extruder_id",
                    ]
                    .iter()
                    .map(|s| s.to_string())
                    .collect();
                    let src_v: Vec<String> = c.opt::<ConfigOptionStrings>("print_extruder_variant").unwrap().values.clone();
                    let dst_v: Vec<String> = dst.opt::<ConfigOptionStrings>("print_extruder_variant").unwrap().values.clone();
                    let mut l = vec!["fn".to_string(), "update_values_from_multi_to_multi_2".into(), a.to_string(), b2.to_string(), "=>".into()];
                    match c.update_values_from_multi_to_multi_2(&src_v, &dst_v, &dst, &ks, &[]) {
                        Ok(r) => l.push(r.to_string()),
                        Err(e) => l.push(format!("!{}", hex(e.what()))),
                    }
                    push_config(&mut l, &c);
                    got.push(l.join(" "));
                    if pin_vectors::pin_7aff212() {
                        let ids = |c: DynamicPrintConfig| c.opt::<ConfigOptionInts>("print_extruder_id").map(|o| o.values.clone()).unwrap_or_default();
                        let (src_id, dst_id) = (ids(make_config(&ps[a])), ids(make_config(&ps[b2])));
                        got.push(format!("fn update_values_from_multiple_extruder_ids {a} => {}", b(has_multiple_extruder_ids(&src_id))));
                        for matched in [false, true] {
                            for preferred in 1..=2 {
                                let index = compute_variant_index_by_name(&src_v, &src_id, &dst_v, &dst_id, matched, preferred);
                                let mut d = make_config(&ps[a]);
                                let mut m = vec![format!(
                                    "fn update_values_from_variant_index {a} {b2} {} {preferred} => {}",
                                    b(matched),
                                    ints_str(&index)
                                )];
                                m.push(d.update_values_from_multi_to_multi_2(&src_v, &dst_v, &dst, &ks, &index).unwrap().to_string());
                                push_config(&mut m, &d);
                                got.push(m.join(" "));
                            }
                        }
                    }
                }
                for v in 0..new_variants.len() {
                    let mut c = make_config(&ps[a]);
                    let nc = make_config(&ps[b2]);
                    let mut l = vec![
                        "fn".to_string(),
                        "update_values_from_multi_to_multi".into(),
                        a.to_string(),
                        b2.to_string(),
                        v.to_string(),
                        "=>".into(),
                    ];
                    match c.update_values_from_multi_to_multi(&nc, &key_set, "print_extruder_id", "print_extruder_variant", &new_variants[v]) {
                        Ok(r) => l.push(r.to_string()),
                        Err(e) => l.push(format!("!{}", hex(e.what()))),
                    }
                    push_config(&mut l, &c);
                    got.push(l.join(" "));
                }
            }
        }
        assert_eq!(expected.len(), pin_vectors::pin_value(176, 96));
        compare("update_values", &expected, &got);
    }

    fn ints_str(v: &[i32]) -> String {
        let mut s = v.len().to_string();
        for x in v {
            s += &format!(",{}", x);
        }
        s
    }

    fn sc(pairs: &[(&str, &str)]) -> Vec<(String, String)> {
        pairs.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect()
    }

    /// gen.cpp gen_overrides()
    #[test]
    fn override_helpers() {
        let text = read_vectors("functions");
        let mut ps: Vec<Vec<(String, String)>> = Vec::new();
        let mut align: Vec<Vec<(String, String)>> = Vec::new();
        let mut expected = Vec::new();
        for line in text.lines() {
            let t: Vec<&str> = line.split(' ').collect();
            if t[0] == "process" || t[0] == "overrides" {
                let n: usize = t[2].parse().unwrap();
                let v: Vec<(String, String)> = (0..n).map(|i| (unhex(t[3 + 2 * i]), unhex(t[4 + 2 * i]))).collect();
                if t[0] == "process" {
                    ps.push(v)
                } else {
                    align.push(v)
                }
            } else if line.starts_with("fn update_static_print_config_from_dynamic ")
                || line.starts_with("fn update_non_diff_values_to_base_config ")
                || line.starts_with("fn update_diff_values_to_child_config ")
                || line.starts_with("fn align_filament_variant_overrides ")
                || line.starts_with("fn filament_override_default_indices ")
                || line.starts_with("fn compute_filament_override_value ")
            {
                expected.push(line.to_string());
            }
        }
        let mut got: Vec<String> = Vec::new();
        let key_set1: std::collections::BTreeSet<String> =
            ["outer_wall_speed", "inner_wall_speed", "small_perimeter_speed", "enable_overhang_speed", "print_extruder_variant"]
                .iter()
                .map(|s| s.to_string())
                .collect();
        let vis: Vec<Vec<i32>> = vec![vec![], vec![1, 0], vec![0], vec![3, -1]];
        for a in 0..ps.len() {
            for b2 in 0..ps.len() {
                for v in 0..vis.len() {
                    let mut c = make_config(&ps[a]);
                    let dest = make_config(&ps[b2]);
                    let mut l = vec![
                        "fn".to_string(),
                        "update_static_print_config_from_dynamic".into(),
                        a.to_string(),
                        b2.to_string(),
                        v.to_string(),
                        "=>".into(),
                    ];
                    match update_static_print_config_from_dynamic(&mut c, &dest, vis[v].clone(), &key_set1, 1) {
                        Ok(()) => l.push("-".into()),
                        Err(e) => l.push(format!("!{}", hex(e.what()))),
                    }
                    push_config(&mut l, &c);
                    got.push(l.join(" "));
                }
            }
        }
        {
            let set = |v: &[&str]| -> std::collections::BTreeSet<String> { v.iter().map(|s| s.to_string()).collect() };
            let different = set(&["outer_wall_speed", "small_perimeter_speed", "enable_overhang_speed", "inner_wall_speed"]);
            let ks1 = set(&["outer_wall_speed", "small_perimeter_speed", "enable_overhang_speed"]);
            let ks2s = vec![set(&[]), set(&["inner_wall_speed"])];
            for a in 0..ps.len() {
                for b2 in 0..ps.len() {
                    for k2 in 0..ks2s.len() {
                        for idn in ["print_extruder_id", ""] {
                            {
                                let mut c = make_config(&ps[a]);
                                let mut nc = make_config(&ps[b2]);
                                let keys = nc.keys();
                                let mut l = vec![
                                    "fn".to_string(),
                                    "update_non_diff_values_to_base_config".into(),
                                    a.to_string(),
                                    b2.to_string(),
                                    k2.to_string(),
                                    hex(idn),
                                    "=>".into(),
                                ];
                                match c.update_non_diff_values_to_base_config(&mut nc, &keys, &different, idn, "print_extruder_variant", &ks1, &ks2s[k2]) {
                                    Ok(()) => l.push("-".into()),
                                    Err(e) => l.push(format!("!{}", hex(e.what()))),
                                }
                                push_config(&mut l, &c);
                                got.push(l.join(" "));
                            }
                            {
                                let mut c = make_config(&ps[a]);
                                let mut nc = make_config(&ps[b2]);
                                let mut l = vec![
                                    "fn".to_string(),
                                    "update_diff_values_to_child_config".into(),
                                    a.to_string(),
                                    b2.to_string(),
                                    k2.to_string(),
                                    hex(idn),
                                    "=>".into(),
                                ];
                                match c.update_diff_values_to_child_config(&mut nc, idn, "print_extruder_variant", &ks1, &ks2s[k2]) {
                                    Ok(()) => l.push("-".into()),
                                    Err(e) => l.push(format!("!{}", hex(e.what()))),
                                }
                                push_config(&mut l, &c);
                                got.push(l.join(" "));
                            }
                        }
                    }
                }
            }
        }
        for a in 0..align.len() {
            let mut c = make_config(&align[a]);
            let mut l = vec!["fn".to_string(), "align_filament_variant_overrides".into(), a.to_string(), "=>".into()];
            match align_filament_variant_overrides(&mut c) {
                Ok(()) => l.push("-".into()),
                Err(e) => l.push(format!("!{}", hex(e.what()))),
            }
            push_config(&mut l, &c);
            got.push(l.join(" "));
        }
        let fc = make_config(&sc(&[
            ("filament_self_index", "1,1,2,2,3"),
            (
                "filament_extruder_variant",
                "\"Direct Drive Standard\";\"Direct Drive High Flow\";\"Direct Drive Standard\";\"Bowden High Flow\";\"Direct Drive High Flow\"",
            ),
            ("printer_extruder_variant", "\"Direct Drive Standard\";\"Direct Drive High Flow\";\"Bowden Standard\""),
        ]));
        let fmaps: Vec<Vec<i32>> = vec![vec![], vec![1, 0, 2], vec![2, 2, 2, 2], vec![-1, 5]];
        for k in ["retraction_length", "z_hop", "wall_loops", "retract_restart_extra"] {
            for rows in [5usize, 3] {
                for m in 0..fmaps.len() {
                    got.push(
                        vec![
                            "fn".to_string(),
                            "filament_override_default_indices".into(),
                            hex(k),
                            rows.to_string(),
                            m.to_string(),
                            "=>".into(),
                            ints_str(&filament_override_default_indices(k, rows, &fc, &fmaps[m])),
                        ]
                        .join(" "),
                    );
                }
            }
        }
        let cases: Vec<(&str, &str, &str, &str, &str)> = vec![
            ("retraction_length", "FloatsNullable", "0.8,0.8", "0.8,1.0", "nil,1.5"),
            ("retraction_length", "FloatsNullable", "0.8,0.8", "0.8,0.8", "nil,nil"),
            ("retraction_length", "FloatsNullable", "0.4,0.8", "0.8,1.0", "0.4,nil"),
            ("z_hop", "FloatsNullable", "0.4,0.4", "0.4,0.4", "0.4,nil"),
            ("z_hop", "FloatsNullable", "0.4,0.4", "0.2,0.6", "nil,0.3"),
            ("long_retractions_when_cut", "BoolsNullable", "1,0", "1,0", "nil,1"),
            ("long_retractions_when_cut", "BoolsNullable", "0,0", "1,0", "0,nil"),
            ("retraction_distances_when_cut", "FloatsNullable", "18,18", "18,18", "10,nil"),
            ("retraction_distances_when_cut", "FloatsNullable", "18,18", "20,18", "nil,nil"),
        ];
        // The machine and the variant of the second filament row, as gen.cpp.
        let mut machines = vec![("", "Direct Drive High Flow")];
        if pin_vectors::pin_7aff212() {
            machines.extend([("Bambu Lab H2D", "Direct Drive High Flow"), ("Bambu Lab H2D", "Bowden Standard"), ("Bambu Lab H2D", "Nozzle")]);
            libslic3r::utils::set_resources_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../references/BambuStudio/resources"));
        }
        for (machine, longret, multi) in
            machines.iter().flat_map(|m| ["0", "2"].into_iter().flat_map(move |l| ["0", "1"].into_iter().map(move |n| (m, l, n))))
        {
            {
                let variants = format!("\"Direct Drive Standard\";\"{}\"", machine.1);
                let mut scenario = sc(&[
                    ("enable_long_retraction_when_cut", longret),
                    ("multi_nozzle_diameter_mode", multi),
                    ("filament_self_index", "1,2"),
                    ("filament_diameter_map", "\"0.2\";\"0.6\""),
                    ("filament_extruder_variant", &variants),
                    ("printer_extruder_variant", "\"Direct Drive Standard\";\"Direct Drive High Flow\""),
                ]);
                if !machine.0.is_empty() {
                    scenario.extend(sc(&[("printer_model", machine.0)]));
                }
                let nfc = make_config(&scenario);
                for (ci, oc) in cases.iter().enumerate() {
                    let mk = || -> Box<dyn ConfigOption> {
                        if oc.1 == "FloatsNullable" {
                            Box::new(ConfigOptionFloatsNullable::new())
                        } else {
                            Box::new(ConfigOptionBoolsNullable::new())
                        }
                    };
                    let (mut om, mut nm, mut nf) = (mk(), mk(), mk());
                    om.deserialize(oc.2, false).unwrap();
                    nm.deserialize(oc.3, false).unwrap();
                    nf.deserialize(oc.4, false).unwrap();
                    let mut diff_keys: Vec<String> = Vec::new();
                    let mut overrides = DynamicPrintConfig::new();
                    let mut fmap = vec![0, 1];
                    let mut l = vec!["fn".to_string(), "compute_filament_override_value".into(), hex(longret), hex(multi), ci.to_string(), "=>".into()];
                    match compute_filament_override_value(oc.0, &*om, &*nm, &*nf, &nfc, &mut diff_keys, &mut overrides, &mut fmap) {
                        Ok(()) => l.push("-".into()),
                        Err(e) => l.push(format!("!{}", hex(e.what()))),
                    }
                    lst(&mut l, &diff_keys);
                    push_config(&mut l, &overrides);
                    l.push(ints_str(&fmap));
                    got.push(l.join(" "));
                }
            }
        }
        assert_eq!(expected.len(), pin_vectors::pin_value(374, 266));
        compare("overrides", &expected, &got);
    }

    #[test]
    fn static_config_defaults_and_set_num_extruders() {
        let text = read_vectors("functions");
        let expected: Vec<String> = text
            .lines()
            .filter(|l| {
                l.starts_with("static ")
                    || l.starts_with("fn full_print_config ")
                    || l.starts_with("fn new_from_defaults_keys ")
                    || l.starts_with("fn set_num_extruders ")
            })
            .map(|l| l.to_string())
            .collect();
        let mut got = Vec::new();
        static_lines(&mut got);
        assert_eq!(expected.len(), 21);
        compare("static", &expected, &got);
    }

    #[test]
    fn free_functions_and_dynamic_print_config() {
        let text = read_vectors("functions");
        let expected: Vec<String> = text
            .lines()
            .filter(|l| l.starts_with("fn ") || l.starts_with("scenario "))
            .filter(|l| {
                !l.starts_with("fn full_print_config ")
                    && !l.starts_with("fn new_from_defaults_keys ")
                    && !l.starts_with("fn set_num_extruders ")
                    && !l.starts_with("fn update_values_from_")
                    && !l.starts_with("fn update_static_print_config_from_dynamic ")
                    && !l.starts_with("fn update_non_diff_values_to_base_config ")
                    && !l.starts_with("fn update_diff_values_to_child_config ")
                    && !l.starts_with("fn align_filament_variant_overrides ")
                    && !l.starts_with("fn filament_override_default_indices ")
                    && !l.starts_with("fn compute_filament_override_value ")
            })
            .map(|l| l.to_string())
            .collect();
        let mut got = Vec::new();
        pure_lines(&mut got);
        for line in &expected {
            if !line.starts_with("scenario ") {
                continue;
            }
            let t: Vec<&str> = line.split(' ').collect();
            let si: usize = t[1].parse().unwrap();
            let n: usize = t[2].parse().unwrap();
            let sc: Vec<(String, String)> = (0..n).map(|i| (unhex(t[3 + 2 * i]), unhex(t[4 + 2 * i]))).collect();
            scenario_lines(si, &sc, &mut got);
        }
        assert!(expected.len() > 2400, "{} lines", expected.len());
        compare("functions", &expected, &got);
    }
}
