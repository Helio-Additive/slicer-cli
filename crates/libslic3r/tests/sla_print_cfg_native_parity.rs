//! sla_print.rs is_zero_elevation, make_support_cfg, builtin_pad_cfg, make_pad_cfg and validate_pad
//! (SLAPrint.cpp 31-115) against the engine's compiled functions (tests/data/sla_print_cfg/gen.cpp), on
//! SLAPrintObjectConfig defaults with random values, every member of the results bit for bit.
use libslic3r::config::ConfigBase;
use libslic3r::normal_utils::{indexed_triangle_set, Vec3crd, Vec3f};
use libslic3r::print_config::config_def::static_print_config_defaults;
use libslic3r::sla::support_tree::PillarConnectionMode;
use libslic3r::sla_print::{builtin_pad_cfg, is_zero_elevation, make_pad_cfg, make_support_cfg, validate_pad};
use std::io::Read;

fn bits(t: &[&str]) -> Vec<u64> {
    t.iter().map(|s| u64::from_str_radix(s, 16).expect("hex")).collect()
}

#[test]
fn sla_print_cfg_matches_the_engine() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sla_print_cfg/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut pad = indexed_triangle_set::default();
    pad.vertices = vec![Vec3f::new(0., 0., 0.), Vec3f::new(1., 0., 0.), Vec3f::new(0., 1., 0.)];
    pad.indices = vec![Vec3crd::new(0, 1, 2)];
    let empty_pad = indexed_triangle_set::default();
    let (mut cases, mut zero_elevation) = (0usize, 0usize);
    let mut bad: Vec<String> = Vec::new();
    let mut cfg = static_print_config_defaults("SLAPrintObjectConfig").clone();
    for row in text.lines() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        match t[0] {
            "C" => {
                cases += 1;
                cfg = static_print_config_defaults("SLAPrintObjectConfig").clone();
            }
            "K" => cfg.set_deserialize_strict(t[1], t[2], false).expect("set_deserialize"),
            "Z" => {
                let want = t[1] == "1";
                zero_elevation += want as usize;
                if is_zero_elevation(&cfg) != want {
                    bad.push(format!("is_zero_elevation case {cases}"));
                }
            }
            "S" => {
                let s = make_support_cfg(&cfg);
                let mode = match s.pillar_connection_mode {
                    PillarConnectionMode::Zigzag => 0,
                    PillarConnectionMode::Cross => 1,
                    PillarConnectionMode::Dynamic => 2,
                };
                let got_f = [
                    s.head_front_radius_mm, s.head_penetration_mm, s.head_back_radius_mm, s.head_fallback_radius_mm,
                    s.head_width_mm,
                ];
                let got_g = [
                    s.pillar_widening_factor, s.base_radius_mm, s.base_height_mm, s.bridge_slope, s.max_bridge_length_mm,
                    s.max_pillar_link_distance_mm, s.object_elevation_mm, s.pillar_base_safety_distance_mm,
                ];
                let ok = (s.enabled as i32).to_string() == t[1]
                    && got_f.iter().map(|v| v.to_bits()).collect::<Vec<_>>() == bits(&t[2..7])
                    && mode.to_string() == t[7]
                    && (s.ground_facing_only as i32).to_string() == t[8]
                    && got_g.iter().map(|v| v.to_bits()).collect::<Vec<_>>() == bits(&t[9..17])
                    && s.max_bridges_on_pillar.to_string() == t[17];
                if !ok {
                    bad.push(format!("make_support_cfg case {cases}"));
                }
            }
            "P" => {
                let p = make_pad_cfg(&cfg);
                let got = [
                    p.wall_thickness_mm, p.wall_height_mm, p.max_merge_dist_mm, p.wall_slope, p.brim_size_mm,
                    p.embed_object.object_gap_mm, p.embed_object.stick_stride_mm, p.embed_object.stick_width_mm,
                    p.embed_object.stick_penetration_mm,
                ];
                let ok = got.iter().map(|v| v.to_bits()).collect::<Vec<_>>() == bits(&t[1..10])
                    && (p.embed_object.enabled as i32).to_string() == t[10]
                    && (p.embed_object.everywhere as i32).to_string() == t[11];
                if !ok {
                    bad.push(format!("make_pad_cfg case {cases}"));
                }
            }
            "B" => {
                let e = builtin_pad_cfg(&cfg);
                let got = [e.object_gap_mm, e.stick_stride_mm, e.stick_width_mm, e.stick_penetration_mm];
                let ok = got.iter().map(|v| v.to_bits()).collect::<Vec<_>>() == bits(&t[1..5])
                    && (e.enabled as i32).to_string() == t[5]
                    && (e.everywhere as i32).to_string() == t[6];
                if !ok {
                    bad.push(format!("builtin_pad_cfg case {cases}"));
                }
            }
            "V" => {
                let p = make_pad_cfg(&cfg);
                let got = format!("{} {}", validate_pad(&empty_pad, &p) as i32, validate_pad(&pad, &p) as i32);
                if got != format!("{} {}", t[1], t[2]) {
                    bad.push(format!("validate_pad case {cases}"));
                }
            }
            other => panic!("unexpected row {other}"),
        }
    }
    eprintln!("{cases} configurations ({zero_elevation} with zero elevation); {} differences {:?}", bad.len(), &bad[..bad.len().min(6)]);
    assert_eq!(cases, 400);
    assert!(zero_elevation > 0 && zero_elevation < cases);
    assert!(bad.is_empty());
}
