//! orient.rs AutoOrienter::target_function (Orient.cpp 519-538) against the pin's (tests/data/orient_target/gen.cpp):
//! 3,000 random costs and parameters (one in four with the default parameters), both arms, the result and
//! `costs.unprintability` bit for bit.
use nalgebra::{DMatrix, DVector};
use libslic3r::orient::{AutoOrienter, CostItems, OrientParams};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn orient_target_function_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_target/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut ao = AutoOrienter {
        face_count_hull: 0,
        normals: DMatrix::zeros(0, 0),
        normals_quantize: DMatrix::zeros(0, 0),
        normals_hull: DMatrix::zeros(0, 0),
        normals_hull_quantize: DMatrix::zeros(0, 0),
        areas: DVector::zeros(0),
        areas_hull: DVector::zeros(0),
        is_apperance: DVector::zeros(0),
        z_projected: DMatrix::zeros(0, 0),
        z_max: DVector::zeros(0),
        z_max_hull: DVector::zeros(0),
        z_median: DVector::zeros(0),
        z_mean: DVector::zeros(0),
        areas_cooling: DVector::zeros(0),
        face_normals: Vec::new(),
        face_normals_hull: Vec::new(),
        params: OrientParams::default(),
        has_cooling_fan: false,
        orientations: Vec::new(),
    };
    let (mut cases, mut bad, mut unfused_differs) = (0usize, 0usize, 0usize);
    for row in text.lines() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        assert_eq!(t[0], "T");
        let min_volume = t[1] == "1";
        let v: Vec<f32> = t[3..21].iter().map(|s| hf(s)).collect();
        assert_eq!(t[21], "->");
        let p = &mut ao.params;
        p.use_low_angle_face = t[2] == "1";
        p.tar_a = v[0];
        p.tar_b = v[1];
        p.relative_f = v[2];
        p.contour_f = v[3];
        p.bottom_f = v[4];
        p.bottom_hull_f = v[5];
        p.tar_c = v[6];
        p.tar_d = v[7];
        p.tar_e = v[8];
        p.tar_laf = v[9];
        p.tar_proj_area = v[10];
        p.bottom_min = v[11];
        let mut costs = CostItems::default();
        costs.overhang = v[12];
        costs.bottom = v[13];
        costs.bottom_hull = v[14];
        costs.contour = v[15];
        costs.area_laf = v[16];
        costs.area_projected = v[17];
        cases += 1;
        let r = ao.target_function(&mut costs, min_volume);
        if r.to_bits() != hf(t[22]).to_bits() || costs.unprintability.to_bits() != hf(t[23]).to_bits() {
            bad += 1;
        }
        // The earlier body (every product and sum rounded on its own), to show the contractions matter.
        let p = &ao.params;
        let la = p.use_low_angle_face as i32 as f32;
        let o = if min_volume { v[12] / 25.0 } else { v[12] };
        let num = o * p.tar_c + p.tar_d + p.tar_laf * v[16] * la;
        let mut den = p.tar_d + p.contour_f * v[15] + p.bottom_f * v[13] + p.bottom_hull_f * v[14];
        if min_volume {
            den += p.tar_e * o;
        }
        den += p.tar_proj_area * v[17];
        let mut old = if min_volume { p.tar_a * (o + p.tar_b) + p.relative_f * num / den } else { p.relative_f * num / den };
        old += ((v[13] < p.bottom_min) as i32 as f32) * 100.0;
        unfused_differs += (old.to_bits() != hf(t[22]).to_bits()) as usize;
    }
    eprintln!("target_function: {} of {cases} equal (unfused would differ in {unfused_differs})", cases - bad);
    assert_eq!(cases, 3000);
    assert!(unfused_differs > 0);
    assert_eq!(bad, 0);
}
