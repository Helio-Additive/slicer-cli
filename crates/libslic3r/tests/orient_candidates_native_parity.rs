//! orient.rs AutoOrienter::quantize_vec3f, add_supplements and remove_duplicates (Orient.cpp 113-116, 289-298,
//! 304-322) against the pin's (tests/data/orient_candidates/gen.cpp): 2,000 quantizations and 400 candidate lists
//! (near duplicates, near-zero vectors, the supplements' own directions) with tolerances from 1e-1 to 1e-7, bit for
//! bit.
use nalgebra::{DMatrix, DVector, Vector3};
use libslic3r::orient::{AutoOrienter, OrientParams};
use std::io::Read;

type Vec3f = Vector3<f32>;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

fn orienter() -> AutoOrienter {
    AutoOrienter {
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
    }
}

fn read_list(t: &[&str], at: &mut usize) -> Vec<Vec3f> {
    let n: usize = t[*at].parse().unwrap();
    *at += 1;
    let v = (0..n).map(|k| Vec3f::new(hf(t[*at + 3 * k]), hf(t[*at + 3 * k + 1]), hf(t[*at + 3 * k + 2]))).collect();
    *at += 3 * n;
    v
}

fn bits(v: &[Vec3f]) -> Vec<[u32; 3]> {
    v.iter().map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]).collect()
}

#[test]
fn orient_candidates_match_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_candidates/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut ao = orienter();
    let (mut quant, mut q_bad, mut lists, mut s_bad, mut d_bad, mut removed) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    for row in text.lines() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        if t[0] == "Q" {
            quant += 1;
            let v = Vec3f::new(hf(t[1]), hf(t[2]), hf(t[3]));
            let q = ao.quantize_vec3f(v);
            if [q.x.to_bits(), q.y.to_bits(), q.z.to_bits()] != [hf(t[4]).to_bits(), hf(t[5]).to_bits(), hf(t[6]).to_bits()] {
                q_bad += 1;
            }
            continue;
        }
        assert_eq!(t[0], "C");
        lists += 1;
        let mut at = 1;
        let input = read_list(&t, &mut at);
        let tol = f64::from_bits(u64::from_str_radix(t[at], 16).unwrap());
        at += 1;
        let want_sup = read_list(&t, &mut at);
        let want_dedup = read_list(&t, &mut at);
        ao.orientations = input;
        ao.add_supplements();
        if bits(&ao.orientations) != bits(&want_sup) {
            s_bad += 1;
        }
        ao.orientations = want_sup.clone();
        ao.remove_duplicates(tol);
        removed += want_sup.len() - want_dedup.len();
        if bits(&ao.orientations) != bits(&want_dedup) {
            d_bad += 1;
        }
    }
    eprintln!(
        "quantize_vec3f {} of {quant}; add_supplements {} of {lists}; remove_duplicates {} of {lists} ({removed} removed)",
        quant - q_bad,
        lists - s_bad,
        lists - d_bad
    );
    assert_eq!((quant, lists), (2000, 400));
    assert!(removed > 0);
    assert_eq!((q_bad, s_bad, d_bad), (0, 0, 0));
}
