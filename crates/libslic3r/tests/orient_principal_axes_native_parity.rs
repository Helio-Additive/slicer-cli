//! orient.rs AutoOrienter::add_principal_axes (Orient.cpp 300-344) against the pin's
//! (tests/data/orient_principal_axes/gen.cpp): 120 transformed cubes, rods, cylinders, spheres and pairs; with the
//! face normals the pin's preprocess() computed, the six candidates (each principal axis and its opposite, snapped to
//! a face normal within 1 degree) bit for bit.
use nalgebra::{DMatrix, DVector};
use libslic3r::normal_utils::{indexed_triangle_set, Vec3crd, Vec3f};
use libslic3r::orient::{AutoOrienter, OrientParams};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

fn orienter(face_normals: Vec<Vec3f>) -> AutoOrienter {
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
        face_normals,
        face_normals_hull: Vec::new(),
        params: OrientParams::default(),
        has_cooling_fan: false,
        orientations: Vec::new(),
    }
}

fn triples(t: &[&str]) -> Vec<Vec3f> {
    let n: usize = t[1].parse().unwrap();
    (0..n).map(|k| Vec3f::new(hf(t[2 + 3 * k]), hf(t[3 + 3 * k]), hf(t[4 + 3 * k]))).collect()
}

#[test]
fn orient_principal_axes_match_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_principal_axes/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let rows: Vec<Vec<&str>> = text.lines().map(|l| l.split_ascii_whitespace().collect()).collect();
    let (mut cases, mut bad, mut snapped) = (0usize, 0usize, 0usize);
    let mut i = 0;
    while i < rows.len() {
        assert_eq!(rows[i][0], "M");
        let (nv, nf): (usize, usize) = (rows[i][1].parse().unwrap(), rows[i][2].parse().unwrap());
        i += 1;
        let mut its = indexed_triangle_set::default();
        for k in 0..nv {
            let t = &rows[i + k];
            its.vertices.push(Vec3f::new(hf(t[1]), hf(t[2]), hf(t[3])));
        }
        i += nv;
        for k in 0..nf {
            let t = &rows[i + k];
            its.indices.push(Vec3crd::new(t[1].parse().unwrap(), t[2].parse().unwrap(), t[3].parse().unwrap()));
        }
        i += nf;
        let normals = triples(&rows[i]);
        let want = triples(&rows[i + 1]);
        i += 2;
        cases += 1;
        snapped += want.iter().filter(|w| normals.iter().any(|n| n.x.to_bits() == w.x.to_bits() && n.y.to_bits() == w.y.to_bits() && n.z.to_bits() == w.z.to_bits())).count();
        let mut ao = orienter(normals);
        ao.add_principal_axes(&its);
        let bits = |v: &[Vec3f]| v.iter().map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]).collect::<Vec<_>>();
        if bits(&ao.orientations) != bits(&want) {
            bad += 1;
        }
    }
    eprintln!("add_principal_axes: {} of {cases} equal ({snapped} candidates snapped to a face normal)", cases - bad);
    assert_eq!(cases, 120);
    assert!(snapped > 0);
    assert_eq!(bad, 0);
}
