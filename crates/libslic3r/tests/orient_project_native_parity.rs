//! orient.rs AutoOrienter::project_vertices (Orient.cpp 373-403) against the pin's
//! (tests/data/orient_project/gen.cpp): 60 transformed meshes with the convex hull the pin's preprocess() made, four
//! orientations each; z_projected, z_max, z_median, z_mean and z_max_hull bit for bit.
use nalgebra::{DMatrix, DVector};
use libslic3r::normal_utils::{indexed_triangle_set, Vec3crd, Vec3f};
use libslic3r::orient::{AutoOrienter, OrientParams};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

fn its_of(t: &[&str]) -> indexed_triangle_set {
    let (nv, nf): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
    let mut its = indexed_triangle_set::default();
    for k in 0..nv {
        its.vertices.push(Vec3f::new(hf(t[3 + 3 * k]), hf(t[4 + 3 * k]), hf(t[5 + 3 * k])));
    }
    let at = 3 + 3 * nv;
    for k in 0..nf {
        its.indices.push(Vec3crd::new(t[at + 3 * k].parse().unwrap(), t[at + 3 * k + 1].parse().unwrap(), t[at + 3 * k + 2].parse().unwrap()));
    }
    its
}

fn floats(t: &[&str], skip: usize) -> Vec<u32> {
    t[skip..].iter().map(|s| u32::from_str_radix(s, 16).unwrap()).collect()
}

#[test]
fn orient_project_vertices_match_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_project/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let rows: Vec<Vec<&str>> = text.lines().map(|l| l.split_ascii_whitespace().collect()).collect();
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
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut i = 0;
    while i < rows.len() {
        assert_eq!((rows[i][0], rows[i + 1][0]), ("M", "H"));
        let mesh = its_of(&rows[i]);
        let hull = its_of(&rows[i + 1]);
        i += 2;
        for _ in 0..4 {
            let o = &rows[i];
            let orientation = Vec3f::new(hf(o[1]), hf(o[2]), hf(o[3]));
            ao.project_vertices(orientation, &mesh, &hull);
            cases += 1;
            let p: Vec<u32> = (0..ao.z_projected.nrows()).flat_map(|r| (0..3).map(move |j| (r, j))).map(|(r, j)| ao.z_projected[(r, j)].to_bits()).collect();
            let v = |d: &DVector<f32>| d.iter().map(|x| x.to_bits()).collect::<Vec<u32>>();
            let ok = p == floats(&rows[i + 1], 2)
                && v(&ao.z_max) == floats(&rows[i + 2], 2)
                && v(&ao.z_median) == floats(&rows[i + 3], 2)
                && v(&ao.z_mean) == floats(&rows[i + 4], 2)
                && v(&ao.z_max_hull) == floats(&rows[i + 5], 2);
            if !ok {
                bad += 1;
            }
            i += 6;
        }
    }
    eprintln!("project_vertices: {} of {cases} equal", cases - bad);
    assert_eq!(cases, 240);
    assert_eq!(bad, 0);
}
