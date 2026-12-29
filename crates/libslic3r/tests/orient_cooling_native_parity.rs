//! orient.rs AutoOrienter::find_cooling_direction, find_cooling_direction2 and orient_for_cooling (Orient.cpp
//! 540-645, 742-835) against the pin's (tests/data/orient_cooling/gen.cpp): 60 transformed meshes, three cases each
//! (Euler angles, machine cooling direction, areas_in) and the four fan directions; the mesh copy those functions
//! make (ModelMesh::from_its, rotate_x / rotate_y / rotate_z, bounding_box, center, translate), both directions and
//! the mesh orient_for_cooling leaves, bit for bit.
use nalgebra::{DMatrix, DVector};
use libslic3r::geometry::geometry::Vec3d;
use libslic3r::model::ModelMesh;
use libslic3r::normal_utils::{indexed_triangle_set, Vec3crd, Vec3f};
use libslic3r::orient::{orient_for_cooling, AutoOrienter, FanDirection, OrientParams};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}
fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn vertices_of(t: &[&str], at: usize) -> Vec<u32> {
    let nv: usize = t[at].parse().unwrap();
    t[at + 2..at + 2 + 3 * nv].iter().map(|s| u32::from_str_radix(s, 16).unwrap()).collect()
}
fn bits(its: &indexed_triangle_set) -> Vec<u32> {
    its.vertices.iter().flat_map(|v| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()]).collect()
}

#[test]
fn orient_cooling_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_cooling/vectors.txt.gz")).expect("vectors");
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
    let mut mesh = ModelMesh::from_its(indexed_triangle_set::default());
    let (mut copies, mut copy_bad, mut cases, mut d1_bad, mut d2_bad, mut fans, mut fan_bad, mut rotated) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let lines: Vec<Vec<&str>> = text.lines().map(|l| l.split_ascii_whitespace().collect()).collect();
    let mut i = 0;
    while i < lines.len() {
        let t = &lines[i];
        match t[0] {
            "M" => {
                let (nv, nf): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
                let mut its = indexed_triangle_set::default();
                for k in 0..nv {
                    its.vertices.push(Vec3f::new(hf(t[3 + 3 * k]), hf(t[4 + 3 * k]), hf(t[5 + 3 * k])));
                }
                let at = 3 + 3 * nv;
                for k in 0..nf {
                    its.indices.push(Vec3crd::new(t[at + 3 * k].parse().unwrap(), t[at + 3 * k + 1].parse().unwrap(), t[at + 3 * k + 2].parse().unwrap()));
                }
                mesh = ModelMesh::from_its(its);
                i += 1;
            }
            "K" => {
                let euler = Vec3d::new(hd(t[1]), hd(t[2]), hd(t[3]));
                let machine = Vec3d::new(hd(t[4]), hd(t[5]), hd(t[6]));
                let nf: usize = t[7].parse().unwrap();
                let areas_in = DVector::from_iterator(nf, (0..nf).map(|k| hf(t[8 + k])));
                ao.areas = DVector::zeros(nf);
                // the mesh copy
                let tline = &lines[i + 1];
                let mut copy = ModelMesh::from_its(mesh.its.clone());
                copy.rotate_x(euler.x as f32);
                copy.rotate_y(euler.y as f32);
                copy.rotate_z(euler.z as f32);
                let bb = copy.bounding_box();
                let c = copy.center();
                copy.translate(&Vec3f::new(-c.x as f32, -c.y as f32, -(bb.min.z as f32)));
                copies += 1;
                if bits(&copy.its) != vertices_of(tline, 1) {
                    copy_bad += 1;
                }
                let r = &lines[i + 2];
                let want1 = [hd(r[1]), hd(r[2]), hd(r[3])];
                let want2 = [hd(r[4]), hd(r[5]), hd(r[6])];
                let g1 = ao.find_cooling_direction(euler, &areas_in, &mesh);
                let g2 = ao.find_cooling_direction2(euler, &areas_in, &mesh, machine);
                cases += 1;
                if [g1.x.to_bits(), g1.y.to_bits(), g1.z.to_bits()] != want1.map(|v| v.to_bits()) {
                    d1_bad += 1;
                }
                if [g2.x.to_bits(), g2.y.to_bits(), g2.z.to_bits()] != want2.map(|v| v.to_bits()) {
                    d2_bad += 1;
                }
                i += 3;
            }
            "C" => {
                let fd = match t[1] {
                    "0" => FanDirection::FdUndefine,
                    "1" => FanDirection::FdLeft,
                    "2" => FanDirection::FdRight,
                    _ => FanDirection::FdBoth,
                };
                let mut m2 = ModelMesh::from_its(mesh.its.clone());
                orient_for_cooling(&mut m2, fd);
                fans += 1;
                let want = vertices_of(t, 2);
                rotated += (want != bits(&mesh.its)) as usize;
                if bits(&m2.its) != want {
                    fan_bad += 1;
                }
                i += 1;
            }
            other => panic!("unexpected row {other}"),
        }
    }
    eprintln!(
        "mesh copies {} of {copies}; find_cooling_direction {} of {cases}; find_cooling_direction2 {} of {cases}; orient_for_cooling {} of {fans} ({rotated} rotated)",
        copies - copy_bad,
        cases - d1_bad,
        cases - d2_bad,
        fans - fan_bad
    );
    assert_eq!((copies, cases, fans), (180, 180, 240));
    assert!(rotated > 0);
    assert_eq!((copy_bad, d1_bad, d2_bad, fan_bad), (0, 0, 0, 0));
}
