//! orient.rs AutoOrienter::get_features (Orient.cpp 428-517) against the pin's (tests/data/orient_features/gen.cpp):
//! 50 transformed meshes with the state the pin's preprocess() and project_vertices() left, four orientations each,
//! both min_volume arms, with and without a cooling fan; every cost and areas_cooling bit for bit.
use nalgebra::{DMatrix, DVector};
use libslic3r::normal_utils::Vec3f;
use libslic3r::orient::{AutoOrienter, OrientParams};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

struct Tok<'a> {
    t: Vec<&'a str>,
    at: usize,
}
impl<'a> Tok<'a> {
    fn s(&mut self) -> &'a str {
        let v = self.t[self.at];
        self.at += 1;
        v
    }
    fn f(&mut self) -> f32 {
        hf(self.s())
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).unwrap())
    }
    fn n(&mut self) -> usize {
        self.s().parse().unwrap()
    }
    fn vec(&mut self) -> DVector<f32> {
        let n = self.n();
        DVector::from_iterator(n, (0..n).map(|_| self.f()))
    }
}

#[test]
fn orient_get_features_match_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_features/vectors.txt.gz")).expect("vectors");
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
    let (mut bbox_area, mut bbox_radius, mut volume) = (0.0f64, 0.0f64, 0.0f32);
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut fields_bad = [0usize; 10];
    let lines: Vec<&str> = text.lines().collect();
    let mut i = 0;
    while i < lines.len() {
        let mut t = Tok { t: lines[i].split_ascii_whitespace().collect(), at: 1 };
        match t.t[0] {
            "G" => {
                let n = t.n();
                let vals: Vec<f32> = (0..3 * n).map(|_| t.f()).collect();
                ao.normals = DMatrix::from_fn(n, 3, |r, c| vals[3 * r + c]);
                ao.areas = t.vec();
                ao.is_apperance = t.vec();
                ao.areas_hull = t.vec();
                bbox_area = t.d();
                bbox_radius = t.d();
                volume = t.f();
                i += 1;
            }
            "O" => {
                let o = Vec3f::new(t.f(), t.f(), t.f());
                let min_volume = t.s() == "1";
                ao.has_cooling_fan = t.s() == "1";
                ao.params.first_lay_h = t.f();
                ao.params.ascent = t.f();
                ao.params.apperance_face_supp = t.f();
                ao.params.laf_max = t.f();
                ao.params.laf_min = t.f();
                let mut z = Tok { t: lines[i + 1].split_ascii_whitespace().collect(), at: 1 };
                let n = z.n();
                let vals: Vec<f32> = (0..3 * n).map(|_| z.f()).collect();
                ao.z_projected = DMatrix::from_fn(n, 3, |r, c| vals[3 * r + c]);
                ao.z_max = z.vec();
                ao.z_mean = z.vec();
                ao.z_max_hull = z.vec();
                let mut c = Tok { t: lines[i + 2].split_ascii_whitespace().collect(), at: 1 };
                let want: Vec<u32> = (0..9).map(|_| c.f().to_bits()).collect();
                let mut w = Tok { t: lines[i + 3].split_ascii_whitespace().collect(), at: 1 };
                let want_cool: Vec<u32> = w.vec().iter().map(|v| v.to_bits()).collect();
                let costs = ao.get_features(o, min_volume, bbox_area, bbox_radius, volume);
                let got: Vec<u32> = [costs.overhang, costs.bottom, costs.bottom_hull, costs.contour, costs.area_laf, costs.area_projected, costs.volume, costs.area_total, costs.radius]
                    .iter()
                    .map(|v| v.to_bits())
                    .collect();
                let got_cool: Vec<u32> = costs.areas_cooling.iter().map(|v| v.to_bits()).collect();
                cases += 1;
                for k in 0..9 {
                    fields_bad[k] += (got[k] != want[k]) as usize;
                }
                fields_bad[9] += (got_cool != want_cool) as usize;
                if got != want || got_cool != want_cool {
                    bad += 1;
                }
                i += 4;
            }
            other => panic!("unexpected row {other}"),
        }
    }
    eprintln!("get_features: {} of {cases} equal; per field (overhang, bottom, bottom_hull, contour, area_laf, area_projected, volume, area_total, radius, areas_cooling) differences {fields_bad:?}", cases - bad);
    assert_eq!(cases, 200);
    assert_eq!(bad, 0);
}
