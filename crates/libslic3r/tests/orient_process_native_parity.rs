//! orient.rs AutoOrienter::process (Orient.cpp 116-187) against the pin's (tests/data/orient_process/gen.cpp) on 90
//! meshes (cubes, cylinders, spheres, cones, rotated and scaled copies, two-part meshes): the candidate list
//! (area_cumulation_accurate over the faces and the hull, add_principal_axes, add_supplements, remove_duplicates),
//! the cost of each candidate (project_vertices, get_features, target_function) in libc++'s
//! `std::unordered_map<Vec3f, CostItems, VecHash>`, libc++'s `std::sort` by unprintability and the flip check; the
//! orientations, areas_cooling and the returned direction bit for bit. Each case carries what the pin's
//! preprocess() computed, the convex hull included: since R1050 the port's preprocess() computes the hull itself (qhull
//! 2020.2 "Qt", crates/qhull-min); every member and the hull's vertices and faces must equal the pin's, and process()
//! runs on the port's own preprocess state and hull.
use nalgebra::{DMatrix, DVector, Vector3};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::orient::{AutoOrienter, OrientParams};
use std::io::Read;

type Vec3f = Vector3<f32>;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

struct Reader<'a> {
    t: Vec<&'a str>,
    at: usize,
}

impl<'a> Reader<'a> {
    fn word(&mut self) -> &'a str {
        let w = self.t[self.at];
        self.at += 1;
        w
    }
    fn usize(&mut self) -> usize {
        self.word().parse().unwrap()
    }
    fn f(&mut self) -> f32 {
        hf(self.word())
    }
    fn d(&mut self) -> f64 {
        hd(self.word())
    }
    fn v3(&mut self) -> Vec3f {
        Vec3f::new(self.f(), self.f(), self.f())
    }
    fn its(&mut self) -> indexed_triangle_set {
        let nv = self.usize();
        let vertices = (0..nv).map(|_| self.v3()).collect();
        let nf = self.usize();
        let indices = (0..nf)
            .map(|_| {
                let a: i32 = self.word().parse().unwrap();
                let b: i32 = self.word().parse().unwrap();
                let c: i32 = self.word().parse().unwrap();
                Vector3::new(a, b, c)
            })
            .collect();
        indexed_triangle_set { vertices, indices, ..Default::default() }
    }
    fn vecs(&mut self) -> Vec<Vec3f> {
        let n = self.usize();
        (0..n).map(|_| self.v3()).collect()
    }
    fn mat(&mut self) -> DMatrix<f32> {
        let n = self.usize();
        let mut m = DMatrix::zeros(n, 3);
        for i in 0..n {
            for c in 0..3 {
                m[(i, c)] = self.f();
            }
        }
        m
    }
    fn vx(&mut self) -> DVector<f32> {
        let n = self.usize();
        DVector::from_iterator(n, (0..n).map(|_| self.f()))
    }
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

fn bits(v: &[Vec3f]) -> Vec<[u32; 3]> {
    v.iter().map(|x| [x[0].to_bits(), x[1].to_bits(), x[2].to_bits()]).collect()
}

#[test]
fn orient_process_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_process/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad_orient, mut bad_cool, mut bad_best, mut bad_pre, mut bad_hull) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let mut r = Reader { t: row.split_ascii_whitespace().collect(), at: 0 };
        assert_eq!(r.word(), "M");
        let its = r.its();
        assert_eq!(r.word(), "H");
        let hull = r.its();
        let mut ao = orienter();
        ao.face_normals = r.vecs();
        ao.normals_quantize = r.mat();
        ao.areas = r.vx();
        ao.is_apperance = r.vx();
        ao.face_normals_hull = r.vecs();
        ao.normals_hull_quantize = r.mat();
        ao.areas_hull = r.vx();
        ao.face_count_hull = hull.indices.len() as i32;
        // preprocess(): normals.row(i) = face_normals[i]; normals_hull.row(i) = face_normals_hull[i];
        ao.normals = DMatrix::from_fn(ao.face_normals.len(), 3, |i, c| ao.face_normals[i][c]);
        ao.normals_hull = DMatrix::from_fn(ao.face_normals_hull.len(), 3, |i, c| ao.face_normals_hull[i][c]);
        let (area, radius, volume) = (r.d(), r.d(), r.f());
        let want_orient = r.vecs();
        let want_cool = r.vx();
        let want_best = [r.d(), r.d(), r.d()];
        assert_eq!(r.at, r.t.len(), "line {}", ln + 1);
        // preprocess() of the port on the same mesh (its own convex_hull_3d): every member as the pin's
        let mut pre = orienter();
        let own_hull = pre.preprocess(&its, &[]);
        let hbits = |h: &indexed_triangle_set| -> (Vec<[u32; 3]>, Vec<[i32; 3]>) { (bits(&h.vertices), h.indices.iter().map(|i| [i[0], i[1], i[2]]).collect()) };
        if hbits(&own_hull) != hbits(&hull) {
            bad_hull += 1;
            first.get_or_insert(format!("line {}: convex hull differs ({} / {} vertices, {} / {} faces)", ln + 1, own_hull.vertices.len(), hull.vertices.len(), own_hull.indices.len(), hull.indices.len()));
        }
        let mbits = |m: &DMatrix<f32>| -> Vec<u32> { m.iter().map(|x| x.to_bits()).collect() };
        let vbits = |v: &DVector<f32>| -> Vec<u32> { v.iter().map(|x| x.to_bits()).collect() };
        if bits(&pre.face_normals) != bits(&ao.face_normals)
            || mbits(&pre.normals) != mbits(&ao.normals)
            || mbits(&pre.normals_quantize) != mbits(&ao.normals_quantize)
            || vbits(&pre.areas) != vbits(&ao.areas)
            || vbits(&pre.is_apperance) != vbits(&ao.is_apperance)
            || bits(&pre.face_normals_hull) != bits(&ao.face_normals_hull)
            || mbits(&pre.normals_hull) != mbits(&ao.normals_hull)
            || mbits(&pre.normals_hull_quantize) != mbits(&ao.normals_hull_quantize)
            || vbits(&pre.areas_hull) != vbits(&ao.areas_hull)
            || pre.face_count_hull != ao.face_count_hull
        {
            bad_pre += 1;
            first.get_or_insert(format!(
                "line {}: preprocess differs (normals {} quant {} areas {} hull normals {} hull quant {} hull areas {})",
                ln + 1,
                bits(&pre.face_normals) == bits(&ao.face_normals),
                mbits(&pre.normals_quantize) == mbits(&ao.normals_quantize),
                vbits(&pre.areas) == vbits(&ao.areas),
                bits(&pre.face_normals_hull) == bits(&ao.face_normals_hull),
                mbits(&pre.normals_hull_quantize) == mbits(&ao.normals_hull_quantize),
                vbits(&pre.areas_hull) == vbits(&ao.areas_hull)
            ));
        }
        let _ = &mut ao;
        let best = pre.process(&its, &own_hull, area, radius, volume);
        let ao = pre;
        cases += 1;
        if bits(&ao.orientations) != bits(&want_orient) {
            bad_orient += 1;
            first.get_or_insert(format!("line {}: orientations got {:?} want {:?}", ln + 1, ao.orientations, want_orient));
        }
        let cool_bits: Vec<u32> = ao.areas_cooling.iter().map(|x| x.to_bits()).collect();
        let want_cool_bits: Vec<u32> = want_cool.iter().map(|x| x.to_bits()).collect();
        if cool_bits != want_cool_bits {
            bad_cool += 1;
            first.get_or_insert(format!("line {}: areas_cooling differ", ln + 1));
        }
        if [best.x.to_bits(), best.y.to_bits(), best.z.to_bits()] != [want_best[0].to_bits(), want_best[1].to_bits(), want_best[2].to_bits()] {
            bad_best += 1;
            first.get_or_insert(format!("line {}: best got {:?} want {:?}", ln + 1, best, want_best));
        }
    }
    eprintln!("orient_process: {cases} meshes; convex hull differs in {bad_hull}, preprocess in {bad_pre}; orientations differ in {bad_orient}, areas_cooling in {bad_cool}, the result in {bad_best}");
    assert_eq!(cases, 90);
    assert_eq!((bad_hull, bad_pre, bad_orient, bad_cool, bad_best), (0, 0, 0, 0, 0), "{}", first.unwrap_or_default());
}
