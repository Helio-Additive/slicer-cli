//! orient.rs AutoOrienter::area_cumulation and area_cumulation_accurate (Orient.cpp 234-256, 258-288) against the
//! pin's (tests/data/orient_area_cumulation/gen.cpp): libc++'s `std::unordered_map<stl_normal, ..., VecHash>`
//! (insertion, operator[], rehashes, the iteration order) and libc++'s `std::sort` decide which of equal areas
//! comes first. 800 lists for each function (up to 119 normals drawn from small pools: repeated keys, keys in the
//! same VecHash bucket, -0 and +0, the axes; areas with ties) and the number of directions; the orientations pushed
//! equal bit for bit.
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

fn read_vecs(t: &[&str], at: &mut usize, n: usize) -> Vec<Vec3f> {
    let v = (0..n).map(|k| Vec3f::new(hf(t[*at + 3 * k]), hf(t[*at + 3 * k + 1]), hf(t[*at + 3 * k + 2]))).collect();
    *at += 3 * n;
    v
}

fn bits(v: &[Vec3f]) -> Vec<[u32; 3]> {
    v.iter().map(|x| [x[0].to_bits(), x[1].to_bits(), x[2].to_bits()]).collect()
}

#[test]
fn orient_area_cumulation_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_area_cumulation/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut a_cases, mut a_bad, mut b_cases, mut b_bad) = (0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        let n: usize = t[1].parse().unwrap();
        let mut at = 2usize;
        let mut ao = orienter();
        let want;
        if t[0] == "A" {
            let normals = read_vecs(&t, &mut at, n);
            let areas: Vec<f32> = (0..n).map(|k| hf(t[at + k])).collect();
            at += n;
            let nd: i32 = t[at].parse().unwrap();
            at += 1;
            let m = at;
            let cnt: usize = t[m].parse().unwrap();
            at += 1;
            want = read_vecs(&t, &mut at, cnt);
            let mut nm = DMatrix::<f32>::zeros(n, 3);
            for (i, v) in normals.iter().enumerate() {
                for c in 0..3 {
                    nm[(i, c)] = v[c];
                }
            }
            ao.area_cumulation(&nm, &DVector::from_vec(areas), nd);
            a_cases += 1;
            if bits(&ao.orientations) != bits(&want) {
                a_bad += 1;
                first.get_or_insert(format!("line {} (A, n {n}): got {:?} want {:?}", ln + 1, ao.orientations, want));
            }
        } else {
            assert_eq!(t[0], "B");
            let acc = read_vecs(&t, &mut at, n);
            let quant = read_vecs(&t, &mut at, n);
            let areas: Vec<f32> = (0..n).map(|k| hf(t[at + k])).collect();
            at += n;
            let nd: i32 = t[at].parse().unwrap();
            at += 1;
            let cnt: usize = t[at].parse().unwrap();
            at += 1;
            want = read_vecs(&t, &mut at, cnt);
            let mut qm = DMatrix::<f32>::zeros(n, 3);
            for (i, v) in quant.iter().enumerate() {
                for c in 0..3 {
                    qm[(i, c)] = v[c];
                }
            }
            ao.area_cumulation_accurate(&acc, &qm, &DVector::from_vec(areas), nd);
            b_cases += 1;
            if bits(&ao.orientations) != bits(&want) {
                b_bad += 1;
                first.get_or_insert(format!("line {} (B, n {n}): got {:?} want {:?}", ln + 1, ao.orientations, want));
            }
        }
        assert_eq!(at, t.len(), "line {}", ln + 1);
    }
    eprintln!("orient_area_cumulation: area_cumulation {a_cases} lists, {a_bad} differ; area_cumulation_accurate {b_cases} lists, {b_bad} differ");
    assert_eq!((a_cases, b_cases), (800, 800));
    assert_eq!((a_bad, b_bad), (0, 0), "{}", first.unwrap_or_default());
}
