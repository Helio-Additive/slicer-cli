//! SlicingAdaptive (SlicingAdaptive.cpp) and layer_height_profile_adaptive (Slicing.cpp 311-) against the pin.
//! Vectors: tests/data/slicing_adaptive/vectors.txt.gz, written by tests/data/slicing_adaptive/gen.cpp (see its
//! header for how it is built). Per case the generated mesh and slicing parameters, then: `prepare`'s faces in
//! their sorted order, every `next_layer_height` of the walk layer_height_profile_adaptive makes (with the
//! current facet before and after), `horizontal_facet_distance` at generated z values and the adaptive profile;
//! all compared bit for bit.
use libslic3r::model::{ModelObject, ModelVolumeType};
use libslic3r::normal_utils::{indexed_triangle_set, Vec3crd, Vec3f};
use libslic3r::slicing::{layer_height_profile_adaptive, SlicingParams};
use libslic3r::triangle_mesh::ModelMesh;
use libslic3r::SlicingAdaptive;
use std::io::Read;

fn read_vectors() -> String {
    let path = format!("{}/tests/data/slicing_adaptive/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

struct Tokens<'a>(std::str::SplitWhitespace<'a>);

impl<'a> Tokens<'a> {
    fn new(line: &'a str, tag: &str) -> Self {
        let mut it = line.split_whitespace();
        assert_eq!(it.next(), Some(tag), "line {line:.40}");
        Tokens(it)
    }
    fn word(&mut self) -> &'a str {
        self.0.next().expect("token")
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.word(), 16).unwrap())
    }
    fn f(&mut self) -> f32 {
        f32::from_bits(u32::from_str_radix(self.word(), 16).unwrap())
    }
    fn u(&mut self) -> usize {
        self.word().parse().unwrap()
    }
}

#[test]
fn slicing_adaptive_matches_the_pin() {
    let text = read_vectors();
    let mut lines = text.lines().peekable();
    let (mut cases, mut faces_equal, mut steps, mut distances, mut profiles) = (0, 0, 0usize, 0usize, 0);
    let mut mismatches: Vec<String> = Vec::new();
    while let Some(line) = lines.next() {
        let mut t = Tokens::new(line, "P");
        let mut params = SlicingParams::default();
        params.valid = true;
        params.layer_height = t.d();
        params.min_layer_height = t.d();
        params.max_layer_height = t.d();
        params.max_suport_layer_height = params.max_layer_height;
        params.first_object_layer_height = t.d();
        params.first_print_layer_height = params.first_object_layer_height;
        params.object_print_z_min = 0.;
        params.object_print_z_max = t.d();
        let mut its = indexed_triangle_set::default();
        let mut t = Tokens::new(lines.next().unwrap(), "V");
        for _ in 0..t.u() {
            let (x, y, z) = (t.f(), t.f(), t.f());
            its.vertices.push(Vec3f::new(x, y, z));
        }
        let mut t = Tokens::new(lines.next().unwrap(), "T");
        for _ in 0..t.u() {
            its.indices.push(Vec3crd::new(t.u() as i32, t.u() as i32, t.u() as i32));
        }
        // gen.cpp: add_volume(TriangleMesh(its), ModelVolumeType::MODEL_PART, false), add_instance().
        let mut object = ModelObject::new_for_model();
        object.add_volume_mesh(ModelMesh::from_its(its), ModelVolumeType::ModelPart, false);
        object.add_instance();
        let mut sa = SlicingAdaptive::default();
        sa.set_slicing_parameters(params.clone());
        sa.prepare(&object);

        let mut t = Tokens::new(lines.next().unwrap(), "F");
        let count = t.u();
        let want: Vec<(u32, u32, u32, u32)> =
            (0..count).map(|_| (t.f().to_bits(), t.f().to_bits(), t.f().to_bits(), t.f().to_bits())).collect();
        let got: Vec<(u32, u32, u32, u32)> = sa
            .faces()
            .iter()
            .map(|f| (f.z_span.0.to_bits(), f.z_span.1.to_bits(), f.n_cos.to_bits(), f.n_sin.to_bits()))
            .collect();
        if want == got {
            faces_equal += 1;
        } else {
            let first = want.iter().zip(&got).position(|(a, b)| a != b);
            let detail = first.map(|i| format!("pin {:08x?} port {:08x?}", want[i], got[i])).unwrap_or_default();
            mismatches.push(format!("case {cases}: faces differ ({} vs {}, first at {first:?}: {detail})", want.len(), got.len()));
        }

        let quality = Tokens::new(lines.next().unwrap(), "Q").f();
        while lines.peek().is_some_and(|l| l.starts_with("N ")) {
            let mut t = Tokens::new(lines.next().unwrap(), "N");
            let (print_z, before, after, height) = (t.f(), t.u(), t.u(), t.f());
            let mut facet = before;
            let h = sa.next_layer_height(print_z, quality, &mut facet);
            if facet != after || h.to_bits() != height.to_bits() {
                mismatches.push(format!("case {cases}: next_layer_height({print_z}) = {h} facet {facet}, pin {height} facet {after}"));
            }
            steps += 1;
        }
        let mut t = Tokens::new(lines.next().unwrap(), "D");
        for _ in 0..8 {
            let (z, d) = (t.f(), t.f());
            let got = sa.horizontal_facet_distance(z);
            if got.to_bits() != d.to_bits() {
                mismatches.push(format!("case {cases}: horizontal_facet_distance({z}) = {got}, pin {d}"));
            }
            distances += 1;
        }
        let mut t = Tokens::new(lines.next().unwrap(), "R");
        let want: Vec<u64> = (0..t.u()).map(|_| t.d().to_bits()).collect();
        let got: Vec<u64> = layer_height_profile_adaptive(&params, &object, quality).iter().map(|v| v.to_bits()).collect();
        if want == got {
            profiles += 1;
        } else {
            mismatches.push(format!("case {cases}: layer_height_profile_adaptive differs ({} vs {} values)", want.len(), got.len()));
        }
        cases += 1;
    }
    println!("cases {cases}: faces equal {faces_equal}, next_layer_height steps {steps}, distances {distances}, profiles equal {profiles}");
    for m in mismatches.iter().take(20) {
        println!("{m}");
    }
    assert!(cases > 0);
    assert!(mismatches.is_empty(), "{} mismatches", mismatches.len());
}
