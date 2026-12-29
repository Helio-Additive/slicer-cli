//! Orient.cpp 656-740 against the pin (tests/data/orient_model/gen.cpp, slicer_cli's own build): on 120 meshes (cubes,
//! cylinders, spheres, cones, two-part meshes, tilted copies) in a ModelObject of one or two instances (offsets,
//! rotations, scales), with or without the object's `support_threshold_angle`:
//! - `orient(ModelObject*)` (orient_model_object::orient): every volume's matrix, every instance's matrix and assemble
//!   matrix and the object's origin_translation after `obj->rotate(angle, axis)` and `ensure_on_bed()`;
//! - `orient(ModelInstance*)` (orient_model_instance::orient) on the first instance: every instance's matrix;
//! - `orient(OrientMeshs&, excludes, params)` (`_orient`) on the object's mesh, with the plain loop and with
//!   `params.parallel` (Euler angles, and for a mesh with a cooling fan `find_cooling_direction2` and its rotation):
//!   orientation, axis, angle, rotation matrix, Euler angles and the vertical ones.
//! Each AutoOrienter runs the port's own preprocess() (the convex hull on qhull 2020.2 "Qt") and process(). Every
//! double bit for bit.
use libslic3r::config::ConfigOptionInt;
use libslic3r::geometry::geometry::{Transform3d, Vec3d};
use libslic3r::model::{Model, ModelMesh, ModelVolumeType};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::orient::{orient, orient_model_instance, orient_model_object, OrientMesh, OrientMeshs, OrientParams};
use std::io::Read;

type Vec3f = nalgebra::Vector3<f32>;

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
    fn i32(&mut self) -> i32 {
        self.word().parse().unwrap()
    }
    fn f(&mut self) -> f32 {
        f32::from_bits(u32::from_str_radix(self.word(), 16).unwrap())
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.word(), 16).unwrap())
    }
    fn v3d(&mut self) -> Vec3d {
        Vec3d::new(self.d(), self.d(), self.d())
    }
}

struct Inst {
    offset: Vec3d,
    rotation: Vec3d,
    scale: Vec3d,
}

/// gen.cpp `build`
fn build(model: &mut Model, its: &indexed_triangle_set, angle: i32, insts: &[Inst]) {
    let o = model.add_object_new();
    o.add_volume_mesh(ModelMesh::from_its(its.clone()), ModelVolumeType::ModelPart, true);
    if angle >= 0 {
        o.config.set_key_value("support_threshold_angle", Box::new(ConfigOptionInt::with_value(angle)));
    }
    for inst in insts {
        let i = o.add_instance();
        i.set_offset(&inst.offset);
        i.set_rotation(&inst.rotation);
        i.set_scaling_factor(&inst.scale);
    }
}

fn pt(out: &mut Vec<u64>, t: &Transform3d) {
    for r in 0..3 {
        for c in 0..4 {
            out.push(t[(r, c)].to_bits());
        }
    }
}

fn pv(out: &mut Vec<u64>, v: &Vec3d) {
    out.extend([v.x.to_bits(), v.y.to_bits(), v.z.to_bits()]);
}

fn pm3(out: &mut Vec<u64>, m: &nalgebra::Matrix3<f64>) {
    for r in 0..3 {
        for c in 0..3 {
            out.push(m[(r, c)].to_bits());
        }
    }
}

/// The words after a section letter, as bits (the counts too).
fn section(words: &[&str]) -> Vec<u64> {
    words.iter().map(|w| if w.len() == 16 { u64::from_str_radix(w, 16).unwrap() } else { w.parse::<u64>().unwrap() }).collect()
}

#[test]
fn orient_model_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/orient_model/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad_obj, mut bad_inst, mut bad_meshes, mut parallel_fan) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        if !row.starts_with("C ") {
            continue;
        }
        let (lhs, rhs) = row.split_once(" = ").expect("=");
        let mut r = Reader { t: lhs.split_ascii_whitespace().collect(), at: 1 };
        let _c = r.usize();
        let nv = r.usize();
        let vertices: Vec<Vec3f> = (0..nv).map(|_| Vec3f::new(r.f(), r.f(), r.f())).collect();
        let nf = r.usize();
        let indices = (0..nf).map(|_| nalgebra::Vector3::new(r.i32(), r.i32(), r.i32())).collect();
        let its = indexed_triangle_set { vertices, indices, ..Default::default() };
        let angle = r.i32();
        let ni = r.usize();
        let insts: Vec<Inst> = (0..ni).map(|_| Inst { offset: r.v3d(), rotation: r.v3d(), scale: r.v3d() }).collect();
        let parallel = r.usize() == 1;
        let fan = r.usize() == 1;
        let cool = r.v3d();
        let overhang = r.d();

        let w: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let io = w.iter().position(|x| *x == "O").unwrap();
        let ii = w.iter().position(|x| *x == "I").unwrap();
        let im = w.iter().position(|x| *x == "M").unwrap();
        let (want_o, want_i, want_m) = (section(&w[io + 1..ii]), section(&w[ii + 1..im]), section(&w[im + 1..]));

        // orient(ModelObject*)
        let mut got_o = Vec::new();
        {
            let mut model = Model::new();
            build(&mut model, &its, angle, &insts);
            let o = &mut model.objects[0];
            orient_model_object::orient(o);
            got_o.push(o.volumes.len() as u64);
            for v in &o.volumes {
                pt(&mut got_o, &v.get_matrix(false, false, false, false));
            }
            got_o.push(o.instances.len() as u64);
            for i in &o.instances {
                pt(&mut got_o, &i.get_matrix(false, false, false, false));
                pt(&mut got_o, &i.get_assemble_transformation().get_matrix(false, false, false, false));
            }
            pv(&mut got_o, &o.origin_translation);
        }
        // orient(ModelInstance*)
        let mut got_i = Vec::new();
        {
            let mut model = Model::new();
            build(&mut model, &its, angle, &insts);
            let o = &mut model.objects[0];
            orient_model_instance::orient(o, 0);
            got_i.push(o.instances.len() as u64);
            for i in &o.instances {
                pt(&mut got_i, &i.get_matrix(false, false, false, false));
            }
        }
        // orient(OrientMeshs&, excludes, params)
        let mut got_m = Vec::new();
        {
            let mut model = Model::new();
            build(&mut model, &its, angle, &insts);
            let mut om = OrientMesh::default();
            om.mesh = model.objects[0].mesh().to_triangle_mesh();
            om.overhang_angle = overhang;
            om.has_cooling_fan = fan;
            om.cooling_direction = cool;
            om.name = "m".to_string();
            let mut meshes: OrientMeshs = vec![om];
            let mut params = OrientParams::default();
            params.parallel = parallel;
            orient(&mut meshes, &Vec::new(), &params, &mut |_, _| {}, &|| false);
            let om = &meshes[0];
            pv(&mut got_m, &om.orientation);
            pv(&mut got_m, &om.axis);
            got_m.push(om.angle.to_bits());
            pm3(&mut got_m, &om.rotation_matrix);
            pv(&mut got_m, &om.euler_angles);
            pv(&mut got_m, &om.orientation_vertical);
            pv(&mut got_m, &om.axis_vertical);
            got_m.push(om.angle_vertical.to_bits());
            pm3(&mut got_m, &om.rotation_matrix_vertical);
        }
        cases += 1;
        if parallel && fan {
            parallel_fan += 1;
        }
        let mut note = |what: &str, got: &[u64], want: &[u64]| {
            let k = got.iter().zip(want).position(|(a, b)| a != b).unwrap_or(got.len().min(want.len()));
            first.get_or_insert(format!("line {} {what}: first difference at word {k} (got {:?}, want {:?}; {} / {} words)", ln + 1, got.get(k).map(|b| f64::from_bits(*b)), want.get(k).map(|b| f64::from_bits(*b)), got.len(), want.len()));
        };
        if got_o != want_o {
            bad_obj += 1;
            note("orient(ModelObject*)", &got_o, &want_o);
        }
        if got_i != want_i {
            bad_inst += 1;
            note("orient(ModelInstance*)", &got_i, &want_i);
        }
        if got_m != want_m {
            bad_meshes += 1;
            note("orient(OrientMeshs)", &got_m, &want_m);
        }
    }
    eprintln!("orient_model: {cases} objects ({parallel_fan} parallel with a cooling fan); orient(ModelObject*) differs in {bad_obj}, orient(ModelInstance*) in {bad_inst}, orient(OrientMeshs) in {bad_meshes}");
    assert_eq!(cases, 120);
    assert_eq!((bad_obj, bad_inst, bad_meshes), (0, 0, 0), "{}", first.unwrap_or_default());
}
