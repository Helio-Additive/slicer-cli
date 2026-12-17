//! `ModelObject::make_boolean` (Model.cpp 1429-1448, R1051) on mcut-min against the engine's own
//! compiled function, which links the engine's libmcut.a:
//! tests/data/model_object_make_boolean/gen.cpp builds two objects of two models (cubes, spheres
//! and cylinders with float vertices; instances moved, turned and scaled; an object of two
//! volumes, which is refused; an object of two instances; a cut object away from the object; a
//! cut object or an object without an instance, i.e. an empty mesh) and calls
//! `object->make_boolean(cut_object, op)` with UNION, A_NOT_B, INTERSECTION and B_NOT_A. The
//! return value, the number of volumes afterwards and every volume's name, type, matrix (the
//! centring of `add_volume(const TriangleMesh&)`, bit for bit) and mesh must be the engine's.

use std::fmt::Write as _;
use std::io::Read;

use libslic3r::geometry::geometry::Vec3d;
use libslic3r::mesh_boolean::mcut::McutMinApi;
use libslic3r::model::{Model, ModelMesh, ModelVolumeType};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::triangle_mesh::{Vec3f, Vec3i};

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

/// the generator's `Hashed::emit`: FNV-1a of the block's text and its line count
fn hashed(out: &mut String, tag: &str, text: &str) {
    let mut h: u64 = 1469598103934665603;
    let mut lines = 0usize;
    for c in text.bytes() {
        h = (h ^ c as u64).wrapping_mul(1099511628211);
        lines += (c == b'\n') as usize;
    }
    writeln!(out, "S# {tag} {h:016x} {lines}").unwrap();
}

fn read_its(lines: &[&str], i: &mut usize) -> indexed_triangle_set {
    let t: Vec<usize> = lines[*i].split(' ').skip(1).map(|t| t.parse().unwrap()).collect();
    *i += 1;
    let mut its = indexed_triangle_set::default();
    for _ in 0..t[0] {
        let f: Vec<&str> = lines[*i].split(' ').collect();
        assert_eq!(f[0], "V");
        its.vertices.push(Vec3f::new(hf(f[1]), hf(f[2]), hf(f[3])));
        *i += 1;
    }
    for _ in 0..t[1] {
        let f: Vec<&str> = lines[*i].split(' ').collect();
        assert_eq!(f[0], "I");
        its.indices.push(Vec3i::new(f[1].parse().unwrap(), f[2].parse().unwrap(), f[3].parse().unwrap()));
        *i += 1;
    }
    its
}

fn hash_its(out: &mut String, its: &indexed_triangle_set) {
    writeln!(out, "M {} {}", its.vertices.len(), its.indices.len()).unwrap();
    let mut t = String::new();
    for v in its.vertices.iter() {
        writeln!(t, "{:08x} {:08x} {:08x}", v[0].to_bits(), v[1].to_bits(), v[2].to_bits()).unwrap();
    }
    for f in its.indices.iter() {
        writeln!(t, "{} {} {}", f[0], f[1], f[2]).unwrap();
    }
    hashed(out, "its", &t);
}

/// the generator's `build`: an object of a model of its own, from an "O" block
fn read_object(lines: &[&str], i: &mut usize) -> Model {
    let o: Vec<&str> = lines[*i].split(' ').collect();
    assert_eq!(o[0], "O", "line {}: {}", *i, lines[*i]);
    let volumes: usize = o[2].parse().unwrap();
    let instances: usize = o[3].parse().unwrap();
    *i += 1;
    let mut model = Model::new();
    let mo = model.add_object_new();
    mo.name = o[1].to_string();
    for _ in 0..volumes {
        let its = read_its(lines, i);
        // `mo->add_volume(TriangleMesh(its))`: the const reference overload, a centred model part
        mo.add_volume_mesh(ModelMesh::from_its(its), ModelVolumeType::ModelPart, true);
    }
    for _ in 0..instances {
        let n: Vec<f64> = lines[*i].split(' ').skip(1).map(hd).collect();
        assert_eq!(n.len(), 9);
        *i += 1;
        let mi = mo.add_instance();
        mi.set_offset(&Vec3d::new(n[0], n[1], n[2]));
        mi.set_rotation(&Vec3d::new(n[3], n[4], n[5]));
        mi.set_scaling_factor(&Vec3d::new(n[6], n[7], n[8]));
    }
    model
}

#[test]
fn model_object_make_boolean_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/model_object_make_boolean/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    // mcut's own banner and kernel prints go to the same stdout
    let lines: Vec<&str> = text.lines().filter(|l| !l.starts_with("NOTE: MCUT") && !l.starts_with("[mcut-kernel]")).collect();
    let api = McutMinApi;
    let (mut cases, mut refused, mut emptied, mut with_volume) = (0usize, 0usize, 0usize, 0usize);
    let mut i = 0usize;
    while i < lines.len() {
        let head: Vec<&str> = lines[i].split(' ').collect();
        assert_eq!(head[0], "C", "line {i}: {} (a case the library did not finish?)", lines[i]);
        let c: usize = head[1].parse().unwrap();
        let op = head[2];
        i += 1;
        let mut model_a = read_object(&lines, &mut i);
        let model_b = read_object(&lines, &mut i);
        let start = i;
        while !lines[i].starts_with("E ") {
            i += 1;
        }
        let want: Vec<&str> = lines[start..i].to_vec();
        i += 1;

        let oa = &mut model_a.objects[0];
        let ret = oa.make_boolean(&api, &model_b.objects[0], op);
        let mut out = String::new();
        writeln!(out, "R {} {}", ret as i32, oa.volumes.len()).unwrap();
        for v in oa.volumes.iter() {
            writeln!(out, "U {} {}", if v.name.is_empty() { "-" } else { &v.name }, v.type_() as i32).unwrap();
            let m = v.matrix();
            write!(out, "Y").unwrap();
            for r in 0..3 {
                for k in 0..4 {
                    write!(out, " {:016x}", m[(r, k)].to_bits()).unwrap();
                }
            }
            writeln!(out).unwrap();
            hash_its(&mut out, &v.mesh().its);
        }
        refused += !ret as usize;
        emptied += (ret && oa.volumes.is_empty()) as usize;
        with_volume += (ret && !oa.volumes.is_empty()) as usize;

        let got: Vec<&str> = out.lines().collect();
        assert_eq!(got.len(), want.len(), "case {c} ({op}): line count\n{out}");
        for (k, (g, w)) in got.iter().zip(want.iter()).enumerate() {
            assert_eq!(g, w, "case {c} ({op}), line {k} of its output");
        }
        cases += 1;
    }
    assert!(cases >= 96 && refused >= 12 && emptied >= 24 && with_volume >= 50, "{cases} {refused} {emptied} {with_volume}");
    println!("model_object_make_boolean_native_parity: {cases} cases equal ({refused} refused, {emptied} left without a volume, {with_volume} with the result's volume)");
}
