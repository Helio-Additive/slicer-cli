//! The overloads of libslic3r's Model.hpp / Model.cpp that the port carries under their C++ names as
//! traits (model.rs, R1028), against the C++ at the pin.
//!
//! `tests/data/model_overloads/vectors.txt` is the output of `gen.cpp` beside it, which links the
//! pin's Model.cpp and runs a fixed script on one model built in code; the header of gen.cpp gives
//! the line format. The same script runs here through the traits and every line has to be the same:
//! doubles bit for bit, mesh digests, bounding boxes.

use nalgebra::Matrix3;
use libslic3r::bounding_box::BoundingBoxf3;
use libslic3r::geometry::geometry::{Axis, Transform3d, Vec3d};
use libslic3r::model::*;
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::triangle_mesh::{its_make_cube, Vec3f};
use std::sync::Arc;

type Matrix3d = Matrix3<f64>;

fn hd(v: f64) -> String {
    format!("{:016x}", v.to_bits())
}
fn hb(v: bool) -> String {
    (if v { "1" } else { "0" }).to_string()
}
fn v3(v: &Vec3d) -> String {
    format!("{} {} {}", hd(v.x), hd(v.y), hd(v.z))
}
fn bbx(b: &BoundingBoxf3) -> String {
    format!("{} {} {} {} {} {} {}", hb(b.defined), hd(b.min.x), hd(b.min.y), hd(b.min.z), hd(b.max.x), hd(b.max.y), hd(b.max.z))
}
fn hm(t: &Transform3d) -> String {
    let mut o = Vec::new();
    for r in 0..3 {
        for c in 0..4 {
            o.push(hd(t[(r, c)]));
        }
    }
    o.join(" ")
}
fn its_digest(its: &indexed_triangle_set) -> String {
    let mut h: u64 = 1469598103934665603;
    let mut mix = |v: u32| {
        for k in 0..4 {
            h ^= ((v >> (8 * k)) & 0xff) as u64;
            h = h.wrapping_mul(1099511628211);
        }
    };
    for v in &its.vertices {
        for k in 0..3 {
            mix(v[k].to_bits());
        }
    }
    for f in &its.indices {
        for k in 0..3 {
            mix(f[k] as u32);
        }
    }
    format!("{} {} {:016x}", its.vertices.len(), its.indices.len(), h)
}

fn box_its(sx: f64, sy: f64, sz: f64, ox: f32, oy: f32, oz: f32) -> indexed_triangle_set {
    let mut its = its_make_cube(sx, sy, sz);
    for v in &mut its.vertices {
        *v += Vec3f::new(ox, oy, oz);
    }
    its
}

/// gen.cpp's `z_affine`
fn z_affine(a: f64, sc: f64, tr: &Vec3d) -> Transform3d {
    let mut t = Transform3d::identity();
    let (c, s) = (a.cos(), a.sin());
    t[(0, 0)] = c * sc;
    t[(0, 1)] = -s * sc;
    t[(1, 0)] = s * sc;
    t[(1, 1)] = c * sc;
    t[(2, 2)] = sc;
    t[(0, 3)] = tr.x;
    t[(1, 3)] = tr.y;
    t[(2, 3)] = tr.z;
    t
}

fn mat(v: &ModelVolume) -> String {
    hm(&v.get_matrix(false, false, false, false))
}
fn imat(i: &ModelInstance) -> String {
    hm(&i.get_matrix(false, false, false, false))
}

fn run() -> Vec<String> {
    let mut o = Vec::new();
    let mut m = Model::new();
    let ob = m.add_object_new();
    ob.add_volume_mesh(ModelMesh::from_its(box_its(10.0, 20.0, 30.0, 0.0, 0.0, 0.0)), ModelVolumeType::ModelPart, true);
    ob.add_instance().set_offset(&Vec3d::new(5.0, 6.0, 0.0));

    // Model.cpp:1614-1620, 1622-1630
    let i0 = ob.instances[0].clone();
    let line = imat(<ModelObject as ModelObjectAddInstance<&ModelInstance>>::add_instance(ob, &i0));
    o.push(format!("add_instance_copy {} {}", ob.instances.len(), line));
    let args = (&Vec3d::new(1.0, 2.0, 3.0), &Vec3d::new(1.5, 2.0, 0.5), &Vec3d::new(0.1, 0.2, 0.3), &Vec3d::new(1.0, -1.0, 1.0));
    let line = imat(<ModelObject as ModelObjectAddInstance<_>>::add_instance(ob, args));
    o.push(format!("add_instance_with {} {}", ob.instances.len(), line));

    // Model.cpp:1789-1797, 1805-1814
    let i2 = ob.instances[2].clone();
    o.push(format!(
        "instance_bbox {} {}",
        bbx(&<ModelObject as ModelObjectInstanceBoxes>::instance_bounding_box(ob, &i2, false)),
        bbx(&<ModelObject as ModelObjectInstanceBoxes>::instance_bounding_box(ob, &i2, true))
    ));
    o.push(format!(
        "instance_hull_bbox {} {}",
        bbx(&<ModelObject as ModelObjectInstanceBoxes>::instance_convex_hull_bounding_box(ob, &i2, false)),
        bbx(&<ModelObject as ModelObjectInstanceBoxes>::instance_convex_hull_bounding_box(ob, &i2, true))
    ));

    // Model.hpp:1506, 1527; Model.cpp:4012-4016
    {
        let i1 = &mut ob.instances[1];
        <ModelInstance as AxisTransformationSetters>::set_offset(i1, Axis::X, 7.5);
        <ModelInstance as AxisTransformationSetters>::set_scaling_factor(i1, Axis::Y, 2.0);
        <ModelInstance as AxisTransformationSetters>::set_mirror(i1, Axis::Z, -1.0);
        o.push(format!("instance_axis {}", imat(i1)));
    }

    // Model.hpp:1137, 1148, 1155
    {
        let v = &mut ob.volumes[0];
        <ModelVolume as AxisTransformationSetters>::set_offset(v, Axis::Y, -3.25);
        <ModelVolume as AxisTransformationSetters>::set_scaling_factor(v, Axis::Z, 0.5);
        <ModelVolume as AxisTransformationSetters>::set_mirror(v, Axis::X, -1.0);
        o.push(format!("volume_axis {}", mat(v)));

        // Model.hpp:1085, 1088, 1089; Model.cpp:3865-3874
        <ModelVolume as ModelVolumeScalarOverloads>::translate(v, 1.0, 2.0, 3.0);
        o.push(format!("volume_translate {}", mat(v)));
        <ModelVolume as GeometryScalarOverloads>::scale(v, 1.1, 0.9, 1.0);
        o.push(format!("volume_scale3 {}", mat(v)));
        <ModelVolume as ModelVolumeScalarOverloads>::scale(v, 1.25);
        o.push(format!("volume_scale1 {}", mat(v)));
        <ModelVolume as GeometryScalarOverloads>::rotate(v, 0.3, Axis::Z);
        o.push(format!("volume_rotate {}", mat(v)));

        // Model.cpp:3622-3624
        <ModelVolume as ModelVolumeMatrixOverloads>::set_transformation(v, &z_affine(0.4, 1.5, &Vec3d::new(2.0, 3.0, 4.0)));
        o.push(format!("volume_set_transformation {}", mat(v)));
    }

    // Model.hpp:482; Model.cpp:1940-1947
    <ModelObject as GeometryScalarOverloads>::scale(ob, 1.5, 1.0, 2.0);
    o.push(format!("object_scale {} {} {}", mat(&ob.volumes[0]), imat(&ob.instances[0]), bbx(&ob.instance_bounding_box(0, false))));
    <ModelObject as GeometryScalarOverloads>::rotate(ob, 0.5, Axis::X);
    o.push(format!("object_rotate {} {}", mat(&ob.volumes[0]), bbx(&ob.instance_bounding_box(0, false))));

    {
        let v = &mut ob.volumes[0];
        // Model.cpp:3917-3927
        let mm = Matrix3d::new(1.0, 0.25, 0.0, -0.5, 1.5, 0.0, 0.0, 0.125, 0.75);
        <ModelVolume as ModelVolumeMatrixOverloads>::transform_this_mesh(v, &mm, true);
        o.push(format!("transform_this_mesh {} {}", its_digest(&v.mesh().its), bbx(&v.get_convex_hull().bounding_box())));

        // Model.hpp:1096
        <ModelVolume as ModelVolumeMatrixOverloads>::scale_geometry_after_creation(v, 1.5);
        o.push(format!("scale_geometry_after_creation {} {}", its_digest(&v.mesh().its), bbx(&v.get_convex_hull().bounding_box())));

        // Model.hpp:990, 994
        let tm = ModelMesh::from_its(box_its(2.0, 2.0, 2.0, 1.0, 1.0, 1.0));
        <ModelVolume as ModelVolumeSetMesh<&ModelMesh>>::set_mesh(v, &tm);
        o.push(format!("set_mesh_copy {}", its_digest(&v.mesh().its)));
        let sp = Arc::new(ModelMesh::from_its(box_its(3.0, 1.0, 2.0, 0.0, 0.0, 0.0)));
        <ModelVolume as ModelVolumeSetMesh<Arc<ModelMesh>>>::set_mesh(v, sp);
        o.push(format!("set_mesh_shared {}", its_digest(&v.mesh().its)));
    }

    // Model.cpp:701-717
    let id2 = m.add_object_new().id();
    let r0 = <Model as ModelDeleteObject<libslic3r::object_id::ObjectID>>::delete_object(&mut m, libslic3r::object_id::ObjectID::default());
    let r1 = <Model as ModelDeleteObject<libslic3r::object_id::ObjectID>>::delete_object(&mut m, id2);
    let r2 = <Model as ModelDeleteObject<libslic3r::object_id::ObjectID>>::delete_object(&mut m, id2);
    o.push(format!("delete_object {} {} {} {}", hb(r0), hb(r1), hb(r2), m.objects.len()));

    // Model.cpp:796-807
    let model_id = m.id();
    {
        let a = m.add_material("a");
        a.attributes.insert("name".into(), "first".into());
        a.attributes.insert("colour".into(), "red".into());
    }
    let a = m.materials.get("a").unwrap().clone();
    let (len_b, red, owned) = {
        let b = <Model as ModelAddMaterial<(&str, &ModelMaterial)>>::add_material(&mut m, ("b", &a));
        (b.attributes.len(), b.attributes.get("colour").map(String::as_str) == Some("red"), b.get_model() == Some(model_id))
    };
    o.push(format!("add_material {} {} {} {}", m.materials.len(), len_b, hb(red), hb(owned)));
    let b = m.materials.get("b").unwrap().clone();
    let len_c = <Model as ModelAddMaterial<(&str, &ModelMaterial)>>::add_material(&mut m, ("a", &b)).attributes.len();
    o.push(format!("add_material_replace {} {}", m.materials.len(), len_c));
    o
}

#[test]
fn model_overloads_equal_the_pin() {
    let expected: Vec<String> = include_str!("data/model_overloads/vectors.txt").lines().map(str::to_owned).collect();
    let actual = run();
    assert_eq!(actual.len(), expected.len(), "line count");
    let differing: Vec<String> = actual
        .iter()
        .zip(&expected)
        .filter(|(a, e)| a != e)
        .map(|(a, e)| format!("port {a}\npin  {e}"))
        .collect();
    assert!(differing.is_empty(), "{} lines differ:\n{}", differing.len(), differing.join("\n"));
}
