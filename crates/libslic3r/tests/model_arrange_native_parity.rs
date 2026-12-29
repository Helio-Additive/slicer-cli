//! Native parity of ModelArrange.cpp / .hpp (R1041): get_arrange_polys, apply_arrange_polys, duplicate,
//! duplicate_objects, arrange_objects and the arranged duplicate_objects on one Model, against
//! `tests/data/model_arrange/vectors.txt` (gen.cpp beside it, linked against the pinned libslic3r): the arrange
//! polygons, every instance's offset and Z rotation bit for bit, the return values and the VirtualBedFn calls.

use libslic3r::geometry::geometry::Vec3d;
use libslic3r::geometry::{Point, Points};
use libslic3r::model::*;
use libslic3r::model_arrange::{
    apply_arrange_polys, arrange_objects, duplicate, duplicate_objects, duplicate_objects_arranged, get_arrange_polys,
    ArrangePolygon, ArrangePolygons,
};
use libslic3r::triangle_mesh::its_make_cube;

fn build() -> Model {
    let mut m = Model::new();
    {
        let a = m.add_object_new();
        a.add_volume_mesh(ModelMesh::from_its(its_make_cube(20.0, 20.0, 20.0)), ModelVolumeType::ModelPart, true);
        a.add_instance().set_offset(&Vec3d::new(50.0, 50.0, 0.0));
        let a1 = a.add_instance();
        a1.set_offset(&Vec3d::new(120.0, 60.0, 0.0));
        a1.set_rotation(&Vec3d::new(0.0, 0.0, 0.3));
    }
    {
        let b = m.add_object_new();
        b.add_volume_mesh(ModelMesh::from_its(its_make_cube(10.0, 30.0, 15.0)), ModelVolumeType::ModelPart, true);
        b.add_instance().set_offset(&Vec3d::new(100.0, 150.0, 0.0));
    }
    m
}

fn hex(v: f64) -> String {
    if v == 0.0 {
        return if v.is_sign_negative() { "-0x0p+0".into() } else { "0x0p+0".into() };
    }
    let bits = v.to_bits();
    let sign = if bits >> 63 == 1 { "-" } else { "" };
    let exp = ((bits >> 52) & 0x7ff) as i64 - 1023;
    let mut mant = format!("{:013x}", bits & ((1u64 << 52) - 1));
    while mant.ends_with('0') {
        mant.pop();
    }
    if mant.is_empty() {
        format!("{sign}0x1p{exp:+}")
    } else {
        format!("{sign}0x1.{mant}p{exp:+}")
    }
}

fn offsets(out: &mut Vec<String>, tag: &str, m: &Model) {
    for (o, object) in m.objects.iter().enumerate() {
        for i in &object.instances {
            let off = i.get_offset();
            out.push(format!("{tag} {o} {} {} {} {}", hex(off.x), hex(off.y), hex(off.z), hex(i.get_rotation().z)));
        }
    }
}

/// libslic3r.h `scaled<coord_t>(v)`: `coord_t(v / SCALING_FACTOR)`, truncated, as gen.cpp's `scaled(...)`.
fn scaled(v: f64) -> i64 {
    (v / libslic3r::libslic3r::scaling_factor()) as i64
}

fn bed() -> Points {
    let s = scaled(256.0);
    vec![Point::new(0, 0), Point::new(s, 0), Point::new(s, s), Point::new(0, s)]
}

#[test]
fn model_arrange_matches_the_pin() {
    let mut out: Vec<String> = Vec::new();
    {
        let mut m = build();
        let mut instances = Vec::new();
        let mut polys = get_arrange_polys(&m, &mut instances);
        for ap in &polys {
            let mut line = format!("poly {}", ap.poly.contour.points.len());
            for p in &ap.poly.contour.points {
                line += &format!(" {} {}", p.x, p.y);
            }
            line += &format!(" t {} {} r {}", ap.translation.x, ap.translation.y, hex(ap.rotation));
            out.push(line);
        }
        polys[0].translation = Point::new(scaled(30.0), scaled(40.0));
        polys[0].rotation = 0.5;
        polys[0].bed_idx = 0;
        polys[1].bed_idx = 1;
        polys[2].bed_idx = -1;
        let mut calls = 0;
        let mut count = |_: &mut ArrangePolygon| calls += 1;
        let ret = apply_arrange_polys(&mut polys, &mut m, &instances, Some(&mut count));
        out.push(format!("apply {} {calls}", ret as i32));
        offsets(&mut out, "applied", &m);
    }
    {
        let mut m = build();
        let params = libslic3r::arrange::ArrangeParams::default();
        let mut calls = 0;
        let mut beds: Vec<i32> = Vec::new();
        let mut count = |ap: &mut ArrangePolygon| {
            calls += 1;
            beds.push(ap.bed_idx);
        };
        let ret = arrange_objects(&mut m, &bed(), &params, Some(&mut count));
        for b in &beds {
            out.push(format!("offbed {b}"));
        }
        out.push(format!("arrange {} {calls}", ret as i32));
        offsets(&mut out, "arranged", &m);
    }
    {
        let mut m = build();
        duplicate_objects(&mut m, 3);
        offsets(&mut out, "dupobj", &m);
    }
    {
        let mut m = build();
        let mut copies: ArrangePolygons = vec![ArrangePolygon::default(), ArrangePolygon::default()];
        copies[0].translation = Point::new(scaled(10.0), scaled(20.0));
        copies[0].bed_idx = 0;
        copies[1].translation = Point::new(scaled(-5.0), scaled(7.0));
        copies[1].bed_idx = 2;
        let mut calls = 0;
        let mut count = |_: &mut ArrangePolygon| calls += 1;
        duplicate(&mut m, &mut copies, Some(&mut count));
        out.push(format!("dup {calls}"));
        offsets(&mut out, "dup", &m);
    }
    {
        let mut m = build();
        let params = libslic3r::arrange::ArrangeParams::default();
        let mut calls = 0;
        let mut count = |_: &mut ArrangePolygon| calls += 1;
        duplicate_objects_arranged(&mut m, 2, &bed(), &params, Some(&mut count));
        out.push(format!("duparr {calls}"));
        offsets(&mut out, "duparr", &m);
    }
    let want = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/model_arrange/vectors.txt")).unwrap();
    let want: Vec<&str> = want.lines().collect();
    for (k, (g, w)) in out.iter().zip(want.iter()).enumerate() {
        assert_eq!(g, w, "line {}", k + 1);
    }
    assert_eq!(out.len(), want.len());
}
