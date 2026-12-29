//! `Slic3r::Geometry` (Geometry.cpp) on the numbers of Snapmaker Orca's build, which has Eigen 3.3.7:
//! `tests/data/geometry.txt` holds what the C++ functions returned, each number as the bits of its double.

use libslic3r::geometry::geometry as g;
use libslic3r::geometry::geometry::eigen as e;
use libslic3r::geometry::geometry::{Transform3d, Vec3d};

fn matrix(t: &Transform3d) -> Vec<f64> {
    (0..3).flat_map(|r| (0..4).map(move |c| (r, c))).map(|at| t[at]).collect()
}

fn vector(v: Vec3d) -> Vec<f64> {
    vec![v.x, v.y, v.z]
}

/// The answer of the C++ for a matrix: each step starts from the answer of the one before it.
fn of(rows: &[f64]) -> Transform3d {
    let mut t = Transform3d::identity();
    for (i, value) in rows.iter().enumerate() {
        t[(i / 4, i % 4)] = *value;
    }
    t
}

#[test]
fn transformations_as_the_engine_computes_them() {
    libslic3r_snapmaker::install().expect("install");
    let path = std::env::var("GEOMETRY_ANSWERS").unwrap_or_else(|_| concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/geometry.txt").to_owned());
    let text = std::fs::read_to_string(path).expect("the answers");
    let mut lines = text.lines().map(|line| {
        let mut words = line.split(' ');
        let name = words.next().unwrap_or_default().to_owned();
        (name, words.map(|word| f64::from_bits(u64::from_str_radix(word, 16).expect("bits"))).collect::<Vec<f64>>())
    });
    let mut wrong = std::collections::BTreeMap::<String, usize>::new();
    let mut cases = 0;
    while let Some((name, rot)) = lines.next() {
        assert_eq!(name, "rot");
        cases += 1;
        let mut given = |expected: &str| {
            let (name, values) = lines.next().expect("a line");
            assert_eq!(name, expected);
            values
        };
        let vec = |v: &[f64]| Vec3d::new(v[0], v[1], v[2]);
        let (rot, off, sc) = (vec(&rot), vec(&given("off")), vec(&given("sc")));
        let mut check = |name: &str, ours: Vec<f64>| {
            let theirs = given(name);
            let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<u64>>();
            if bits(&ours) != bits(&theirs) {
                *wrong.entry(name.to_owned()).or_default() += 1;
            }
            theirs
        };
        let turn = |angle: f64, axis: &Vec3d| e::Quaterniond::from_angle_axis(angle, axis).to_rotation_matrix();
        check("aa", matrix(&e::transform_from_linear(&turn(rot.x, &Vec3d::new(0., 0., 1.)))));
        let ax = vec(&check("ax", Vec::new()));
        let turned = turn(rot.y, &ax);
        check("ab", matrix(&e::transform_from_linear(&turned)));
        check("eu", vector(g::extract_euler_angles(&e::transform_from_linear(&turned))));
        let rotation = of(&check("rt", matrix(&g::rotation_transform(&rot))));
        check("er", vector(g::extract_euler_angles(&rotation)));
        let assembled = of(&check("as", matrix(&g::assemble_transform(&off, &rot, &sc, &Vec3d::new(1., 1., 1.)))));
        let (r, s) = g::extract_rotation_scale(&assembled);
        check("cr", matrix(&r));
        check("cs", matrix(&s));
        let mut t = g::Transformation::new();
        t.set_offset(&off);
        t.set_rotation(&rot);
        t.set_matrix(of(&check("t1", matrix(&t.matrix()))));
        check("g1", vector(t.get_rotation()));
        t.set_scaling_factor(&sc);
        t.set_matrix(of(&check("t2", matrix(&t.matrix()))));
        let turned_by = vec(&check("g2", vector(t.get_rotation())));
        check("s2", vector(t.get_scaling_factor()));
        let tilt = g::extract_euler_angles_from_matrix(&turn(rot.z, &Vec3d::new(1., 0., 0.)));
        let tilt = vec(&check("tu", vector(tilt)));
        t.set_rotation(&(turned_by + tilt));
        t.set_matrix(of(&check("t3", matrix(&t.matrix()))));
        check("g3", vector(t.get_rotation()));
        t.set_mirror(&Vec3d::new(-1., 1., 1.));
        t.set_matrix(of(&check("t4", matrix(&t.matrix()))));
        check("mi", vector(t.get_mirror()));
        let product = of(&check("pr", matrix(&e::transform_mul(&assembled, &t.matrix()))));
        check("pv", vector(e::transform_mul_vec(&product, &off)));
        check("in", matrix(&e::transform_inverse(&product)));
    }
    wrong.remove("ax");
    assert!(cases > 0 && wrong.is_empty(), "of {cases} cases, wrong: {wrong:?}");
}
