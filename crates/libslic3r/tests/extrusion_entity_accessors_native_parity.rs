//! The accessors of `ExtrusionPath`, `ExtrusionMultiPath` and `ExtrusionLoop` (ExtrusionEntity.hpp / .cpp) against
//! the C++ at the pin: `size`, `empty`, `is_closed`, `min_mm3_per_mm`, `collect_polylines`, `reverse`,
//! `set_overhang_degree` / `get_overhang_degree`, `set_curve_degree` / `get_curve_degree`, `can_merge`, `role`,
//! `can_reverse` / `set_reverse`, `is_force_no_extrusion` / `set_force_no_extrusion` and `set_extrusion_role` of a path
//! (ExtrusionEntity.hpp 316-373, ExtrusionEntity.cpp 70-80); `size`, `empty`, `role`, `collect_polylines`,
//! `is_loop`, `can_reverse` and `set_reverse` of a multi-path (ExtrusionEntity.hpp 453-479); `role`, `loop_role`,
//! `set_loop_role`, `collect_polylines`, `is_loop` and `can_reverse` of a loop (ExtrusionEntity.hpp 506-552).
//!
//! `tests/data/extrusion_entity_accessors/vectors.txt.gz` is the output of `gen.cpp` beside it; the header of gen.cpp
//! describes the lines. Integers have to be equal, doubles bit-equal.

use libslic3r::extrusion_entity::{ExtrusionEntity, ExtrusionLoop, ExtrusionLoopRole, ExtrusionMultiPath, ExtrusionPath, ExtrusionRole};
use libslic3r::geometry::{Point, Polyline};
use std::io::Read;

const ROLES: [ExtrusionRole; 22] = [
    ExtrusionRole::None,
    ExtrusionRole::Perimeter,
    ExtrusionRole::ExternalPerimeter,
    ExtrusionRole::OverhangPerimeter,
    ExtrusionRole::InternalInfill,
    ExtrusionRole::SolidInfill,
    ExtrusionRole::FloatingVerticalShell,
    ExtrusionRole::TopSolidInfill,
    ExtrusionRole::BottomSurface,
    ExtrusionRole::Ironing,
    ExtrusionRole::BridgeInfill,
    ExtrusionRole::GapFill,
    ExtrusionRole::Skirt,
    ExtrusionRole::Brim,
    ExtrusionRole::SupportMaterial,
    ExtrusionRole::SupportMaterialInterface,
    ExtrusionRole::SupportTransition,
    ExtrusionRole::SupportIroning,
    ExtrusionRole::WipeTower,
    ExtrusionRole::Custom,
    ExtrusionRole::Flush,
    ExtrusionRole::Mixed,
];

fn role_index(role: ExtrusionRole) -> i64 {
    ROLES.iter().position(|&r| r == role).expect("role") as i64
}

struct Tok<'a> {
    t: Vec<&'a str>,
    k: usize,
}
impl<'a> Tok<'a> {
    fn new(line: &'a str) -> Self {
        Tok { t: line.split_ascii_whitespace().collect(), k: 0 }
    }
    fn s(&mut self) -> &'a str {
        self.k += 1;
        self.t[self.k - 1]
    }
    fn bar(&mut self) {
        assert_eq!(self.s(), "|");
    }
    fn i(&mut self) -> i64 {
        self.s().parse().expect("integer")
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).expect("double"))
    }
    fn f(&mut self) -> f32 {
        f32::from_bits(u32::from_str_radix(self.s(), 16).expect("float"))
    }
    fn pts(&mut self) -> Vec<Point> {
        let n = self.i() as usize;
        (0..n)
            .map(|_| {
                let x = self.i();
                let y = self.i();
                Point::new(x, y)
            })
            .collect()
    }
    fn polylines(&mut self) -> Vec<Vec<Point>> {
        let n = self.i() as usize;
        (0..n).map(|_| self.pts()).collect()
    }
}

/// `<role> <mm3> <width> <height> <points>` (gen.cpp ppath; ExtrusionEntity.hpp 229 with overhang 0, curve 0).
fn read_path(t: &mut Tok) -> ExtrusionPath {
    let role = ROLES[t.i() as usize];
    let mm3 = t.d();
    let width = t.f();
    let height = t.f();
    let mut path = ExtrusionPath::with_overhang(0.0, 0, role, mm3, width as f64, height as f64);
    *path.polyline.points_mut() = t.pts();
    path
}

fn points_of(polylines: &[Polyline]) -> Vec<Vec<Point>> {
    polylines.iter().map(|pl| pl.points().to_vec()).collect()
}

#[test]
fn extrusion_entity_accessors_native_parity() {
    let path = format!("{}/tests/data/extrusion_entity_accessors/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(&path).expect("vectors")).read_to_string(&mut text).expect("gzip");
    let (mut paths, mut multis, mut loops) = (0usize, 0usize, 0usize);
    for (n, line) in text.lines().enumerate() {
        let mut t = Tok::new(line);
        match t.s() {
            "P" => {
                let p = read_path(&mut t);
                t.bar();
                assert_eq!(p.size() as i64, t.i(), "line {n}: size");
                assert_eq!(p.empty() as i64, t.i(), "line {n}: empty");
                assert_eq!(p.is_closed() as i64, t.i(), "line {n}: is_closed");
                assert_eq!(p.min_mm3_per_mm().to_bits(), t.d().to_bits(), "line {n}: min_mm3_per_mm");
                let mut collected = Vec::new();
                ExtrusionEntity::collect_polylines(&p, &mut collected);
                assert_eq!(collected.len() as i64, t.i(), "line {n}: collect_polylines");
                if let Some(pl) = collected.first() {
                    assert_eq!(pl.points(), p.polyline.points(), "line {n}: collected polyline");
                }
                t.bar();
                let mut r = p.clone();
                r.reverse();
                assert_eq!(r.polyline.points().to_vec(), t.pts(), "line {n}: reverse");
                t.bar();
                for k in -3..=13 {
                    let mut q = p.clone();
                    q.set_overhang_degree(k);
                    assert_eq!(q.get_overhang_degree() as i64, t.i(), "line {n}: overhang degree {k}");
                }
                t.bar();
                for k in -3..=13 {
                    let mut q = p.clone();
                    q.set_curve_degree(k);
                    assert_eq!(q.get_curve_degree() as i64, t.i(), "line {n}: curve degree {k}");
                }
                t.bar();
                for v in 0..9 {
                    let mut o = p.clone();
                    match v {
                        1 => o.curve_degree += 1,
                        2 => o.mm3_per_mm *= 2.0,
                        // `width += 0.5f` / `height += 0.5f` on the float members
                        3 => o.width = (o.width as f32 + 0.5f32) as f64,
                        4 => o.height = (o.height as f32 + 0.5f32) as f64,
                        5 => o.set_reverse(),
                        6 => o.set_extrusion_role(ROLES[((role_index(p.role) + 1) % 22) as usize]),
                        7 => o.set_force_no_extrusion(true),
                        8 => o.smooth_speed = 5.0,
                        _ => {}
                    }
                    assert_eq!(p.can_merge(&o) as i64, t.i(), "line {n}: can_merge variant {v}");
                }
                t.bar();
                let mut q = p.clone();
                assert_eq!(role_index(ExtrusionEntity::role(&q)), t.i(), "line {n}: role");
                assert_eq!(q.can_reverse() as i64, t.i(), "line {n}: can_reverse");
                assert_eq!(q.is_force_no_extrusion() as i64, t.i(), "line {n}: is_force_no_extrusion");
                q.set_reverse();
                q.set_force_no_extrusion(true);
                q.set_extrusion_role(ROLES[((role_index(p.role) + 5) % 22) as usize]);
                assert_eq!(role_index(ExtrusionEntity::role(&q)), t.i(), "line {n}: role after set_extrusion_role");
                assert_eq!(q.can_reverse() as i64, t.i(), "line {n}: can_reverse after set_reverse");
                assert_eq!(q.is_force_no_extrusion() as i64, t.i(), "line {n}: is_force_no_extrusion after set");
                q.set_force_no_extrusion(false);
                assert_eq!(q.is_force_no_extrusion() as i64, t.i(), "line {n}: is_force_no_extrusion after reset");
                paths += 1;
            }
            "M" => {
                let count = t.i() as usize;
                let mut m = ExtrusionMultiPath::new();
                m.paths = (0..count).map(|_| read_path(&mut t)).collect();
                t.bar();
                assert_eq!(m.size() as i64, t.i(), "line {n}: multi size");
                assert_eq!(m.empty() as i64, t.i(), "line {n}: multi empty");
                assert_eq!(role_index(m.role()), t.i(), "line {n}: multi role");
                let mut collected = Vec::new();
                ExtrusionEntity::collect_polylines(&m, &mut collected);
                assert_eq!(points_of(&collected), t.polylines(), "line {n}: multi collect_polylines");
                assert_eq!(ExtrusionEntity::is_loop(&m) as i64, t.i(), "line {n}: multi is_loop");
                assert_eq!(m.can_reverse() as i64, t.i(), "line {n}: multi can_reverse");
                m.set_reverse();
                assert_eq!(m.can_reverse() as i64, t.i(), "line {n}: multi can_reverse after set_reverse");
                multis += 1;
            }
            "L" => {
                let loop_role = ExtrusionLoopRole(t.i() as u8);
                let count = t.i() as usize;
                let l = ExtrusionLoop::new((0..count).map(|_| read_path(&mut t)).collect(), loop_role);
                t.bar();
                assert_eq!(role_index(l.role()), t.i(), "line {n}: loop role");
                assert_eq!(l.loop_role().0 as i64, t.i(), "line {n}: loop_role");
                let mut k = l.clone();
                k.set_loop_role(ExtrusionLoopRole::SKIRT);
                assert_eq!(k.loop_role().0 as i64, t.i(), "line {n}: set_loop_role");
                let mut collected = Vec::new();
                ExtrusionEntity::collect_polylines(&l, &mut collected);
                assert_eq!(points_of(&collected), t.polylines(), "line {n}: loop collect_polylines");
                assert_eq!(ExtrusionEntity::is_loop(&l) as i64, t.i(), "line {n}: loop is_loop");
                assert_eq!(ExtrusionEntity::can_reverse(&l) as i64, t.i(), "line {n}: loop can_reverse");
                loops += 1;
            }
            other => panic!("line {n}: unknown tag {other}"),
        }
        assert_eq!(t.k, t.t.len(), "line {n}: tokens left");
    }
    assert_eq!((paths, multis, loops), (400, 200, 200));
}
