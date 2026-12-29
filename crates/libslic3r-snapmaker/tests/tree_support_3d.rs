//! The organic tree supports' mesh of a branch (Support/TreeSupport3D.cpp) as this engine builds it.
use libslic3r::normal_utils::{indexed_triangle_set, Vec3f};
use libslic3r::support::tree_support_3d::triangulate_strip;

fn vertex(x: u32, y: u32, z: u32) -> Vec3f {
    Vec3f::new(f32::from_bits(x), f32::from_bits(y), f32::from_bits(z))
}

/// TreeSupport3D.cpp:2827-2891 `triangulate_strip()`. The two diagonals of a quad of the flat foot of a branch
/// (extrude_branch(), 2948-2959: two circles of the same radius above each other) are of the same length but for
/// rounding, so the order in which `squaredNorm()` adds the squares decides which one is taken. The engine builds
/// with the Eigen 3.3.7 of its own sources (deps_src/eigen), whose NEON code has no `Packet2f`: the sum is unrolled
/// in halves, `x * x + (y * y + z * z)`. The four vertices are those of the first branch of the s-organic job
/// (vertices 220, 221, 251 and 252 of its mesh); the C++ made triangle 469 of that mesh `{220, 221, 251}`.
#[test]
fn triangulate_strip_breaks_a_tie_as_eigen_3_3() {
    libslic3r_snapmaker::install().expect("the engine installs");
    let mut its = indexed_triangle_set::default();
    its.vertices = vec![
        // The first strip: vertices 220 and 221, and one far off.
        vertex(0xc147703e, 0xc0d5a727, 0x3f98fe66),
        vertex(0xc1476fa3, 0xc0e81fd0, 0x3f9812d2),
        Vec3f::new(-100., -100., -100.),
        // The second strip: vertices 251 and 252, and one far off.
        vertex(0xc146bfbe, 0xc0d60d61, 0x3fe05a3e),
        vertex(0xc146bf25, 0xc0e82b2e, 0x3fdf7331),
        Vec3f::new(100., 100., 100.),
    ];
    triangulate_strip(&mut its, 0, 3, 3, 6);
    let first = its.indices[0];
    assert_eq!([first[0], first[1], first[2]], [0, 1, 3]);
}
