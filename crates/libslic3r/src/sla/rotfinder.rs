//! Faithful 1:1 port of `SLA/Rotfinder.{cpp,hpp}` from BambuStudio libslic3r.
//!
//! C++ Reference:
//! - src/libslic3r/SLA/Rotfinder.hpp (73 lines)
//! - src/libslic3r/SLA/Rotfinder.cpp (477 lines)
//!
//! Fidelity notes:
//! - All scoring math reproduces the C++ float/double mixing exactly:
//!   mesh vertices are `Vec3f` (f32), `Facestats::area` is `double` (f64),
//!   `scaled<int_fast64_t>` truncates after dividing by `SCALING_FACTOR`
//!   (f32 division for the f32 overload, f64 division for the f64 overload),
//!   and `unscaled` multiplies by `SCALING_FACTOR` in f64.
//! - C++ `Transform3f` (Eigen `Transform<float,3,Affine>`) is represented as
//!   `nalgebra::Matrix4<f32>` (reusing `crate::triangle_selector::Transform3f`);
//!   `tr * Vec3f` applies the affine map `linear()*p + translation()`.
//! - The C++ functions take `const TriangleMesh &mesh` but only ever access
//!   `mesh.its` (an `indexed_triangle_set`). The crate's `TriangleMesh` is a
//!   documented divergent type without an `.its` member (see triangle_mesh.rs),
//!   so — following the convention of the other SLA ports (indexed_mesh.rs,
//!   support_tree_mesher.rs) — these functions take `&indexed_triangle_set`
//!   directly and every C++ `mesh.its.X` becomes `mesh.X`.
//!
//! - `SLAPrintObjectConfig` (PrintConfig.hpp 1783-1923) is not a struct here: print_config.rs gives a static
//!   class as a `DynamicPrintConfig` holding its members (`static_print_config_defaults`), as sla_print.rs reads
//!   it. `is_on_floor` and `find_least_supports_rotation` take / build such a configuration; the static class's
//!   `apply` (a key that is not a member cannot be created) is [`sla_print_object_config_apply`].
//! - Every function of the file is ported (R1053: `is_on_floor`, `find_least_supports_rotation`).

use crate::bounding_box::BoundingBoxf3;
use crate::print_config::config_def::DynamicPrintConfig;
use crate::execution::{ExecutionPolicy, EX_TBB};
use crate::geometry::geometry::Transformation;
use crate::libslic3r::{unscale};
use crate::normal_utils::{indexed_triangle_set, Vec3f};
use crate::triangle_selector::Transform3f;
use nalgebra::{Rotation3, Vector3, Vector4};

// libslic3r.h:59: `static constexpr double PI = 3.141592653589793238;`
// The C++ literal rounds to the same f64 bit pattern as `std::f64::consts::PI`.
use std::f64::consts::PI;

// ===========================================================================
// Rotfinder.hpp:18-42 — RotOptimizeStatusCB / RotOptimizeParams
// ===========================================================================

/// Rotfinder.hpp:18: `using RotOptimizeStatusCB = std::function<bool(int)>;`
/// (R1052: an `Arc`, a `std::function` is copyable; the brute-force solver's stop condition holds a copy.)
pub type RotOptimizeStatusCB = std::sync::Arc<dyn Fn(i32) -> bool + Send + Sync>;

/// Rotfinder.hpp:20-42: `class RotOptimizeParams`
///
/// The C++ class holds a raw `const DynamicPrintConfig *` (the header only
/// forward-declares `class DynamicPrintConfig;`); the Rust port holds an
/// `Option<&DynamicPrintConfig>` with an explicit lifetime (R1053: the reflective
/// configuration of print_config.rs; it was calib.rs's placeholder, which nothing read).
pub struct RotOptimizeParams<'a> {
    /// Rotfinder.hpp:21: `float m_accuracy = 1.;`
    m_accuracy: f32,
    /// Rotfinder.hpp:22: `const DynamicPrintConfig *m_print_config = nullptr;`
    m_print_config: Option<&'a DynamicPrintConfig>,
    /// Rotfinder.hpp:23: `RotOptimizeStatusCB m_statuscb = [](int) { return true; };`
    m_statuscb: RotOptimizeStatusCB,
}

impl<'a> Default for RotOptimizeParams<'a> {
    fn default() -> Self {
        Self {
            // Rotfinder.hpp:21
            m_accuracy: 1.0,
            // Rotfinder.hpp:22
            m_print_config: None,
            // Rotfinder.hpp:23
            m_statuscb: std::sync::Arc::new(|_| true),
        }
    }
}

impl<'a> RotOptimizeParams<'a> {
    /// Rotfinder.hpp:27: `RotOptimizeParams &accuracy(float a) { m_accuracy = a; return *this; }`
    pub fn accuracy(&mut self, a: f32) -> &mut Self {
        self.m_accuracy = a;
        self
    }

    /// Rotfinder.hpp:28-32: `RotOptimizeParams &print_config(const DynamicPrintConfig *c)`
    pub fn print_config(&mut self, c: Option<&'a DynamicPrintConfig>) -> &mut Self {
        // Rotfinder.hpp:30
        self.m_print_config = c;
        // Rotfinder.hpp:31
        self
    }

    /// Rotfinder.hpp:33-37: `RotOptimizeParams &statucb(RotOptimizeStatusCB cb)`
    /// (NOTE: the C++ source spells the setter `statucb`; the typo is preserved.)
    pub fn statucb(&mut self, cb: RotOptimizeStatusCB) -> &mut Self {
        // Rotfinder.hpp:35
        self.m_statuscb = cb;
        // Rotfinder.hpp:36
        self
    }

    /// Rotfinder.hpp:39: `float accuracy() const { return m_accuracy; }`
    /// (C++ overloads getter/setter by signature; Rust uses a `get_` prefix,
    /// matching the crate convention established by `optimize::StopCriteria`.)
    pub fn get_accuracy(&self) -> f32 {
        self.m_accuracy
    }

    /// Rotfinder.hpp:40: `const DynamicPrintConfig * print_config() const { return m_print_config; }`
    pub fn get_print_config(&self) -> Option<&'a DynamicPrintConfig> {
        self.m_print_config
    }

    /// Rotfinder.hpp:41: `const RotOptimizeStatusCB &statuscb() const { return m_statuscb; }`
    pub fn get_statuscb(&self) -> &RotOptimizeStatusCB {
        &self.m_statuscb
    }
}

// ===========================================================================
// Rotfinder.cpp:20-283 — anonymous namespace
// (exposed `pub(crate)` in Rust; `#[allow(dead_code)]` where the only C++
// callers are the blocked `RotfinderBoilerplate`-dependent functions)
// ===========================================================================

/// Rotfinder.cpp:22: `inline const Vec3f DOWN = {0.f, 0.f, -1.f};`
#[inline]
fn down() -> Vec3f {
    Vec3f::new(0.0, 0.0, -1.0)
}

/// Rotfinder.cpp:23: `constexpr double POINTS_PER_UNIT_AREA = 1.f;`
const POINTS_PER_UNIT_AREA: f64 = 1.0;

/// `std::thread::hardware_concurrency()` — "Returns the number of concurrent
/// threads supported... the value should be considered only a hint" and may
/// be 0 when not computable. Rotfinder.cpp:94/128/157/263.
#[inline]
fn hardware_concurrency() -> usize {
    std::thread::available_parallelism().map_or(0, |n| n.get())
}

/// Eigen `Transform3f * Vec3f` (affine point transform):
/// computes `linear() * p + translation()`, which for the stored 4x4 matrix is
/// exactly the upper three components of `m * (p.x, p.y, p.z, 1)`.
#[inline]
fn transform_point(tr: &Transform3f, p: &Vec3f) -> Vec3f {
    // ROTFINDER_EIGEN_FLOAT_PIN (faithful; R1052 for this product): Eigen's `Transform3f * Vec3f` as the pin's build
    // rounds it (crates/eigen-min transform3f_mul_vec3f: the linear part's columns accumulated with fused
    // multiply-adds, the translation added last). `=0`: nalgebra's 4x4 product, whose bits differ.
    if crate::faithful_gate("ROTFINDER_EIGEN_FLOAT_PIN") {
        let mut tf = [[0f32; 4]; 3];
        for r in 0..3 {
            for c in 0..4 {
                tf[r][c] = tr[(r, c)];
            }
        }
        let o = eigen_min::geometry::transform::transform3f_mul_vec3f(&tf, [p.x, p.y, p.z]);
        return Vec3f::new(o[0], o[1], o[2]);
    }
    let v = tr * Vector4::new(p.x, p.y, p.z, 1.0f32);
    Vec3f::new(v.x, v.y, v.z)
}

/// Eigen `MatrixBase::normalized()`: returns `*this / sqrt(squaredNorm())`
/// when `squaredNorm() > 0`, otherwise returns the vector unchanged (NOT NaN —
/// this matters for degenerate, zero-area triangles).
#[inline]
fn eigen_normalized(v: &Vec3f) -> Vec3f {
    let z = v.norm_squared();
    if z > 0.0 {
        v / z.sqrt()
    } else {
        *v
    }
}

/// Point.hpp:536-542: `scaled<int_fast64_t>(const float &v)`
/// C++: `return Tout(v / Tin(SCALING_FACTOR));` with `Tin = float` — note the
/// truncating f32 division by `float(SCALING_FACTOR)` (libslic3r.h:58 = 1e-5).
#[inline]
fn scaled_int_fast64_from_f32(v: f32) -> i64 {
    (v / (crate::libslic3r::scaling_factor() as f32)) as i64
}

/// Point.hpp:536-542: `scaled<int_fast64_t>(const double &v)`
/// C++: `return Tout(v / Tin(SCALING_FACTOR));` with `Tin = double`.
#[inline]
fn scaled_int_fast64_from_f64(v: f64) -> i64 {
    (v / crate::libslic3r::scaling_factor()) as i64
}

// Get the vertices of a triangle directly in an array of 3 points
// Rotfinder.cpp:26-33
pub fn get_triangle_vertices(
    mesh: &indexed_triangle_set,
    faceidx: usize,
) -> [Vec3f; 3] {
    // Rotfinder.cpp:29
    let face = &mesh.indices[faceidx];
    // Rotfinder.cpp:30-32
    [
        mesh.vertices[face[0] as usize],
        mesh.vertices[face[1] as usize],
        mesh.vertices[face[2] as usize],
    ]
}

// Rotfinder.cpp:35-41
pub fn get_transformed_triangle(
    mesh: &indexed_triangle_set,
    tr: &Transform3f,
    faceidx: usize,
) -> [Vec3f; 3] {
    // Rotfinder.cpp:39
    let tri = get_triangle_vertices(mesh, faceidx);
    // Rotfinder.cpp:40
    [
        transform_point(tr, &tri[0]),
        transform_point(tr, &tri[1]),
        transform_point(tr, &tri[2]),
    ]
}

/// Rotfinder.cpp:43-48: `template<class T> Vec<3, T> normal(const std::array<Vec<3, T>, 3> &tri)`
/// (unused in the C++ file as well — `Facestats` recomputes the normal inline)
#[allow(dead_code)]
pub(crate) fn normal<T: nalgebra::RealField + Copy>(tri: &[Vector3<T>; 3]) -> Vector3<T> {
    // Rotfinder.cpp:45
    let u = tri[1] - tri[0];
    // Rotfinder.cpp:46
    let v = tri[2] - tri[0];
    // Rotfinder.cpp:47 — `U.cross(V).normalized()`; Eigen's normalized() keeps
    // the zero vector unchanged instead of producing NaN.
    let c = u.cross(&v);
    let z = c.norm_squared();
    if z > T::zero() {
        c / z.sqrt()
    } else {
        c
    }
}

// Rotfinder.cpp:50-59
//
// C++: `template<class T, class AccessFn> T sum_score(AccessFn &&accessfn, size_t facecount, size_t Nthreads)`
// The only instantiation in this file is `T = int_fast64_t`; `T initv = 0.`
// maps to `T::default()` (== 0 for i64).
pub fn sum_score<T, AccessFn>(accessfn: AccessFn, facecount: usize, nthreads: usize) -> T
where
    T: Clone + Send + Sync + Default + std::ops::Add<Output = T>,
    AccessFn: Fn(usize) -> T + Send + Sync,
{
    // Rotfinder.cpp:53
    let initv = T::default();
    // Rotfinder.cpp:54
    let mergefn = |a: T, b: T| a + b;
    // Rotfinder.cpp:55
    let grainsize = facecount / nthreads;
    // Rotfinder.cpp:56
    let (from, to) = (0usize, facecount);

    // Rotfinder.cpp:58
    EX_TBB.reduce(from, to, initv, mergefn, accessfn, grainsize)
}

// Get area and normal of a triangle
// Rotfinder.cpp:62-74
pub struct Facestats {
    /// Rotfinder.cpp:63
    pub normal: Vec3f,
    /// Rotfinder.cpp:64
    pub area: f64,
}

impl Facestats {
    /// Rotfinder.cpp:66-73: `explicit Facestats(const std::array<Vec3f, 3> &triangle)`
    pub fn new(triangle: &[Vec3f; 3]) -> Self {
        // Rotfinder.cpp:68
        let u = triangle[1] - triangle[0];
        // Rotfinder.cpp:69
        let v = triangle[2] - triangle[0];
        // ROTFINDER_EIGEN_FLOAT_PIN (faithful, R1051): Eigen's float kernels (crates/eigen-min): the cross
        // product's differences contracted (OrthoMethods.h), normalized() and norm() over the half packet.
        if crate::faithful_gate("ROTFINDER_EIGEN_FLOAT_PIN") {
            use eigen_min::core::dot::{norm3f, normalized3f};
            // Rotfinder.cpp:70
            let c = eigen_min::geometry::ortho_methods::cross3(&[u.x, u.y, u.z], &[v.x, v.y, v.z]);
            // Rotfinder.cpp:71
            let n = normalized3f(&c);
            // Rotfinder.cpp:72 — `0.5 * C.norm()`: the float norm promoted to double
            let area = 0.5f64 * (norm3f(&c) as f64);
            return Self { normal: Vec3f::new(n[0], n[1], n[2]), area };
        }
        // Rotfinder.cpp:70
        let c = u.cross(&v);
        // Rotfinder.cpp:71
        let normal = eigen_normalized(&c);
        // Rotfinder.cpp:72 — `0.5 * C.norm()`: f32 norm promoted to f64, f64 multiply
        let area = 0.5f64 * (c.norm() as f64);
        Self { normal, area }
    }
}

// Try to guess the number of support points needed to support a mesh
// Rotfinder.cpp:77-98
#[allow(dead_code)]
pub fn get_misalginment_score(mesh: &indexed_triangle_set, tr: &Transform3f) -> f64 {
    // Rotfinder.cpp:79 — `if (mesh.its.vertices.empty()) return std::nan("");`
    if mesh.vertices.is_empty() {
        return f64::NAN;
    }

    // Rotfinder.cpp:81-91
    let accessfn = |fi: usize| -> i64 {
        // Rotfinder.cpp:82
        let fc = Facestats::new(&get_transformed_triangle(mesh, tr, fi));

        // Rotfinder.cpp:84-87
        // C++: `float score = fc.area * (std::abs(fc.normal.dot(UnitX))
        //                              + std::abs(fc.normal.dot(UnitY))
        //                              + std::abs(fc.normal.dot(UnitZ)));`
        // The three dot products and their sum are f32; `fc.area` (f64) times the
        // promoted sum yields f64, then narrows to f32 on assignment.
        let sum: f32 = fc.normal.dot(&Vec3f::x()).abs()
            + fc.normal.dot(&Vec3f::y()).abs()
            + fc.normal.dot(&Vec3f::z()).abs();
        let score: f32 = (fc.area * (sum as f64)) as f32;

        // We should score against the alignment with the reference planes
        // Rotfinder.cpp:90 — `return scaled<int_fast64_t>(score);`
        scaled_int_fast64_from_f32(score)
    };

    // Rotfinder.cpp:93
    let facecount = mesh.indices.len();
    // Rotfinder.cpp:94
    let nthreads = hardware_concurrency();
    // Rotfinder.cpp:95
    let s = unscale(sum_score::<i64, _>(accessfn, facecount, nthreads));

    // Rotfinder.cpp:97
    s / facecount as f64
}

// The score function for a particular face
// Rotfinder.cpp:101-115
#[inline]
pub fn get_supportedness_score(fc: &Facestats) -> f64 {
    // Simply get the angle (acos of dot product) between the face normal and
    // the DOWN vector.
    // Rotfinder.cpp:105 — `float cosphi = fc.normal.dot(DOWN);`
    let cosphi: f32 = fc.normal.dot(&down());
    // Rotfinder.cpp:106 — `float phi = 1.f - std::acos(cosphi) / float(PI);`
    let phi: f32 = 1.0f32 - cosphi.acos() / (PI as f32);

    // Make the huge slopes more significant than the smaller slopes
    // Rotfinder.cpp:109
    let phi = phi * phi * phi;

    // Multiply with the square root of face area of the current face,
    // the area is less important as it grows.
    // This makes many smaller overhangs a bigger impact.
    // Rotfinder.cpp:114 — `std::sqrt(fc.area) * POINTS_PER_UNIT_AREA * phi`
    fc.area.sqrt() * POINTS_PER_UNIT_AREA * (phi as f64)
}

// Try to guess the number of support points needed to support a mesh
// Rotfinder.cpp:118-132
//
// C++ overloads `get_supportedness_score` on (const TriangleMesh &, const Transform3f &);
// Rust cannot overload, hence the `_mesh` suffix. The pin's own name is in the module
// [`get_supportedness_score_of_mesh`] below (the convention of triangle_mesh.rs's
// `its_convex_hull_of_indexed_triangle_set`).
#[allow(dead_code)]
pub fn get_supportedness_score_mesh(
    mesh: &indexed_triangle_set,
    tr: &Transform3f,
) -> f64 {
    get_supportedness_score_of_mesh::get_supportedness_score(mesh, tr)
}

/// Rotfinder.cpp:118-132 `double get_supportedness_score(const TriangleMesh &mesh, const Transform3f &tr)`: the
/// overload on a mesh (Rust has no overloads: the same name in a module of its own).
pub mod get_supportedness_score_of_mesh {
    use super::*;

    // Try to guess the number of support points needed to support a mesh
    /// Rotfinder.cpp:118-132
    pub fn get_supportedness_score(
    mesh: &indexed_triangle_set,
    tr: &Transform3f,
) -> f64 {
    // Rotfinder.cpp:120
    if mesh.vertices.is_empty() {
        return f64::NAN;
    }

    // Rotfinder.cpp:122-125
    let accessfn = |fi: usize| -> i64 {
        // Rotfinder.cpp:123
        let fc = Facestats::new(&get_transformed_triangle(mesh, tr, fi));
        // Rotfinder.cpp:124 — `scaled<int_fast64_t>` over a double here
        scaled_int_fast64_from_f64(super::get_supportedness_score(&fc))
    };

    // Rotfinder.cpp:127
    let facecount = mesh.indices.len();
    // Rotfinder.cpp:128
    let nthreads = hardware_concurrency();
    // Rotfinder.cpp:129
    let s = unscale(sum_score::<i64, _>(accessfn, facecount, nthreads));

    // Rotfinder.cpp:131
    s / facecount as f64
    }
}

// Find transformed mesh ground level without copy and with parallel reduce.
// Rotfinder.cpp:135-150
pub fn find_ground_level(
    mesh: &indexed_triangle_set,
    tr: &Transform3f,
    threads: usize,
) -> f32 {
    // Rotfinder.cpp:139
    let vsize = mesh.vertices.len();

    // Rotfinder.cpp:141 — `std::min(a, b)`: returns b if b < a, else a
    let minfn = |a: f32, b: f32| if b < a { b } else { a };

    // Rotfinder.cpp:143-145
    let accessfn = |vi: usize| transform_point(tr, &mesh.vertices[vi]).z;

    // Rotfinder.cpp:147
    let zmin = f32::MAX;
    // Rotfinder.cpp:148
    let granularity = vsize / threads;
    // Rotfinder.cpp:149
    EX_TBB.reduce(0usize, vsize, zmin, minfn, accessfn, granularity)
}

// Rotfinder.cpp:152-176
#[allow(dead_code)]
pub fn get_supportedness_onfloor_score(
    mesh: &indexed_triangle_set,
    tr: &Transform3f,
) -> f32 {
    // Rotfinder.cpp:155
    if mesh.vertices.is_empty() {
        return f32::NAN;
    }

    // Rotfinder.cpp:157
    let nthreads = hardware_concurrency();

    // Rotfinder.cpp:159
    let zmin = find_ground_level(mesh, tr, nthreads);
    // Rotfinder.cpp:160 — Set up a slight tolerance from z level
    let zlvl = zmin + 0.1f32;

    // Rotfinder.cpp:162-170
    let accessfn = |fi: usize| -> i64 {
        // Rotfinder.cpp:163
        let tri = get_transformed_triangle(mesh, tr, fi);
        // Rotfinder.cpp:164
        let fc = Facestats::new(&tri);

        // Rotfinder.cpp:166-169
        let s: f64 = if tri[0].z <= zlvl && tri[1].z <= zlvl && tri[2].z <= zlvl {
            // Rotfinder.cpp:167 — `-2 * fc.area * POINTS_PER_UNIT_AREA`
            -2.0f64 * fc.area * POINTS_PER_UNIT_AREA
        } else {
            // Rotfinder.cpp:169
            get_supportedness_score(&fc)
        };

        // The C++ lambda returns `double`, but `sum_score<int_fast64_t>`'s
        // mergefn takes `int_fast64_t` parameters, so each per-face score is
        // implicitly converted (truncated toward zero) inside
        // `execution::reduce` (ExecutionTBB.hpp:58: `acc = mergefn(acc, access(i))`).
        // NOTE: unlike the other two scoring functions there is NO
        // `scaled<int_fast64_t>` here — this truncation of small raw scores is
        // upstream behavior and is reproduced faithfully.
        s as i64
    };

    // Rotfinder.cpp:172
    let facecount = mesh.indices.len();
    // Rotfinder.cpp:173
    let s = unscale(sum_score::<i64, _>(accessfn, facecount, nthreads));

    // Rotfinder.cpp:175 — double expression returned as float
    (s / facecount as f64) as f32
}

/// Rotfinder.cpp:178: `using XYRotation = std::array<double, 2>;`
pub type XYRotation = [f64; 2];

// prepare the rotation transformation
// Rotfinder.cpp:181-188
/// `ROTFINDER_EIGEN_FLOAT_PIN` (faithful, R1051): the two `rt.rotate(Eigen::AngleAxisf(..))` calls as Eigen's
/// float kernels round them (crates/eigen-min: AngleAxisf::toRotationMatrix, `linearExt() *= R` as a lazy 3x3
/// product); `=0` keeps the nalgebra rotations, whose bits differ. Nothing on the FFF path calls it.
pub fn to_transform3f(rot: &XYRotation) -> Transform3f {
    if crate::faithful_gate("ROTFINDER_EIGEN_FLOAT_PIN") {
        use eigen_min::geometry::angle_axis::AngleAxisf;
        use eigen_min::geometry::transform::{identity4_f32, rotate_f32};
        // Rotfinder.cpp:183
        let mut rt = identity4_f32();
        // Rotfinder.cpp:184 — `rt.rotate(Eigen::AngleAxisf(float(rot[1]), Vec3f::UnitY()));`
        rotate_f32(&mut rt, &AngleAxisf::new(rot[1] as f32, [0.0, 1.0, 0.0]).to_rotation_matrix());
        // Rotfinder.cpp:185 — `rt.rotate(Eigen::AngleAxisf(float(rot[0]), Vec3f::UnitX()));`
        rotate_f32(&mut rt, &AngleAxisf::new(rot[0] as f32, [1.0, 0.0, 0.0]).to_rotation_matrix());
        // Rotfinder.cpp:187
        return transform3f_from_rows(&rt);
    }
    // Rotfinder.cpp:183
    let mut rt = Transform3f::identity();
    // Rotfinder.cpp:184 — `rt.rotate(Eigen::AngleAxisf(float(rot[1]), Vec3f::UnitY()));`
    // Eigen's Transform::rotate applies the rotation on the right: rt = rt * R.
    rt *= Rotation3::from_axis_angle(&Vector3::y_axis(), rot[1] as f32).to_homogeneous();
    // Rotfinder.cpp:185 — `rt.rotate(Eigen::AngleAxisf(float(rot[0]), Vec3f::UnitX()));`
    rt *= Rotation3::from_axis_angle(&Vector3::x_axis(), rot[0] as f32).to_homogeneous();

    // Rotfinder.cpp:187
    rt
}

/// A `Transform3f` from eigen-min's `[[f32; 4]; 4]` (row, column).
fn transform3f_from_rows(m: &[[f32; 4]; 4]) -> Transform3f {
    Transform3f::from_fn(|r, c| m[r][c])
}

// Rotfinder.cpp:190-194
pub fn from_transform3f(tr: &Transform3f) -> XYRotation {
    // Rotfinder.cpp:192 — `Vec3d rot3 = Geometry::Transformation{tr.cast<double>()}.get_rotation();`
    let rot3 = Transformation::from_transform(tr.cast::<f64>()).get_rotation();
    // Rotfinder.cpp:193
    [rot3.x, rot3.y]
}

/// `SLAPrintObjectConfig` (PrintConfig.hpp 1783-1923): the members of the static class in a DynamicPrintConfig
/// (see the file's header).
pub type SLAPrintObjectConfig = DynamicPrintConfig;

/// `SLAPrintObjectConfig pocfg;`: the static class with the defaults of its members.
pub fn sla_print_object_config_defaults() -> SLAPrintObjectConfig {
    crate::print_config::config_def::static_print_config_defaults("SLAPrintObjectConfig").clone()
}

/// `pocfg.apply(other, ignore_nonexistent)` on the static class: Config.hpp 2584 and `ConfigBase::apply_only`
/// (Config.cpp 454-493), where `this->option(opt_key, true)` is null for every key that is not a member of the
/// class (a StaticConfig creates nothing).
pub fn sla_print_object_config_apply(
    pocfg: &mut SLAPrintObjectConfig,
    other: &DynamicPrintConfig,
    ignore_nonexistent: bool,
) -> Result<(), crate::config::ConfigurationError> {
    use crate::config::{ConfigBase, ConfigOptionResolver, UnknownOptionException};
    // loop through options and apply them
    // Config.cpp:457
    for opt_key in other.keys() {
        // Config.cpp:461-462
        if pocfg.option(&opt_key).is_none() {
            // Config.cpp:465-481 — `<key>#<index>`: the class has no member of that name, so `my_opt2` is null;
            // with `other_opt` the pin goes on to `this->option(opt_key2, true)` and reads the vector behind
            // it: the member is not a vector (or, for a key that is no member, null: the pin dereferences it).
            if let Some(n) = opt_key.find('#') {
                let opt_key2 = &opt_key[..n];
                let my_opt2 = pocfg.option(opt_key2).map_or(false, |o| o.as_vector_base().is_some());
                let other_opt = other.option(opt_key2);
                if !my_opt2 && other_opt.is_some() {
                    panic!("ConfigBase::apply_only(): dynamic_cast<ConfigOptionVectorBase*>(this->option(\"{opt_key2}\", true)) is null (Config.cpp 470-471)");
                }
            }
            // Config.cpp:482-484
            if ignore_nonexistent {
                continue;
            }
            return Err(UnknownOptionException::with_key(&opt_key));
        }
        // Config.cpp:486-491
        if let Some(other_opt) = other.option(&opt_key) {
            let my_opt = pocfg.option_mut(&opt_key, false)?.expect("ConfigBase::apply_only(): my_opt");
            my_opt.set(other_opt)?;
        }
    }
    Ok(())
}

/// Rotfinder.cpp:196-202 `inline bool is_on_floor(const SLAPrintObjectConfig &cfg)`
#[inline]
pub fn is_on_floor(cfg: &SLAPrintObjectConfig) -> bool {
    use crate::config::ConfigOptionResolver;
    // Rotfinder.cpp:198
    let opt_elevation = cfg
        .option("support_object_elevation")
        .expect("SLAPrintObjectConfig::support_object_elevation")
        .get_float()
        .expect("getFloat()");
    // Rotfinder.cpp:199
    let opt_padaround = cfg
        .option("pad_around_object")
        .expect("SLAPrintObjectConfig::pad_around_object")
        .get_bool()
        .expect("getBool()");

    // Rotfinder.cpp:201
    opt_elevation < crate::libslic3r::EPSILON || opt_padaround
}

/// `Eigen::Quaternionf{}.FromTwoVectors(normal, DOWN)` and `Transform3f::Identity() * q` (Rotfinder.cpp 227-228,
/// 451-452) on crates/eigen-min's float kernels: the quaternion (x, y, z, w) and the transform.
pub fn face_down_rotation(normal: &Vec3f) -> ([f32; 4], Transform3f) {
    use eigen_min::geometry::quaternion::Quaternionf;
    use eigen_min::geometry::transform::{identity4_f32, rotate_f32};
    let d = down();
    let q = Quaternionf::set_from_two_vectors(&[normal.x, normal.y, normal.z], &[d.x, d.y, d.z]);
    // Transform::operator*(const RotationBase &): `Transform res = *this; res.rotate(r.derived());`
    let mut t = identity4_f32();
    rotate_f32(&mut t, &q.to_rotation_matrix());
    ([q.x, q.y, q.z, q.w], transform3f_from_rows(&t))
}

// collect the rotations for each face of the convex hull
/// Rotfinder.cpp:205-253 `std::vector<XYRotation> get_chull_rotations(const TriangleMesh &mesh, size_t max_count)`
/// (R1051: `TriangleMesh::convex_hull_3d()` is the pin's qhull hull since R1050).
pub fn get_chull_rotations(mesh: &crate::triangle_mesh::ModelMesh, max_count: usize) -> Vec<XYRotation> {
    // Rotfinder.cpp:207
    let chull = mesh.convex_hull_3d();
    // Rotfinder.cpp:208
    let chull2d_area = chull.convex_hull().area();
    // Rotfinder.cpp:209 — `chull2d_area / (scaled<double>(1e3) * scaled(1.))`: Point.hpp 524-541, a double
    // `1e3 / SCALING_FACTOR` times the coord_t `coord_t(1. / SCALING_FACTOR)` (truncated)
    let area_threshold = chull2d_area / ((1e3 / crate::libslic3r::scaling_factor()) * ((1.0 / crate::libslic3r::scaling_factor()) as i64) as f64);

    // Rotfinder.cpp:211
    let facecount = chull.its.indices.len();

    // Rotfinder.cpp:213 — `struct RotArea { XYRotation rot; double area; };`
    #[derive(Clone, Copy)]
    struct RotArea {
        rot: XYRotation,
        area: f64,
    }

    // Rotfinder.cpp:215
    let mut inputs: Vec<RotArea> = Vec::with_capacity(facecount);

    // Rotfinder.cpp:217-220
    let rotcmp = |r1: &RotArea, r2: &RotArea| -> bool {
        let (xdiff, ydiff) = (r1.rot[0] - r2.rot[0], r1.rot[1] - r2.rot[1]);
        if xdiff.abs() < crate::libslic3r::EPSILON {
            ydiff < 0.0
        } else {
            xdiff < 0.0
        }
    };

    // Rotfinder.cpp:222-225
    let eqcmp = |r1: &XYRotation, r2: &XYRotation| -> bool {
        let (xdiff, ydiff) = (r1[0] - r2[0], r1[1] - r2[1]);
        xdiff.abs() < crate::libslic3r::EPSILON && ydiff.abs() < crate::libslic3r::EPSILON
    };

    // Rotfinder.cpp:227-241
    for fi in 0..facecount {
        // Rotfinder.cpp:228
        let fc = Facestats::new(&get_triangle_vertices(&chull.its, fi));

        // Rotfinder.cpp:230
        if fc.area > area_threshold {
            // Rotfinder.cpp:231-232
            let (_, tr) = face_down_rotation(&fc.normal);
            let rot = from_transform3f(&tr);
            // Rotfinder.cpp:233
            let ra = RotArea { rot, area: fc.area };

            // Rotfinder.cpp:235 — std::lower_bound(inputs.begin(), inputs.end(), ra, rotcmp) (libc++'s halving
            // loop: rotcmp is not a strict weak order, so the steps are the pin's own)
            let (mut first, mut len) = (0usize, inputs.len());
            while len != 0 {
                let half = len / 2;
                let mid = first + half;
                if rotcmp(&inputs[mid], &ra) {
                    first = mid + 1;
                    len -= half + 1;
                } else {
                    len = half;
                }
            }
            let it = first;

            // Rotfinder.cpp:237-238
            if it == inputs.len() || !eqcmp(&inputs[it].rot, &rot) {
                inputs.insert(it, ra);
            }
        }
    }

    // Rotfinder.cpp:243-244 — inputs.shrink_to_fit(); if (!max_count) max_count = inputs.size();
    inputs.shrink_to_fit();
    let max_count = if max_count == 0 { inputs.len() } else { max_count };
    // Rotfinder.cpp:245-248 — std::sort by area, largest first (libc++'s order of equal areas)
    crate::clipper::libcxx_sort(&mut inputs, |ra: &RotArea, rb: &RotArea| ra.area > rb.area);

    // Rotfinder.cpp:250-251 — the vector reserves min(max_count, inputs.size()) and takes EVERY input: max_count
    // limits the reservation only
    let mut ret: Vec<XYRotation> = Vec::with_capacity(max_count.min(inputs.len()));
    for ra in &inputs {
        ret.push(ra.rot);
    }

    // Rotfinder.cpp:253
    ret
}

// Find the best score from a set of function inputs. Evaluate for every point.
// Rotfinder.cpp:256-281
//
// C++: `template<size_t N, class Fn, class It, class StopCond>
//       std::array<double, N> find_min_score(Fn &&fn, It from, It to, StopCond &&stopfn)`
// The C++ iterator pair (from, to) over `XYRotation`s maps to a slice.
#[allow(dead_code)]
pub fn find_min_score<const N: usize, F, S>(
    fn_: F,
    inputs: &[[f64; N]],
    stopfn: S,
) -> [f64; N]
where
    F: Fn(&[f64; N]) -> f64 + Send + Sync,
    S: Fn() -> bool + Send + Sync,
{
    // Rotfinder.cpp:259 — `std::array<double, N> ret = {};`
    let mut ret = [0.0f64; N];

    // Rotfinder.cpp:261
    let score = f64::MAX;

    // Rotfinder.cpp:263
    let nthreads = hardware_concurrency();
    // Rotfinder.cpp:264
    let dist = inputs.len();
    // Rotfinder.cpp:265 — `std::vector<double> scores(dist, score);`
    // C++ writes `scores[i]` concurrently from TBB worker threads at disjoint
    // indices; Rust expresses the same disjoint writes with relaxed atomic
    // stores of the f64 bit patterns.
    let scores: Vec<std::sync::atomic::AtomicU64> = (0..dist)
        .map(|_| std::sync::atomic::AtomicU64::new(score.to_bits()))
        .collect();

    // Rotfinder.cpp:267-273
    EX_TBB.for_each(
        0usize,
        dist,
        |i| {
            // Rotfinder.cpp:269
            if stopfn() {
                return;
            }

            // Rotfinder.cpp:271 — `scores[i] = fn(*(from + i));`
            scores[i].store(
                fn_(&inputs[i]).to_bits(),
                std::sync::atomic::Ordering::Relaxed,
            );
        },
        // Rotfinder.cpp:273
        dist / nthreads,
    );

    // Rotfinder.cpp:275 — `auto it = std::min_element(scores.begin(), scores.end());`
    // std::min_element keeps the first element for which no later element
    // compares strictly smaller (operator<).
    let vals: Vec<f64> = scores
        .iter()
        .map(|s| f64::from_bits(s.load(std::sync::atomic::Ordering::Relaxed)))
        .collect();
    if !vals.is_empty() {
        let mut min_i = 0usize;
        for i in 1..vals.len() {
            if vals[i] < vals[min_i] {
                min_i = i;
            }
        }
        // Rotfinder.cpp:277-278 — `ret = *(from + std::distance(scores.begin(), it));`
        ret = inputs[min_i];
    }

    // Rotfinder.cpp:280
    ret
}

// ===========================================================================
// Rotfinder.cpp:287-325
// ===========================================================================

/// Rotfinder.cpp:287-325 `template<unsigned MAX_ITER> struct RotfinderBoilerplate`.
///
/// `status` is an atomic: the pin's `++status` runs inside the objective, which `find_min_score` calls from the
/// workers of `execution::for_each(ex_tbb, ..)`.
pub struct RotfinderBoilerplate<'p, 'a, const MAX_ITER: u32> {
    /// Rotfinder.cpp:291 `int status = 0;`
    pub status: std::sync::atomic::AtomicI32,
    /// Rotfinder.cpp:292
    pub mesh: crate::triangle_mesh::ModelMesh,
    /// Rotfinder.cpp:293
    pub max_tries: u32,
    /// Rotfinder.cpp:294
    pub params: &'p RotOptimizeParams<'a>,
}

impl<'p, 'a, const MAX_ITER: u32> RotfinderBoilerplate<'p, 'a, MAX_ITER> {
    /// Rotfinder.cpp:289 `static constexpr unsigned MAX_TRIES = MAX_ITER;`
    pub const MAX_TRIES: u32 = MAX_ITER;

    // Assemble the mesh with the correct transformation to be used in rotation
    // optimization.
    /// Rotfinder.cpp:298-313 `static TriangleMesh get_mesh_to_rotate(const ModelObject &mo)`
    pub fn get_mesh_to_rotate(mo: &crate::model::ModelObject) -> crate::triangle_mesh::ModelMesh {
        use crate::geometry::geometry::{assemble_transform, Vec3d};
        // Rotfinder.cpp:300
        let mut mesh = mo.raw_mesh();

        // Rotfinder.cpp:302
        let mi = &mo.instances[0];
        // Rotfinder.cpp:303-304
        let rotation = Vec3d::zeros();
        let offset = Vec3d::zeros();
        // Rotfinder.cpp:305-308
        let trafo_instance = assemble_transform(&offset, &rotation, &mi.get_scaling_factor(), &mi.get_mirror());

        // Rotfinder.cpp:310
        mesh.transform(&trafo_instance, false);

        // Rotfinder.cpp:312
        mesh
    }

    /// Rotfinder.cpp:315-321 `RotfinderBoilerplate(const ModelObject &mo, const RotOptimizeParams &p)`
    pub fn new(mo: &crate::model::ModelObject, p: &'p RotOptimizeParams<'a>) -> Self {
        Self {
            status: std::sync::atomic::AtomicI32::new(0),
            // Rotfinder.cpp:316
            mesh: Self::get_mesh_to_rotate(mo),
            // Rotfinder.cpp:318 — `max_tries(p.accuracy() * MAX_TRIES)`: a float product truncated to unsigned
            max_tries: (p.get_accuracy() * (Self::MAX_TRIES as f32)) as u32,
            // Rotfinder.cpp:317
            params: p,
        }
    }

    /// Rotfinder.cpp:323 `void statusfn() { params.statuscb()(++status * 100.0 / max_tries); }` (the double is
    /// converted to the callback's `int`).
    pub fn statusfn(&self) {
        let status = self.status.fetch_add(1, std::sync::atomic::Ordering::Relaxed).wrapping_add(1);
        (self.params.get_statuscb())((status as f64 * 100.0 / self.max_tries as f64) as i32);
    }

    /// Rotfinder.cpp:324 `bool stopcond() { return ! params.statuscb()(-1); }`
    pub fn stopcond(&self) -> bool {
        !(self.params.get_statuscb())(-1)
    }

    /// The pin's `[&bp] { return bp.stopcond(); }` (Rotfinder.cpp:336, 392) for `opt::StopCriteria`, whose
    /// condition outlives a borrow here: the same call on a copy of the callback.
    fn stop_condition(&self) -> impl Fn() -> bool + Send + Sync + 'static {
        let statuscb = self.params.get_statuscb().clone();
        move || !statuscb(-1)
    }
}

/// Rotfinder.cpp:327-353 `Vec2d find_best_misalignment_rotation(const ModelObject &mo, const RotOptimizeParams &params)`
/// (Rotfinder.hpp:44-59). The solver is `opt::Optimizer<opt::AlgBruteForce>` (BruteforceOptimizer.hpp), a grid
/// over [-PI, PI]^2: no NLopt entry runs.
pub fn find_best_misalignment_rotation(mo: &crate::model::ModelObject, params: &RotOptimizeParams) -> crate::geometry::geometry::Vec2d {
    use crate::optimize::bruteforce_optimizer::BruteForceOptimizer;
    use crate::optimize::optimizer::{bounds, initvals, Bound, Optimizer, StopCriteria};
    // Rotfinder.cpp:330
    let bp = RotfinderBoilerplate::<1000>::new(mo, params);

    // Preparing the optimizer.
    // Rotfinder.cpp:333 — `size_t gridsize = std::sqrt(bp.max_tries);`
    let gridsize = (bp.max_tries as f64).sqrt() as usize;
    // Rotfinder.cpp:334-338
    let mut stc = StopCriteria::new();
    stc.max_iterations(bp.max_tries as f64);
    stc.set_stop_condition(bp.stop_condition());
    let mut solver = BruteForceOptimizer::new(stc, gridsize);

    // We are searching rotations around only two axes x, y. Thus the
    // problem becomes a 2 dimensional optimization task.
    // We can specify the bounds for a dimension in the following way:
    // Rotfinder.cpp:343
    let bounds = bounds([Bound::new(-PI, PI), Bound::new(-PI, PI)]);

    // Rotfinder.cpp:345-350
    Optimizer::<2>::to_max(&mut solver);
    let result = Optimizer::<2>::optimize(
        &mut solver,
        |rot: &XYRotation| {
            bp.statusfn();
            get_misalginment_score(&bp.mesh.its, &to_transform3f(rot))
        },
        &initvals([0., 0.]),
        &bounds,
    );

    // Rotfinder.cpp:352
    crate::geometry::geometry::Vec2d::new(result.optimum[0], result.optimum[1])
}

/// Rotfinder.cpp:355-413 `Vec2d find_least_supports_rotation(const ModelObject &mo, const RotOptimizeParams &params)`
/// (Rotfinder.hpp:44-59). An `Err` is the exception the pin's `pocfg.apply(mo.config.get())` throws for a key
/// of the object's configuration that `SLAPrintObjectConfig` has no member for (UnknownOptionException), or the
/// one an option's `set` throws for another class of option.
pub fn find_least_supports_rotation(
    mo: &crate::model::ModelObject,
    params: &RotOptimizeParams,
) -> Result<crate::geometry::geometry::Vec2d, crate::config::ConfigurationError> {
    use crate::optimize::bruteforce_optimizer::BruteForceOptimizer;
    use crate::optimize::optimizer::{bounds, initvals, Bound, Optimizer, StopCriteria};
    // Rotfinder.cpp:358
    let mut bp = RotfinderBoilerplate::<1000>::new(mo, params);

    // Rotfinder.cpp:360-362
    let mut pocfg = sla_print_object_config_defaults();
    if let Some(print_config) = params.get_print_config() {
        sla_print_object_config_apply(&mut pocfg, print_config, true)?;
    }

    // Rotfinder.cpp:364
    sla_print_object_config_apply(&mut pocfg, mo.config.get(), false)?;

    // Rotfinder.cpp:366
    let rot: XYRotation;

    // Different search methods have to be used depending on the model elevation
    // Rotfinder.cpp:369
    if is_on_floor(&pocfg) {
        // Rotfinder.cpp:371-372
        let inputs = get_chull_rotations(&bp.mesh, bp.max_tries as usize);
        bp.max_tries = inputs.len() as u32;

        // If the model can be placed on the bed directly, we only need to
        // check the 3D convex hull face rotations.

        // Rotfinder.cpp:377-381 — the objective returns the score's float; `scores[i] = fn(..)` widens it
        let bp = &bp;
        let objfn = |rot: &XYRotation| -> f64 {
            bp.statusfn();
            let tr = to_transform3f(rot);
            get_supportedness_onfloor_score(&bp.mesh.its, &tr) as f64
        };

        // Rotfinder.cpp:383-385
        rot = find_min_score::<2, _, _>(objfn, &inputs, || bp.stopcond());
    } else {
        // Preparing the optimizer.
        // Rotfinder.cpp:389 — 2D grid has gridsize^2 calls
        let gridsize = (bp.max_tries as f64).sqrt() as usize;
        // Rotfinder.cpp:390-394
        let mut stc = StopCriteria::new();
        stc.max_iterations(bp.max_tries as f64);
        stc.set_stop_condition(bp.stop_condition());
        let mut solver = BruteForceOptimizer::new(stc, gridsize);

        // We are searching rotations around only two axes x, y. Thus the
        // problem becomes a 2 dimensional optimization task.
        // We can specify the bounds for a dimension in the following way:
        // Rotfinder.cpp:399
        let bounds = bounds([Bound::new(-PI, PI), Bound::new(-PI, PI)]);

        // Rotfinder.cpp:401-406
        Optimizer::<2>::to_min(&mut solver);
        let result = Optimizer::<2>::optimize(
            &mut solver,
            |rot: &XYRotation| {
                bp.statusfn();
                get_supportedness_score_of_mesh::get_supportedness_score(&bp.mesh.its, &to_transform3f(rot))
            },
            &initvals([0., 0.]),
            &bounds,
        );

        // Save the result
        // Rotfinder.cpp:409
        rot = result.optimum;
    }

    // Rotfinder.cpp:412
    Ok(crate::geometry::geometry::Vec2d::new(rot[0], rot[1]))
}

// Rotfinder.cpp:415-430
#[inline]
pub fn bounding_box_with_tr(its: &indexed_triangle_set, tr: &Transform3f) -> BoundingBoxf3 {
    // Rotfinder.cpp:418-419 — `return {};`
    if its.vertices.is_empty() {
        return BoundingBoxf3::new();
    }

    // Rotfinder.cpp:421
    let front = transform_point(tr, &its.vertices[0]);
    let mut bmin = front;
    let mut bmax = front;

    // Rotfinder.cpp:423-427
    for p in &its.vertices {
        // Rotfinder.cpp:424
        let pp = transform_point(tr, p);
        // Rotfinder.cpp:425 — `bmin = pp.cwiseMin(bmin);`
        bmin = pp.inf(&bmin);
        // Rotfinder.cpp:426 — `bmax = pp.cwiseMax(bmax);`
        bmax = pp.sup(&bmax);
    }

    // Rotfinder.cpp:429 — `{bmin.cast<double>(), bmax.cast<double>()}`
    // (BoundingBox3Base two-point constructor, which computes `defined`)
    BoundingBoxf3::new_from_points(
        crate::geometry::Vec3d::new(bmin.x as f64, bmin.y as f64, bmin.z as f64),
        crate::geometry::Vec3d::new(bmax.x as f64, bmax.y as f64, bmax.z as f64),
    )
}

/// Rotfinder.cpp:432-474 `Vec2d find_min_z_height_rotation(const ModelObject &mo, const RotOptimizeParams &params)`:
/// every face of the 3D convex hull turned down, the lowest bounding box wins (`find_min_score`; no NLopt entry).
pub fn find_min_z_height_rotation(mo: &crate::model::ModelObject, params: &RotOptimizeParams) -> crate::geometry::geometry::Vec2d {
    // Rotfinder.cpp:435
    let mut bp = RotfinderBoilerplate::<1000>::new(mo, params);

    // Rotfinder.cpp:437
    let chull = bp.mesh.convex_hull_3d();
    // Rotfinder.cpp:438
    let mut inputs: Vec<XYRotation> = Vec::with_capacity(chull.its.indices.len());
    // Rotfinder.cpp:439-442
    let rotcmp = |r1: &XYRotation, r2: &XYRotation| -> bool {
        let (xdiff, ydiff) = (r1[0] - r2[0], r1[1] - r2[1]);
        if xdiff.abs() < crate::libslic3r::EPSILON {
            ydiff < 0.0
        } else {
            xdiff < 0.0
        }
    };
    // Rotfinder.cpp:443-446
    let eqcmp = |r1: &XYRotation, r2: &XYRotation| -> bool {
        let (xdiff, ydiff) = (r1[0] - r2[0], r1[1] - r2[1]);
        xdiff.abs() < crate::libslic3r::EPSILON && ydiff.abs() < crate::libslic3r::EPSILON
    };

    // Rotfinder.cpp:448-458
    for fi in 0..chull.its.indices.len() {
        // Rotfinder.cpp:449
        let fc = Facestats::new(&get_triangle_vertices(&chull.its, fi));

        // Rotfinder.cpp:451-452
        let (_, tr) = face_down_rotation(&fc.normal);
        let rot = from_transform3f(&tr);

        // Rotfinder.cpp:454 — std::lower_bound(inputs.begin(), inputs.end(), rot, rotcmp): libc++'s halving loop
        // (rotcmp is not a strict weak order, so the steps are the pin's own)
        let (mut first, mut len) = (0usize, inputs.len());
        while len != 0 {
            let half = len / 2;
            let mid = first + half;
            if rotcmp(&inputs[mid], &rot) {
                first = mid + 1;
                len -= half + 1;
            } else {
                len = half;
            }
        }
        let it = first;

        // Rotfinder.cpp:456-457
        if it == inputs.len() || !eqcmp(&inputs[it], &rot) {
            inputs.insert(it, rot);
        }
    }

    // Rotfinder.cpp:460-461
    inputs.shrink_to_fit();
    bp.max_tries = inputs.len() as u32;

    // Rotfinder.cpp:463-467
    let bp = &bp;
    let objfn = |rot: &XYRotation| -> f64 {
        bp.statusfn();
        let tr = to_transform3f(rot);
        bounding_box_with_tr(&chull.its, &tr).size().z
    };

    // Rotfinder.cpp:469-471
    let rot = find_min_score::<2, _, _>(objfn, &inputs, || bp.stopcond());

    // Rotfinder.cpp:473
    crate::geometry::geometry::Vec2d::new(rot[0], rot[1])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit_triangle_its() -> indexed_triangle_set {
        indexed_triangle_set {
            vertices: vec![
                Vec3f::new(0.0, 0.0, 0.0),
                Vec3f::new(1.0, 0.0, 0.0),
                Vec3f::new(0.0, 1.0, 0.0),
            ],
            indices: vec![Vector3::new(0, 1, 2)],
            ..Default::default()
        }
    }

    #[test]
    fn test_facestats_unit_triangle() {
        let tri = [
            Vec3f::new(0.0, 0.0, 0.0),
            Vec3f::new(1.0, 0.0, 0.0),
            Vec3f::new(0.0, 1.0, 0.0),
        ];
        let fc = Facestats::new(&tri);
        assert_eq!(fc.area, 0.5);
        assert_eq!(fc.normal, Vec3f::new(0.0, 0.0, 1.0));
    }

    #[test]
    fn test_facestats_degenerate_triangle_keeps_zero_normal() {
        // Eigen normalized() returns the zero vector unchanged.
        let tri = [
            Vec3f::new(0.0, 0.0, 0.0),
            Vec3f::new(1.0, 0.0, 0.0),
            Vec3f::new(2.0, 0.0, 0.0),
        ];
        let fc = Facestats::new(&tri);
        assert_eq!(fc.area, 0.0);
        assert_eq!(fc.normal, Vec3f::new(0.0, 0.0, 0.0));
    }

    #[test]
    fn test_get_misalginment_score_axis_aligned() {
        let its = unit_triangle_its();
        let tr = Transform3f::identity();
        // score per face = area * (|nx|+|ny|+|nz|) = 0.5 * 1 = 0.5
        // scaled -> 50000, unscaled -> 0.5, / facecount=1 -> 0.5
        let s = get_misalginment_score(&its, &tr);
        assert!((s - 0.5).abs() < 1e-9, "s = {s}");
    }

    #[test]
    fn test_get_misalginment_score_empty_mesh_nan() {
        let its = indexed_triangle_set::default();
        assert!(get_misalginment_score(&its, &Transform3f::identity()).is_nan());
    }

    #[test]
    fn test_get_supportedness_score_down_facing() {
        // Normal pointing DOWN: cosphi = 1, acos = 0, phi = 1 -> sqrt(area).
        let fc = Facestats {
            normal: Vec3f::new(0.0, 0.0, -1.0),
            area: 4.0,
        };
        let s = get_supportedness_score(&fc);
        assert!((s - 2.0).abs() < 1e-6, "s = {s}");
    }

    #[test]
    fn test_find_ground_level_identity() {
        let its = unit_triangle_its();
        let z = find_ground_level(&its, &Transform3f::identity(), 4);
        assert_eq!(z, 0.0);
    }

    #[test]
    fn test_to_from_transform3f_roundtrip() {
        let rot: XYRotation = [0.3, 0.5];
        let tr = to_transform3f(&rot);
        let back = from_transform3f(&tr);
        if crate::faithful_gate("TRANSFORMATION_EIGEN") {
            // Geometry.cpp:327 `eulerAngles(2, 1, 0)` picks the other, equivalent branch for
            // Ry(0.5)*Rx(0.3): the pin built with Eigen 5.0.1 returns
            // (-2.8415926510965814, 2.6415926398815799, 3.1415926529727924).
            assert!((back[0] - (-2.8415926510965814)).abs() < 1e-12, "x = {}", back[0]);
            assert!((back[1] - 2.6415926398815799).abs() < 1e-12, "y = {}", back[1]);
        } else {
            // TRANSFORMATION_EIGEN=0: the former nalgebra decomposition.
            assert!((back[0] - 0.3).abs() < 1e-5, "x = {}", back[0]);
            assert!((back[1] - 0.5).abs() < 1e-5, "y = {}", back[1]);
        }
    }

    #[test]
    fn test_bounding_box_with_tr_identity() {
        let its = unit_triangle_its();
        let bb = bounding_box_with_tr(&its, &Transform3f::identity());
        assert_eq!(bb.min.x, 0.0);
        assert_eq!(bb.min.y, 0.0);
        assert_eq!(bb.max.x, 1.0);
        assert_eq!(bb.max.y, 1.0);
        // flat in z -> `defined` is false per BoundingBox.hpp:110-112 semantics
        assert!(!bb.defined);
    }

    #[test]
    fn test_bounding_box_with_tr_empty() {
        let its = indexed_triangle_set::default();
        let bb = bounding_box_with_tr(&its, &Transform3f::identity());
        assert!(!bb.defined);
    }

    #[test]
    fn test_find_min_score_picks_minimum() {
        let inputs: Vec<[f64; 2]> = vec![[3.0, 0.0], [1.0, 0.0], [2.0, 0.0]];
        let best = find_min_score(|x: &[f64; 2]| x[0], &inputs, || false);
        assert_eq!(best, [1.0, 0.0]);
    }

    #[test]
    fn test_find_min_score_empty_inputs() {
        let inputs: Vec<[f64; 2]> = Vec::new();
        let best = find_min_score(|x: &[f64; 2]| x[0], &inputs, || false);
        assert_eq!(best, [0.0, 0.0]);
    }

    #[test]
    fn test_sum_score_adds() {
        let s: i64 = sum_score(|i: usize| i as i64, 5, 4);
        assert_eq!(s, 10);
    }

    #[test]
    fn test_rot_optimize_params_defaults() {
        let p = RotOptimizeParams::default();
        assert_eq!(p.get_accuracy(), 1.0);
        assert!(p.get_print_config().is_none());
        assert!((p.get_statuscb())(50));
    }
}
