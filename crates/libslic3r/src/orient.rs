//! Faithful 1:1 port of `Orient.{hpp,cpp}` from BambuStudio libslic3r.
//!
//! C++ Reference:
//! - src/libslic3r/Orient.hpp (171 lines)
//! - src/libslic3r/Orient.cpp (789 lines)
//!
//! Auto-orientation: find the orientation of a mesh that minimizes the support
//! area / overhang cost. This drives byte-exact G-code parity, so fidelity is
//! everything: same constants, same float arithmetic, same control flow.
//!
//! PORTING STATUS (partial):
//! The pure-data structures (`OrientMesh`, `OrientParams`, `OrientParamsArea`,
//! `CostItems`) and the pure-math `AutoOrienter` helpers (`quantize_vec3f`,
//! `add_supplements`, `remove_duplicates`, `argsort`, `target_function`,
//! `area_cumulation`, `area_cumulation_accurate`) are ported faithfully here.
//!
//! The mesh-bound methods (`preprocess`, `process`, `project_vertices`,
//! `get_features`, `find_cooling_direction`, `find_cooling_direction2`), the
//! free functions (`_orient`, `orient`, `orient_for_cooling`) and the
//! `ModelObject`/`ModelInstance` overloads are BLOCKED on un-ported
//! dependencies (see the per-item notes). They are intentionally NOT stubbed
//! with fake logic; the original C++ is preserved as documentation so a future
//! porter can complete them once the dependencies land. The blocking
//! dependencies are:
//!   * `TriangleMesh::its` (indexed_triangle_set member) with `facet_area(i)`,
//!     `get_vertex(i,j)`, `get_property(i)` — not present on the Rust
//!     `TriangleMesh`/`indexed_triangle_set`.
//!   * `TriangleMesh::convex_hull_3d()` returning a 3D hull *mesh* — the Rust
//!     `geometry::convex_hull_3d` only computes a 2D XY-projected hull.
//!   * `its_volume(its)` — not ported.
//!   * `BoundingBoxf3::area()` (box surface area) / `radius()` — not on
//!     `geometry::BoundingBox3F`.
//!   * `TriangleMesh::rotate_x/y/z`, `rotate(angle, axis)`, `center()`,
//!     `translate(x,y,z)`, `TriangleMesh(its)` ctor — not present.
//!   * `Geometry::rotation_from_two_vectors`, `Geometry::extract_euler_angles`
//!     — not ported into `geometry`.
//!   * `Model`/`ModelObject`/`ModelInstance` rotation/config API
//!     (`config.has`, `opt_int`, `rotate`, `ensure_on_bed`, `get_object`) —
//!     the Rust `model.rs` is a simplified subset.
//!   * `tbb::parallel_for` — no native TBB backend (wasm-safe constraint).

use nalgebra::{DMatrix, DVector, Matrix3, Vector3};

use crate::libslic3r::EPSILON;
use crate::normal_utils::Vec3f;

/// 3D double-precision vector, mirroring C++ `Vec3d` (Eigen `Matrix<double,3,1>`).
/// Point.hpp
pub type Vec3d = Vector3<f64>;
/// 3x3 double-precision matrix, mirroring C++ `Matrix3d` (Eigen `Matrix3d`).
/// Point.hpp
pub type Matrix3d = Matrix3<f64>;
/// stl_normal == Vec3f, mirroring admesh/stl.h.
type StlNormal = Vec3f;

/// `static constexpr double PI = 3.141592653589793238;`
/// libslic3r.h:59 — Orient.cpp uses the libslic3r `PI` constant directly.
const PI: f64 = 3.141_592_653_589_793_238;

/// Fan direction, mirroring C++ `enum FanDirection`.
/// PrintConfig.hpp:291-296
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FanDirection {
    /// PrintConfig.hpp:292
    FdUndefine = 0,
    /// PrintConfig.hpp:293
    FdLeft,
    /// PrintConfig.hpp:294
    FdRight,
    /// PrintConfig.hpp:295
    FdBoth,
}

// =====================================================================
// Orient.hpp
// =====================================================================

/// A logical bed representing an object not being orientd. Either the orient
/// has not yet successfully run on this OrientPolygon or it could not fit the
/// object due to overly large size or invalid geometry.
/// Orient.hpp:14
pub const UNORIENTD: i32 = -1;

/// Input/Output structure for the orient() function. The mesh field will not
/// be modified during orientment. Instead, the translation and rotation fields
/// will mark the needed transformation for the polygon to be in the orientd
/// position. These can also be set to an initial offset and rotation.
///
/// The bed_idx field will indicate the logical bed into which the
/// polygon belongs: UNORIENTD means no place for the polygon
/// (also the initial state before orient), 0..N means the index of the bed.
/// Zero is the physical bed, larger than zero means a virtual bed.
/// Orient.hpp:25-49
#[derive(Clone)]
pub struct OrientMesh {
    /// The real mesh data
    /// Orient.hpp:26
    pub mesh: crate::triangle_mesh::TriangleMesh,
    /// Orient.hpp:27
    pub overhang_angle: f64,
    /// Orient.hpp:28
    pub angle: f64,
    /// Orient.hpp:29
    pub angle_vertical: f64,
    /// Orient.hpp:30
    pub axis: Vec3d,
    /// Orient.hpp:31
    pub axis_vertical: Vec3d,
    /// Orient.hpp:32
    pub orientation: Vec3d,
    /// Orient.hpp:33
    pub orientation_vertical: Vec3d,
    /// Orient.hpp:34
    pub rotation_matrix: Matrix3d,
    /// Orient.hpp:35
    pub rotation_matrix_vertical: Matrix3d,
    /// Orient.hpp:36
    pub euler_angles: Vec3d,
    /// Orient.hpp:37
    pub euler_angles_vertical: Vec3d,
    /// Orient.hpp:38
    pub cooling_direction: Vec3d,
    /// Orient.hpp:39
    pub has_cooling_fan: bool,
    /// Orient.hpp:41
    pub name: String,
    /// Optional setter function which can store arbitrary data in its closure
    /// Orient.hpp:44 `std::function<void(const OrientMesh&)> setter = nullptr;` (a copyable callable: an `Arc`,
    /// so that a copy of the mesh calls the same closure as `std::function`'s copy does; nothing in libslic3r
    /// sets it, the application's orient job does)
    pub setter: Option<std::sync::Arc<dyn Fn(&OrientMesh) + Send + Sync>>,
}

impl OrientMesh {
    /// Helper function to call the setter with the orient data arguments
    /// Orient.hpp:47 `void apply() const { if (setter) setter(*this); }`
    pub fn apply(&self) {
        if let Some(setter) = &self.setter {
            setter(self);
        }
    }
}

impl Default for OrientMesh {
    fn default() -> Self {
        Self {
            mesh: crate::triangle_mesh::TriangleMesh::new(),
            // Orient.hpp:27
            overhang_angle: 30.0,
            // Orient.hpp:28
            angle: 0.0,
            // Orient.hpp:29
            angle_vertical: 0.0,
            // Orient.hpp:30
            axis: Vec3d::new(0.0, 0.0, 1.0),
            // Orient.hpp:31
            axis_vertical: Vec3d::new(0.0, 0.0, 1.0),
            // Orient.hpp:32
            orientation: Vec3d::new(0.0, 0.0, 1.0),
            // Orient.hpp:33
            orientation_vertical: Vec3d::new(-1.0, 0.0, 0.0),
            // Orient.hpp:34
            rotation_matrix: Matrix3d::identity(),
            // Orient.hpp:35
            rotation_matrix_vertical: Matrix3d::identity(),
            // Orient.hpp:36
            euler_angles: Vec3d::new(0.0, 0.0, 0.0),
            // Orient.hpp:37
            euler_angles_vertical: Vec3d::new(0.0, 0.0, 0.0),
            // Orient.hpp:38
            cooling_direction: Vec3d::new(0.0, 0.0, 0.0),
            // Orient.hpp:39
            has_cooling_fan: false,
            // Orient.hpp:41
            name: String::new(),
            // Orient.hpp:44
            setter: None,
        }
    }
}

/// params for minimizing support area
/// Orient.hpp:52-98
#[derive(Clone)]
pub struct OrientParamsArea {
    /// Orient.hpp:53
    pub tar_a: f32,
    /// Orient.hpp:54
    pub tar_b: f32,
    /// Orient.hpp:55
    pub relative_f: f32,
    /// Orient.hpp:56
    pub contour_f: f32,
    /// Orient.hpp:57
    pub bottom_f: f32,
    /// Orient.hpp:58
    pub bottom_hull_f: f32,
    /// Orient.hpp:59
    pub tar_c: f32,
    /// Orient.hpp:60
    pub tar_d: f32,
    /// Orient.hpp:61
    pub tar_e: f32,
    /// Orient.hpp:62 //0.0475;
    pub first_lay_h: f32,
    /// Orient.hpp:63
    pub vector_tol: f32,
    /// Orient.hpp:64
    pub negl_face_size: f32,
    /// Orient.hpp:65
    pub ascent: f32,
    /// Orient.hpp:66
    pub plafond_adv: f32,
    /// Orient.hpp:67
    pub contour_amount: f32,
    /// Orient.hpp:68
    pub ov_h: f32,
    /// Orient.hpp:69
    pub height_offset: f32,
    /// Orient.hpp:70
    pub height_log: f32,
    /// Orient.hpp:71
    pub height_log_k: f32,
    /// cos(1.4\degree) for low angle face 0.9997f
    /// Orient.hpp:72
    pub laf_max: f32,
    /// cos(14\degree) 0.9703f
    /// Orient.hpp:73
    pub laf_min: f32,
    /// Orient.hpp:74 //0.01f
    pub tar_laf: f32,
    /// Orient.hpp:75
    pub tar_proj_area: f32,
    /// min bottom area. If lower than it the object may be unstable
    /// Orient.hpp:76
    pub bottom_min: f32,
    /// max bottom area. If get to it the object is stable enough (further increase bottom area won't do more help)
    /// Orient.hpp:77
    pub bottom_max: f32,
    /// Orient.hpp:78
    pub height_to_bottom_hull_ratio_min: f32,
    /// max bottom hull area
    /// Orient.hpp:79
    pub bottom_hull_max: f32,
    /// penalty of generating supports on appearance face
    /// Orient.hpp:80
    pub apperance_face_supp: f32,
    /// Orient.hpp:82
    pub overhang_angle: f32,
    /// Orient.hpp:83
    pub use_low_angle_face: bool,
    /// Orient.hpp:84
    pub min_volume: bool,
    /// Orient.hpp:85
    pub fun_dir: Vec3f,
    /// Allow parallel execution.
    /// Orient.hpp:88
    pub parallel: bool,
    // Orient.hpp:92 `progressind` / Orient.hpp:95 `stopcondition`: std::function
    // callbacks. Omitted from the data struct (threaded as explicit closure
    // arguments where the algorithm uses them, matching the C++ call sites).
}

impl Default for OrientParamsArea {
    /// `OrientParamsArea() = default;`
    /// Orient.hpp:97 — default member initializers from Orient.hpp:53-89.
    fn default() -> Self {
        Self {
            tar_a: 0.015,
            tar_b: 0.177,
            relative_f: 20.0,
            contour_f: 0.5,
            bottom_f: 2.5,
            bottom_hull_f: 0.1,
            tar_c: 0.1,
            tar_d: 1.0,
            tar_e: 0.0115,
            first_lay_h: 0.2,
            vector_tol: -0.00083,
            negl_face_size: 0.01,
            ascent: -0.86602540378,
            plafond_adv: 0.0599,
            contour_amount: 0.0182427,
            ov_h: 2.574,
            height_offset: 2.3728,
            height_log: 0.041375,
            height_log_k: 1.9325457,
            laf_max: 0.999,
            laf_min: 0.97,
            tar_laf: 0.001,
            tar_proj_area: 0.1,
            bottom_min: 0.1,
            bottom_max: 2000.0,
            height_to_bottom_hull_ratio_min: 1.0,
            bottom_hull_max: 2000.0,
            apperance_face_supp: 3.0,
            overhang_angle: 30.0,
            use_low_angle_face: true,
            min_volume: false,
            fun_dir: Vec3f::new(0.0, 0.0, 0.0),
            parallel: true,
        }
    }
}

/// Orient.hpp:100-147
#[derive(Clone)]
pub struct OrientParams {
    /// Orient.hpp:101 //0.128f;
    pub tar_a: f32,
    /// Orient.hpp:102
    pub tar_b: f32,
    /// Orient.hpp:103
    pub relative_f: f32,
    /// Orient.hpp:104
    pub contour_f: f32,
    /// Orient.hpp:105
    pub bottom_f: f32,
    /// Orient.hpp:106
    pub bottom_hull_f: f32,
    /// Orient.hpp:107
    pub tar_c: f32,
    /// Orient.hpp:108
    pub tar_d: f32,
    /// Orient.hpp:109 //0.032157292647062234;
    pub tar_e: f32,
    /// Orient.hpp:110 //0.029;
    pub first_lay_h: f32,
    /// Orient.hpp:111
    pub vector_tol: f32,
    /// Orient.hpp:112
    pub negl_face_size: f32,
    /// Orient.hpp:113
    pub ascent: f32,
    /// Orient.hpp:114
    pub plafond_adv: f32,
    /// Orient.hpp:115
    pub contour_amount: f32,
    /// Orient.hpp:116
    pub ov_h: f32,
    /// Orient.hpp:117
    pub height_offset: f32,
    /// Orient.hpp:118
    pub height_log: f32,
    /// Orient.hpp:119
    pub height_log_k: f32,
    /// cos(1.4\degree) for low angle face //0.9997f;
    /// Orient.hpp:120
    pub laf_max: f32,
    /// cos(14\degree) 0.9703f;
    /// Orient.hpp:121
    pub laf_min: f32,
    /// Orient.hpp:122 //0.1f
    pub tar_laf: f32,
    /// Orient.hpp:123
    pub tar_proj_area: f32,
    /// min bottom area. If lower than it the objects may be unstable
    /// Orient.hpp:124
    pub bottom_min: f32,
    /// Orient.hpp:125 //400
    pub bottom_max: f32,
    /// Orient.hpp:126
    pub height_to_bottom_hull_ratio_min: f32,
    /// max bottom hull area to clip //600
    /// Orient.hpp:127
    pub bottom_hull_max: f32,
    /// penalty of generating supports on appearance face
    /// Orient.hpp:128
    pub apperance_face_supp: f32,
    /// Orient.hpp:130
    pub overhang_angle: f32,
    /// Orient.hpp:131
    pub use_low_angle_face: bool,
    /// Orient.hpp:132
    pub min_volume: bool,
    /// Orient.hpp:133
    pub fun_dir: Vec3f,
    /// Allow parallel execution.
    /// Orient.hpp:137
    pub parallel: bool,
    // Orient.hpp:141 `progressind` / Orient.hpp:144 `stopcondition`: std::function
    // callbacks; threaded as explicit closure arguments at the call sites.
}

impl Default for OrientParams {
    /// `OrientParams() = default;`
    /// Orient.hpp:146 — default member initializers from Orient.hpp:101-137.
    fn default() -> Self {
        let rules = crate::engine::engine().orient_rules();
        Self {
            tar_a: 0.01,
            tar_b: 0.177,
            relative_f: 6.610621027964314,
            contour_f: 0.23228623269775997,
            bottom_f: 1.167152017941474,
            bottom_hull_f: 0.1,
            tar_c: 0.24308070476924726,
            tar_d: 0.6284515508160871,
            tar_e: 0.0,
            first_lay_h: 0.2,
            vector_tol: -0.0011163303070972383,
            negl_face_size: 0.1,
            ascent: rules.ascent,
            plafond_adv: 0.04079208948120519,
            contour_amount: 0.0101472219892684,
            ov_h: 1.0370178217794535,
            height_offset: 2.7417608343142073,
            height_log: 0.06442030687034085,
            height_log_k: 0.3933594673063997,
            laf_max: 0.999,
            laf_min: 0.9703,
            tar_laf: 0.01,
            tar_proj_area: 0.1,
            bottom_min: 0.1,
            bottom_max: 2000.0,
            height_to_bottom_hull_ratio_min: 1.0,
            bottom_hull_max: 2000.0,
            apperance_face_supp: 3.0,
            overhang_angle: rules.overhang_angle,
            use_low_angle_face: true,
            min_volume: false,
            fun_dir: Vec3f::new(0.0, 0.0, 0.0),
            parallel: false,
        }
    }
}

/// `using OrientMeshs = std::vector<OrientMesh>;`
/// Orient.hpp:149
pub type OrientMeshs = Vec<OrientMesh>;

// =====================================================================
// Orient.cpp
// =====================================================================

/// How an engine's Auto Orient differs from another's (Orient.cpp, Orient.hpp of the three pins).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrientRules {
    /// `add_principal_axes()`: the principal axes of the surface are weighed too.
    pub principal_axes: bool,
    /// `orient(ModelObject*)` takes `OrientParamsArea` and the object's `support_threshold_angle`; else the parameters stay
    /// the default ones.
    pub object_area_params: bool,
    /// `OrientParams::ASCENT` and `OrientParams::overhang_angle` as they are initialized.
    pub ascent: f32,
    pub overhang_angle: f32,
    /// The conditions of the bottom areas and `overhang_areas` are evaluated (`.eval()`) before they are used: a `select`
    /// on a plain array of booleans has no packets, the sum over plain `overhang_areas` has.
    pub areas_evaluated: bool,
    /// Every line of the log goes to the standard output too.
    pub prints: bool,
    /// The cooling weights are those of the orientation chosen, not of the first one.
    pub cooling_of_the_chosen: bool,
}

impl OrientRules {
    /// Bambu Studio
    pub const AREA_PARAMS: Self = Self {
        principal_axes: true,
        object_area_params: true,
        ascent: -0.86602540378,
        overhang_angle: 30.,
        areas_evaluated: false,
        prints: false,
        cooling_of_the_chosen: false,
    };
    /// OrcaSlicer and Snapmaker Orca
    pub const DEFAULT_PARAMS: Self = Self {
        principal_axes: false,
        object_area_params: false,
        ascent: -0.5,
        overhang_angle: 60.,
        areas_evaluated: true,
        prints: true,
        cooling_of_the_chosen: true,
    };
}

thread_local! {
    /// The info lines of the log, while [`with_log`] collects them.
    static LOG: std::cell::RefCell<Option<Vec<String>>> = const { std::cell::RefCell::new(None) };
}

/// Runs `orient` and gives the info lines it wrote to the log.
pub fn with_log(orient: impl FnOnce()) -> Vec<String> {
    LOG.set(Some(Vec::new()));
    orient();
    LOG.take().unwrap_or_default()
}

/// `BOOST_LOG_TRIVIAL(info) << line`, and `std::cout << line << std::endl` where the engine prints it.
fn log_line(line: impl FnOnce() -> String) {
    let prints = crate::engine::engine().orient_rules().prints;
    LOG.with_borrow_mut(|log| {
        if !prints && log.is_none() {
            return;
        }
        let line = line();
        if prints {
            println!("{line}");
        }
        if let Some(log) = log {
            log.push(line);
        }
    });
}

/// `operator<<` of a row vector in Eigen's default format: every number as wide as the widest, one space between.
fn row_text(v: &Vec3f, precision: usize) -> String {
    let texts = [v.x, v.y, v.z].map(|x| format!("{x:.precision$}"));
    let width = texts.iter().map(String::len).max().unwrap_or(0);
    texts.map(|text| format!("{text:>width$}")).join(" ")
}

/// Orient.cpp:29-53
#[derive(Clone)]
pub struct CostItems {
    /// Orient.cpp:30
    pub overhang: f32,
    /// Orient.cpp:31
    pub bottom: f32,
    /// Orient.cpp:32
    pub bottom_hull: f32,
    /// Orient.cpp:33
    pub contour: f32,
    /// area_of_low_angle_faces
    /// Orient.cpp:34
    pub area_laf: f32,
    /// area of projected 2D profile
    /// Orient.cpp:35
    pub area_projected: f32,
    /// Orient.cpp:36
    pub volume: f32,
    /// total area of all faces
    /// Orient.cpp:37
    pub area_total: f32,
    /// radius of bounding box
    /// Orient.cpp:38
    pub radius: f32,
    /// affects stability, the lower the better
    /// Orient.cpp:39
    pub height_to_bottom_hull_ratio: f32,
    /// Orient.cpp:40
    pub unprintability: f32,
    /// Orient.cpp:41
    pub areas_cooling: DVector<f32>,
}

impl Default for CostItems {
    /// `CostItems() { memset(this, 0, sizeof(*this)); }`
    /// Orient.cpp:43 — zero-initialize all fields.
    fn default() -> Self {
        Self {
            overhang: 0.0,
            bottom: 0.0,
            bottom_hull: 0.0,
            contour: 0.0,
            area_laf: 0.0,
            area_projected: 0.0,
            volume: 0.0,
            area_total: 0.0,
            radius: 0.0,
            height_to_bottom_hull_ratio: 0.0,
            unprintability: 0.0,
            // memset zeroes the Eigen::VectorXf header to an empty vector.
            areas_cooling: DVector::<f32>::zeros(0),
        }
    }
}

impl CostItems {
    /// `static std::string field_names()`
    /// Orient.cpp:44-46
    pub fn field_names() -> String {
        // Orient.cpp:45
        "                                      overhang, bottom, bothull, contour, A_laf, A_prj, unprintability".to_string()
    }

    /// `std::string field_values()`
    /// Orient.cpp:47-52
    pub fn field_values(&self) -> String {
        // Orient.cpp:49-51 — std::stringstream ss; ss << std::fixed << std::setprecision(1); the floats then go
        // through libc++'s num_put ("%.1f" of the value as a double): a NaN of either sign prints "nan" (Rust's
        // formatter writes "NaN"), an infinity "inf" / "-inf", a negative zero "-0.0".
        let v = |x: f32| -> String {
            if x.is_nan() {
                "nan".to_string()
            } else {
                format!("{:.1}", x as f64)
            }
        };
        format!(
            "{},\t{},\t{},\t{},\t{},\t{},\t{}",
            v(self.overhang),
            v(self.bottom),
            v(self.bottom_hull),
            v(self.contour),
            v(self.area_laf),
            v(self.area_projected),
            v(self.unprintability)
        )
    }
}

/// `struct VecHash` (Orient.cpp:106-110):
/// `std::hash<coord_t>()(int(n1(0)*100+100)) + std::hash<coord_t>()(int(n1(1)*100+100)) * 101 +
/// std::hash<coord_t>()(int(n1(2)*100+100)) * 10221`. `n1(k)*100+100` is float arithmetic that clang contracts to
/// `fmaf(n1(k), 100, 100)`; `int(...)` truncates; libc++'s `std::hash<int32_t>` is the value converted to `size_t`
/// (sign extended); the sum wraps in `size_t`.
fn vec_hash(n1: &Vec3f) -> u64 {
    let h = |v: f32| -> u64 { (v.mul_add(100.0, 100.0) as i32) as i64 as u64 };
    h(n1[0]).wrapping_add(h(n1[1]).wrapping_mul(101)).wrapping_add(h(n1[2]).wrapping_mul(10221))
}

/// `std::equal_to<stl_normal>`: Eigen's `operator==`, coefficient-wise float `==` (so `-0 == +0`).
#[inline]
fn stl_normal_eq(a: &Vec3f, b: &Vec3f) -> bool {
    a[0] == b[0] && a[1] == b[1] && a[2] == b[2]
}

/// The node before the first node of a bucket (libc++ `__bucket_list_[i]`): the table's before-begin node
/// (`__p1_.first()`) or a node.
#[derive(Clone, Copy, Debug)]
enum LibcxxBefore {
    First,
    Node(usize),
}

/// One node of the table (`__hash_node`): the key, its cached hash, the next node of the single list.
struct LibcxxNode<V> {
    key: Vec3f,
    hash: u64,
    next: Option<usize>,
    value: V,
}

/// libc++'s `std::unordered_map<stl_normal, V, VecHash>` (<__hash_table>, `__hash_table<..., _UniqueKeys>`) as far
/// as Orient.cpp uses it: `insert` / `operator[]` (`__emplace_unique_key_args`) and the iteration order of
/// `begin()..end()`, which decides the order `std::sort` sees and so which of equal areas comes first. One singly
/// linked list holds every node; a bucket points at the node before its first node; a new key goes after its
/// bucket's "before" node, or to the front of the list when the bucket is empty; `max_load_factor()` is 1, and a
/// rehash (`__rehash_unique` -> `__do_rehash`) walks the list and moves each node that does not follow a node of
/// its bucket to the front of its bucket's run.
struct LibcxxUnorderedMap<V> {
    nodes: Vec<LibcxxNode<V>>,
    /// `__p1_.first().__next_`
    first: Option<usize>,
    /// `__bucket_list_`
    buckets: Vec<Option<LibcxxBefore>>,
}

impl<V> LibcxxUnorderedMap<V> {
    fn new() -> Self {
        Self { nodes: Vec::new(), first: None, buckets: Vec::new() }
    }

    /// `__constrain_hash`
    #[inline]
    fn constrain_hash(h: u64, bc: usize) -> usize {
        let bc64 = bc as u64;
        if bc & (bc - 1) == 0 {
            (h & (bc64 - 1)) as usize
        } else if h < bc64 {
            h as usize
        } else {
            (h % bc64) as usize
        }
    }

    /// `__is_hash_power2`
    #[inline]
    fn is_hash_power2(bc: usize) -> bool {
        bc > 2 && bc & (bc - 1) == 0
    }

    /// `__next_prime`: the smallest prime not below `n`.
    fn next_prime(n: usize) -> usize {
        let is_prime = |m: usize| -> bool {
            if m < 2 {
                return false;
            }
            let mut d = 2usize;
            while d * d <= m {
                if m % d == 0 {
                    return false;
                }
                d += 1;
            }
            true
        };
        let mut m = n;
        while !is_prime(m) {
            m += 1;
        }
        m
    }

    /// `__next_hash_pow2`
    fn next_hash_pow2(n: usize) -> usize {
        if n < 2 {
            n
        } else {
            1usize << (usize::BITS - (n - 1).leading_zeros())
        }
    }

    fn next_of(&self, before: LibcxxBefore) -> Option<usize> {
        match before {
            LibcxxBefore::First => self.first,
            LibcxxBefore::Node(i) => self.nodes[i].next,
        }
    }

    fn set_next(&mut self, before: LibcxxBefore, next: Option<usize>) {
        match before {
            LibcxxBefore::First => self.first = next,
            LibcxxBefore::Node(i) => self.nodes[i].next = next,
        }
    }

    /// `__rehash_unique(n)` (`__rehash<true>`).
    fn rehash_unique(&mut self, n: usize) {
        let mut n = n;
        if n == 1 {
            n = 2;
        } else if n & (n - 1) != 0 {
            n = Self::next_prime(n);
        }
        let bc = self.buckets.len();
        if n > bc {
            self.do_rehash(n);
        } else if n < bc {
            let need = (self.nodes.len() as f32 / 1.0f32).ceil() as usize;
            n = n.max(if Self::is_hash_power2(bc) { Self::next_hash_pow2(need) } else { Self::next_prime(need) });
            if n < bc {
                self.do_rehash(n);
            }
        }
    }

    /// `__do_rehash<true>(nbc)`.
    fn do_rehash(&mut self, nbc: usize) {
        self.buckets = vec![None; nbc];
        let mut pp = LibcxxBefore::First;
        let Some(first) = self.first else { return };
        let mut chash = Self::constrain_hash(self.nodes[first].hash, nbc);
        self.buckets[chash] = Some(pp);
        let mut phash = chash;
        pp = LibcxxBefore::Node(first);
        let mut cp = self.nodes[first].next;
        while let Some(c) = cp {
            chash = Self::constrain_hash(self.nodes[c].hash, nbc);
            if chash == phash {
                pp = LibcxxBefore::Node(c);
            } else if self.buckets[chash].is_none() {
                self.buckets[chash] = Some(pp);
                pp = LibcxxBefore::Node(c);
                phash = chash;
            } else {
                // unique keys: the run to move is the node alone
                let np = c;
                let after = self.nodes[np].next;
                self.set_next(pp, after);
                let b = self.buckets[chash].expect("bucket");
                let bnext = self.next_of(b);
                self.nodes[np].next = bnext;
                self.set_next(b, Some(c));
            }
            cp = self.next_of(pp);
        }
    }

    /// `__emplace_unique_key_args(key, ...)`: the node of `key`, made with `make()` when the key is new.
    fn emplace_unique(&mut self, key: Vec3f, make: impl FnOnce() -> V) -> usize {
        let hash = vec_hash(&key);
        let mut bc = self.buckets.len();
        let mut chash = 0usize;
        if bc != 0 {
            chash = Self::constrain_hash(hash, bc);
            if let Some(before) = self.buckets[chash] {
                let mut nd = self.next_of(before);
                while let Some(i) = nd {
                    let nh = self.nodes[i].hash;
                    if !(nh == hash || Self::constrain_hash(nh, bc) == chash) {
                        break;
                    }
                    if nh == hash && stl_normal_eq(&self.nodes[i].key, &key) {
                        return i;
                    }
                    nd = self.nodes[i].next;
                }
            }
        }
        let idx = self.nodes.len();
        self.nodes.push(LibcxxNode { key, hash, next: None, value: make() });
        let size = idx; // size() before the insertion
        if ((size + 1) as f32) > (bc as f32) * 1.0f32 || bc == 0 {
            let grow = 2 * bc + usize::from(!Self::is_hash_power2(bc));
            let need = (((size + 1) as f32) / 1.0f32).ceil() as usize;
            self.rehash_unique(grow.max(need));
            bc = self.buckets.len();
            chash = Self::constrain_hash(hash, bc);
        }
        match self.buckets[chash] {
            None => {
                let pn = LibcxxBefore::First;
                self.nodes[idx].next = self.next_of(pn);
                self.set_next(pn, Some(idx));
                self.buckets[chash] = Some(pn);
                if let Some(nx) = self.nodes[idx].next {
                    let nb = Self::constrain_hash(self.nodes[nx].hash, bc);
                    self.buckets[nb] = Some(LibcxxBefore::Node(idx));
                }
            }
            Some(pn) => {
                self.nodes[idx].next = self.next_of(pn);
                self.set_next(pn, Some(idx));
            }
        }
        idx
    }

    /// The nodes in `begin()..end()` order.
    fn iteration_order(&self) -> Vec<usize> {
        let mut out = Vec::with_capacity(self.nodes.len());
        let mut nd = self.first;
        while let Some(i) = nd {
            out.push(i);
            nd = self.nodes[i].next;
        }
        out
    }
}

/// A class encapsulating the libnest2d Nester class and extending it with other
/// management and spatial index structures for acceleration.
/// Orient.cpp:57-605
///
/// Only the mesh-independent fields and methods are populated here; the
/// mesh-dependent fields are documented but their producers (`preprocess`,
/// `project_vertices`, `get_features`, ...) are BLOCKED — see the module-level
/// note. `mesh`/`mesh_convex_hull` are not stored as references to avoid a fake
/// borrow that would not match the C++ raw-pointer lifetimes.
pub struct AutoOrienter {
    /// Orient.cpp:61
    pub face_count_hull: i32,
    /// Orient.cpp:65
    pub normals: DMatrix<f32>,
    /// Orient.cpp:65
    pub normals_quantize: DMatrix<f32>,
    /// Orient.cpp:65
    pub normals_hull: DMatrix<f32>,
    /// Orient.cpp:65
    pub normals_hull_quantize: DMatrix<f32>,
    /// Orient.cpp:66
    pub areas: DVector<f32>,
    /// Orient.cpp:66
    pub areas_hull: DVector<f32>,
    /// whether a facet is outer apperance
    /// Orient.cpp:67
    pub is_apperance: DVector<f32>,
    /// Orient.cpp:68
    pub z_projected: DMatrix<f32>,
    /// max of projected z
    /// Orient.cpp:69
    pub z_max: DVector<f32>,
    /// Orient.cpp:69
    pub z_max_hull: DVector<f32>,
    /// median of projected z
    /// Orient.cpp:70
    pub z_median: DVector<f32>,
    /// mean of projected z
    /// Orient.cpp:71
    pub z_mean: DVector<f32>,
    /// weighted areas for cool direction
    /// Orient.cpp:72
    pub areas_cooling: DVector<f32>,
    /// Orient.cpp:73
    pub face_normals: Vec<Vec3f>,
    /// Orient.cpp:74
    pub face_normals_hull: Vec<Vec3f>,
    /// Orient.cpp:75
    pub params: OrientParams,
    /// Orient.cpp:76
    pub has_cooling_fan: bool,
    /// Vec3f == stl_normal
    /// Orient.cpp:78
    pub orientations: Vec<Vec3f>,
}

impl AutoOrienter {
    /// `Vec3f quantize_vec3f(const Vec3f n1)`
    /// Orient.cpp:112-114
    pub fn quantize_vec3f(&self, n1: Vec3f) -> Vec3f {
        // Orient.cpp:113
        Vec3f::new(
            (n1[0] * 1000.0).floor() / 1000.0,
            (n1[1] * 1000.0).floor() / 1000.0,
            (n1[2] * 1000.0).floor() / 1000.0,
        )
    }

    /// `void area_cumulation(const Eigen::MatrixXf& normals_, const Eigen::VectorXf& areas_, int num_directions = 10)`
    /// Orient.cpp:234-257
    pub fn area_cumulation(
        &mut self,
        normals_: &DMatrix<f32>,
        areas_: &DVector<f32>,
        num_directions: i32,
    ) {
        // Orient.cpp:236 — std::unordered_map<stl_normal, float, VecHash> alignments (libc++'s table, whose
        // iteration order the sort below starts from; R1045)
        let mut alignments: LibcxxUnorderedMap<f32> = LibcxxUnorderedMap::new();
        // init to 0
        // Orient.cpp:238-239 — alignments.insert(std::pair(normals_.row(i), 0));
        for i in 0..areas_.len() {
            let row = StlNormal::new(normals_[(i, 0)], normals_[(i, 1)], normals_[(i, 2)]);
            alignments.emplace_unique(row, || 0.0);
        }
        // cumulate areas
        // Orient.cpp:241-244 — alignments[normals_.row(i)] += areas_(i);
        for i in 0..areas_.len() {
            let row = StlNormal::new(normals_[(i, 0)], normals_[(i, 1)], normals_[(i, 2)]);
            let k = alignments.emplace_unique(row, || 0.0);
            alignments.nodes[k].value += areas_[i];
        }

        // typedef std::pair<stl_normal, float> PAIR;
        // Orient.cpp:246-248 — std::vector<PAIR> align_counts(alignments.begin(), alignments.end()); then libc++'s
        // std::sort (crates/libcxx-sort) by area, descending
        let mut align_counts: Vec<(StlNormal, f32)> =
            alignments.iteration_order().into_iter().map(|k| (alignments.nodes[k].key, alignments.nodes[k].value)).collect();
        libcxx_sort::libcxx_sort(&mut align_counts, |p1, p2| p1.1 > p2.1);

        // Orient.cpp:250
        let num_directions = std::cmp::min(num_directions as usize, align_counts.len());
        // Orient.cpp:251-256
        for item in align_counts.iter().take(num_directions) {
            self.orientations.push(item.0);
        }
    }

    /// This function is to make sure to return the accurate normal rather than quantized normal
    /// `void area_cumulation_accurate(std::vector<Vec3f>& normals_, const Eigen::MatrixXf& quantize_normals_, const Eigen::VectorXf& areas_, int num_directions = 10)`
    /// Orient.cpp:258-288
    pub fn area_cumulation_accurate(
        &mut self,
        normals_: &[Vec3f],
        quantize_normals_: &DMatrix<f32>,
        areas_: &DVector<f32>,
        num_directions: i32,
    ) {
        // std::unordered_map<stl_normal, std::pair<std::vector<float>, Vec3f>, VecHash> alignments_;
        // Orient.cpp:261 (libc++'s table; the vector<float> of two is an array here)
        let mut alignments_: LibcxxUnorderedMap<([f32; 2], Vec3f)> = LibcxxUnorderedMap::new();
        // Orient.cpp:262
        let n1 = Vec3f::new(0.0, 0.0, 0.0);
        // Orient.cpp:263
        let current_areas: [f32; 2] = [0.0, 0.0];
        // init to 0
        // Orient.cpp:265-267 — alignments_.insert(std::pair(quantize_normals_.row(i), std::pair(current_areas, n1)));
        for i in 0..areas_.len() {
            let qrow = StlNormal::new(quantize_normals_[(i, 0)], quantize_normals_[(i, 1)], quantize_normals_[(i, 2)]);
            alignments_.emplace_unique(qrow, || (current_areas, n1));
        }
        // cumulate areas
        // Orient.cpp:269-276
        for i in 0..areas_.len() {
            let qrow = StlNormal::new(quantize_normals_[(i, 0)], quantize_normals_[(i, 1)], quantize_normals_[(i, 2)]);
            let k = alignments_.emplace_unique(qrow, || (current_areas, n1));
            let e = &mut alignments_.nodes[k].value;
            // Orient.cpp:271
            e.0[1] += areas_[i];
            // Orient.cpp:272-275
            if areas_[i] > e.0[0] {
                e.1 = normals_[i];
                e.0[0] = areas_[i];
            }
        }

        // typedef std::pair<stl_normal, std::pair<std::vector<float>, Vec3f>> PAIR;
        // Orient.cpp:278-280 — the pairs in the table's iteration order, libc++'s std::sort by the accumulated
        // area (first[1]), descending
        let mut align_counts: Vec<([f32; 2], Vec3f)> =
            alignments_.iteration_order().into_iter().map(|k| alignments_.nodes[k].value).collect();
        libcxx_sort::libcxx_sort(&mut align_counts, |p1, p2| p1.0[1] > p2.0[1]);

        // Orient.cpp:282
        let num_directions = std::cmp::min(num_directions as usize, align_counts.len());
        // Orient.cpp:283-287
        for item in align_counts.iter().take(num_directions) {
            self.orientations.push(item.1);
        }
    }

    /// `void add_supplements()`
    /// Orient.cpp:289-298
    pub fn add_supplements(&mut self) {
        // Orient.cpp:291-296
        let vecs: Vec<Vec3f> = vec![
            Vec3f::new(0.0, 0.0, -1.0),
            Vec3f::new(0.70710678, 0.0, -0.70710678),
            Vec3f::new(0.0, 0.70710678, -0.70710678),
            Vec3f::new(-0.70710678, 0.0, -0.70710678),
            Vec3f::new(0.0, -0.70710678, -0.70710678),
            Vec3f::new(1.0, 0.0, 0.0),
            Vec3f::new(0.70710678, 0.70710678, 0.0),
            Vec3f::new(0.0, 1.0, 0.0),
            Vec3f::new(-0.70710678, 0.70710678, 0.0),
            Vec3f::new(-1.0, 0.0, 0.0),
            Vec3f::new(-0.70710678, -0.70710678, 0.0),
            Vec3f::new(0.0, -1.0, 0.0),
            Vec3f::new(0.70710678, -0.70710678, 0.0),
            Vec3f::new(0.70710678, 0.0, 0.70710678),
            Vec3f::new(0.0, 0.70710678, 0.70710678),
            Vec3f::new(-0.70710678, 0.0, 0.70710678),
            Vec3f::new(0.0, -0.70710678, 0.70710678),
            Vec3f::new(0.0, 0.0, 1.0),
        ];
        // Orient.cpp:297
        self.orientations.extend(vecs);
    }

    /// Orient.cpp 300-344 `void add_principal_axes()`: the principal axes of the surface (the eigenvectors of the
    /// area-weighted second moment of the triangles about their centroid, eigen-min's SelfAdjointEigenSolver3),
    /// each axis and its opposite snapped to the closest face normal within 1 degree, appended to the candidates.
    /// The pin reads `mesh->its`; the port takes the mesh (the AutoOrienter here has no mesh member) and reads
    /// `face_normals` as preprocess() left them. Every expression as the pin's build evaluates it: Vec3d cross
    /// through eigen-min (fused differences), the norms and the Eigen expressions of the moments unfused, the float
    /// normalization and dot through eigen-min (R1043).
    pub fn add_principal_axes(&mut self, its: &crate::normal_utils::indexed_triangle_set) {
        use crate::geometry::geometry::eigen::{vec3f_dot as dot3f, vec3f_normalized as normalized3f};
        use eigen_min::eigenvalues::self_adjoint_eigen_solver::{ComputationInfo, SelfAdjointEigenSolver3};
        use eigen_min::geometry::ortho_methods::cross3;
        let mut total_area = 0.0f64;
        let mut first_moment = [0.0f64; 3];
        let mut second_moment = [[0.0f64; 3]; 3];
        for f in &its.indices {
            let vtx = |k: usize| -> [f64; 3] {
                let v = its.vertices[f[k] as usize];
                [v.x as f64, v.y as f64, v.z as f64]
            };
            let (a, b, c) = (vtx(0), vtx(1), vtx(2));
            let ba = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let ca = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let cr = cross3(&ba, &ca);
            // Vec3d::norm: sqrt of the unfused squaredNorm
            let area = 0.5 * ((cr[0] * cr[0] + cr[1] * cr[1]) + cr[2] * cr[2]).sqrt();
            if area <= 0. {
                continue;
            }
            let s = [a[0] + b[0] + c[0], a[1] + b[1] + c[1], a[2] + b[2] + c[2]];
            total_area += area;
            let w1 = area / 3.;
            for i in 0..3 {
                first_moment[i] += w1 * s[i];
            }
            let w2 = area / 12.;
            for i in 0..3 {
                for j in 0..3 {
                    let m = ((a[i] * a[j] + b[i] * b[j]) + c[i] * c[j]) + s[i] * s[j];
                    second_moment[i][j] += w2 * m;
                }
            }
        }
        if total_area < EPSILON {
            return;
        }
        let centroid = [first_moment[0] / total_area, first_moment[1] / total_area, first_moment[2] / total_area];
        let mut covariance = [[0.0f64; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                covariance[i][j] = second_moment[i][j] / total_area - centroid[i] * centroid[j];
            }
        }
        let solver = SelfAdjointEigenSolver3::compute(&covariance);
        if solver.info != ComputationInfo::Success {
            return;
        }
        // Snap to a real face normal so that a planar cap lies exactly flat on the bed.
        let snap_cos = (1. * std::f64::consts::PI / 180.).cos() as f32;
        for k in 0..3 {
            let col = [solver.eigenvectors[0][k] as f32, solver.eigenvectors[1][k] as f32, solver.eigenvectors[2][k] as f32];
            let axis = normalized3f(&col);
            for dir in [axis, [-axis[0], -axis[1], -axis[2]]] {
                let mut best_dot = -1.0f32;
                let mut best_idx = 0usize;
                for (i, n) in self.face_normals.iter().enumerate() {
                    let d = dot3f(&[n.x, n.y, n.z], &dir);
                    if d > best_dot {
                        best_dot = d;
                        best_idx = i;
                    }
                }
                let candidate = if best_dot > snap_cos { self.face_normals[best_idx] } else { Vec3f::new(dir[0], dir[1], dir[2]) };
                self.orientations.push(candidate);
            }
        }
    }

    /// Orient.cpp 373-403 `void project_vertices(Vec3f orientation)`: each face's three vertices projected on the
    /// orientation (Vec3f dot, eigen-min `dot3f`: the third product fused), their MAX3 / MEDIAN3 / mean, and the hull
    /// faces' MAX3. The pin reads `mesh->its` and `mesh_convex_hull.its`; the port takes both meshes (its
    /// AutoOrienter has no mesh members) (R1043).
    pub fn project_vertices(
        &mut self,
        orientation: Vec3f,
        its: &crate::normal_utils::indexed_triangle_set,
        hull: &crate::normal_utils::indexed_triangle_set,
    ) {
        use crate::geometry::geometry::eigen::vec3f_dot as dot3f;
        let o = [orientation.x, orientation.y, orientation.z];
        let proj = |its: &crate::normal_utils::indexed_triangle_set, i: usize, k: usize| -> f32 {
            let v = its.vertices[its.indices[i][k] as usize];
            dot3f(&[v.x, v.y, v.z], &o)
        };
        let face_count = its.indices.len();
        self.z_projected = DMatrix::zeros(face_count, 3);
        self.z_max = DVector::zeros(face_count);
        self.z_median = DVector::zeros(face_count);
        self.z_mean = DVector::zeros(face_count);
        for i in 0..face_count {
            let (z0, z1, z2) = (proj(its, i, 0), proj(its, i, 1), proj(its, i, 2));
            self.z_projected[(i, 0)] = z0;
            self.z_projected[(i, 1)] = z1;
            self.z_projected[(i, 2)] = z2;
            self.z_max[i] = max3(z0, z1, z2);
            self.z_median[i] = median3(z0, z1, z2);
            self.z_mean[i] = (z0 + z1 + z2) / 3.0;
        }
        self.z_max_hull = DVector::zeros(hull.indices.len());
        for i in 0..hull.indices.len() {
            let (z0, z1, z2) = (proj(hull, i, 0), proj(hull, i, 1), proj(hull, i, 2));
            self.z_max_hull[i] = max3(z0, z1, z2);
        }
    }

    /// Orient.cpp 428-517 `CostItems get_features(Vec3f orientation, bool min_volume)` (previously calc_overhang),
    /// after `project_vertices(orientation)`. The pin reads `mesh->bounding_box().area()`, `.radius()` and the
    /// volume (`stats().volume`, else `its_volume`); the port takes those three from the caller (its AutoOrienter has
    /// no mesh member). Eigen's evaluation (R1043): the sums eigen-min `redux_sum` (two 4-lane accumulators), except the
    /// overhang's, whose select has no packet access (a scalar left-to-right sum); each coefficient's products unfused
    /// (functor level); the face normal
    /// projections are the dot of a strided row (Eigen 5's scalar inner-product loop, fma(n2, o2, fma(n1, o1, n0 * o0))); the thresholds
    /// `total_min_z + FIRST_LAY_H - EPSILON` are computed in double and converted to the array's float.
    pub fn get_features(&self, orientation: Vec3f, min_volume: bool, bbox_area: f64, bbox_radius: f64, volume: f32) -> CostItems {
        use eigen_min::core::redux::redux_sum;
        let p = &self.params;
        let n = self.normals.nrows();
        let mut costs = CostItems::default();
        costs.area_total = bbox_area as f32;
        costs.radius = bbox_radius as f32;
        costs.volume = volume;

        // Orient.cpp 439: `float total_min_z = z_projected.minCoeff();` is Redux.h's linear vectorized redux over the
        // matrix's storage (column major): FMIN lanes in the packets, `numext::mini` in the tail (eigen-min's
        // `VectorXf::min_coeff` over the same linear storage), so the sign of a zero minimum is Eigen's. An empty
        // matrix is an assertion in Eigen (undefined with NDEBUG): +inf here in both arms.
        // ORIENT_MIN_COEFF_PACKET_REDUX=0: the fold from +inf (before R1055; `+0` before `-0` keeps `+0`).
        let mut total_min_z = f32::INFINITY;
        if crate::faithful_gate("ORIENT_MIN_COEFF_PACKET_REDUX") && !self.z_projected.is_empty() {
            total_min_z = eigen_min::core::matrix::VectorXf::from_vec(self.z_projected.as_slice().to_vec()).min_coeff();
        } else {
            for v in self.z_projected.iter() {
                if *v < total_min_z {
                    total_min_z = *v;
                }
            }
        }
        let eps = crate::libslic3r::EPSILON;
        let thr = ((total_min_z + p.first_lay_h) as f64 - eps) as f32;
        let thr_2nd = ((total_min_z + p.first_lay_h / 2.0) as f64 - eps) as f32;
        let bottom_condition = |i: usize| self.z_max[i] < thr;
        let bottom_condition_hull = |i: usize| self.z_max_hull[i] < thr;
        let bottom_condition_2nd = |i: usize| self.z_max[i] < thr_2nd;
        // `DenseBase::sum`: a `select` on a comparison of arrays is vectorized (eigen-min `redux_sum`, two 4-lane
        // accumulators); the overhang's select, whose condition is a product of two boolean arrays, has no packet
        // access, so Redux.h's DefaultTraversal adds one coefficient at a time (measured: each order the other way
        // differs).
        let seq_sum_n = |len: usize, f: &dyn Fn(usize) -> f32| -> f32 {
            if len == 0 {
                return 0.0;
            }
            let mut r = f(0);
            for i in 1..len {
                r += f(i);
            }
            r
        };
        // OrcaSlicer (Orient.cpp 412-434, 464) and Snapmaker Orca (385-407, 437): the conditions are arrays of booleans
        // already, which `Select` cannot take in packets, and `overhang_areas` is a plain array, which has them.
        let evaluated = crate::engine::engine().orient_rules().areas_evaluated && crate::faithful_gate("ORIENT_SUMS_OF_EVALUATED_AREAS");
        let select_sum = |len: usize, f: &dyn Fn(usize) -> f32| if evaluated { seq_sum_n(len, f) } else { redux_sum(len, f) };
        let s1 = select_sum(n, &|i| if bottom_condition(i) { self.areas[i] } else { 0.0 });
        let s2 = select_sum(n, &|i| if bottom_condition_2nd(i) { self.areas[i] } else { 0.0 });
        costs.bottom = (s1 as f64 * 0.5 + s2 as f64) as f32;

        // filter overhang
        let normal_projection: Vec<f32> = (0..n)
            .map(|i| {
                if crate::engine::eigen_3_3() && crate::faithful_gate("ORIENT_AREA_BY_EIGEN") {
                    // Redux.h 176-190 of 3.3.7: the products summed one after the other, nothing fused.
                    return (self.normals[(i, 0)] * orientation.x + self.normals[(i, 1)] * orientation.y) + self.normals[(i, 2)] * orientation.z;
                }
                // InnerProduct.h 112-126, the scalar loop (a strided row): `a0 * b0`, then `pmadd(a_k, b_k, result)`,
                // a fused multiply-add per step.
                self.normals[(i, 2)].mul_add(orientation.z, self.normals[(i, 1)].mul_add(orientation.y, self.normals[(i, 0)] * orientation.x))
            })
            .collect();
        let areas_appearance = |i: usize| self.areas[i] * (self.is_apperance[i] * p.apperance_face_supp + 1.0);
        let overhang_area = |i: usize| -> f32 {
            if (normal_projection[i] < p.ascent) && !bottom_condition_2nd(i) {
                areas_appearance(i)
            } else {
                0.0
            }
        };
        // inner = (normal_projection - ASCENT).cwiseMin(0).cwiseAbs()
        let inner = |i: usize| -> f32 {
            let d = normal_projection[i] - p.ascent;
            (if 0.0 < d { 0.0 } else { d }).abs()
        };
        if min_volume {
            let volume = |i: usize| ((self.z_mean[i] - total_min_z) * overhang_area(i)) * inner(i);
            costs.overhang = if evaluated { redux_sum(n, volume) } else { seq_sum_n(n, &volume) };
        } else {
            let area = |i: usize| overhang_area(i).abs();
            costs.overhang = if crate::engine::engine().orient_rules().areas_evaluated { redux_sum(n, area) } else { seq_sum_n(n, &area) };
        }
        // contour perimeter: the simple way
        costs.contour = 4.0 * costs.bottom.sqrt();
        // bottom of convex hull
        costs.bottom_hull = select_sum(self.z_max_hull.len(), &|i| if bottom_condition_hull(i) { self.areas_hull[i] } else { 0.0 });
        // low angle faces
        let laf_limit = total_min_z + p.first_lay_h;
        costs.area_laf = redux_sum(n, |i| {
            let a = normal_projection[i].abs();
            if a < p.laf_max && a > p.laf_min && self.z_max[i] > laf_limit {
                self.areas[i]
            } else {
                0.0
            }
        });
        if self.has_cooling_fan {
            let (angle_thres_high, angle_thres_low) = (-0.6427f32, -0.97f32);
            costs.areas_cooling = DVector::from_iterator(
                n,
                (0..n).map(|i| {
                    let np = normal_projection[i];
                    let a = if np < angle_thres_high && np > angle_thres_low && !bottom_condition_2nd(i) { self.areas[i] } else { 0.0 };
                    a * (1.0 - np)
                }),
            );
        }
        costs
    }

    /// Orient.cpp 607-645 `Vec3d find_cooling_direction(Vec3d euler_angles, const Eigen::VectorXf &areas_in,
    /// TriangleMesh &mesh)`: the mesh copy rotated by the Euler angles and moved to its XY centre on the bed, the
    /// overhang faces' normals projected on XY (unit, scaled by the area), their sum normalized; snapped to -X when
    /// close. `num_faces` is the member `areas`' size, as in the pin (R1044).
    pub fn find_cooling_direction(&self, euler_angles: crate::geometry::geometry::Vec3d, areas_in: &DVector<f32>, mesh: &crate::model::ModelMesh) -> crate::geometry::geometry::Vec3d {
        use crate::geometry::geometry::eigen::vec3f_normalized as normalized3f;
        let num_faces = self.areas.len();
        let area_thres = 0.0f32;
        let left_direction = [-1.0f32, 0.0, 0.0];
        let mut best_direction = [0.0f32; 3];
        let mesh_copy = cooling_mesh_copy(euler_angles, mesh);
        // 2. accumulate the weighted overhang faces normal projected to the XY plane
        let mut total_overhang_area = 0.0f32;
        let mut scatter_overhang: Vec<[f32; 3]> = Vec::new();
        let face_normals_copy = crate::triangle_mesh::its_face_normals(&mesh_copy.its);
        for i in 0..num_faces {
            if areas_in[i] > area_thres {
                let mut normal_xy = [face_normals_copy[i][0], face_normals_copy[i][1], 0.0f32];
                // `normal_xy.cwiseAbs2().sum()`: (x*x + y*y) + z*z; `normalize()`: divided by the sqrt of it when > 0
                let n2 = (normal_xy[0] * normal_xy[0] + normal_xy[1] * normal_xy[1]) + normal_xy[2] * normal_xy[2];
                // `< 0.001`: the float sum compared with a double literal
                if (n2 as f64) < 0.001 {
                    normal_xy = [0.0; 3];
                } else if n2 > 0.0 {
                    let n = n2.sqrt();
                    normal_xy = [normal_xy[0] / n, normal_xy[1] / n, normal_xy[2] / n];
                }
                scatter_overhang.push([normal_xy[0] * areas_in[i], normal_xy[1] * areas_in[i], 0.0]);
                total_overhang_area += areas_in[i];
            }
        }
        // std::accumulate from init_vec = 0, left to right
        let accumulate = |v: &[[f32; 3]]| -> [f32; 3] {
            let mut acc = [0.0f32; 3];
            for x in v {
                acc = [acc[0] + x[0], acc[1] + x[1], acc[2] + x[2]];
            }
            acc
        };
        if total_overhang_area > area_thres {
            best_direction = normalized3f(&accumulate(&scatter_overhang));
        }
        let d = [best_direction[0] - left_direction[0], best_direction[1] - left_direction[1], best_direction[2] - left_direction[2]];
        if (((d[0] * d[0] + d[1] * d[1]) + d[2] * d[2]) as f64) < 0.01 {
            best_direction = left_direction;
        }
        crate::geometry::geometry::Vec3d::new(best_direction[0] as f64, best_direction[1] as f64, best_direction[2] as f64)
    }

    /// Orient.cpp 540-605 `Vec3d find_cooling_direction2(Vec3d euler_angles, const Eigen::VectorXf& areas_in,
    /// TriangleMesh& mesh)`: of 180 sampled XY directions the one with the largest area-weighted projection of the
    /// overhang normals, or the machine's cooling direction when that is within 1 of the best. The pin reads
    /// `orient_mesh->cooling_direction`; the port takes it (`machine_cool_dir`). `num_faces` is the member `areas`'
    /// size (R1044).
    pub fn find_cooling_direction2(
        &self,
        euler_angles: crate::geometry::geometry::Vec3d,
        areas_in: &DVector<f32>,
        mesh: &crate::model::ModelMesh,
        machine_cool_dir: crate::geometry::geometry::Vec3d,
    ) -> crate::geometry::geometry::Vec3d {
        let machine = [machine_cool_dir.x as f32, machine_cool_dir.y as f32, machine_cool_dir.z as f32];
        let num_faces = self.areas.len();
        let mesh_copy = cooling_mesh_copy(euler_angles, mesh);
        let face_normals_copy = crate::triangle_mesh::its_face_normals(&mesh_copy.its);
        let best = best_cooling_direction(&face_normals_copy, num_faces, |i| areas_in[i], machine);
        let best = match best {
            Some(b) => b,
            None => machine,
        };
        crate::geometry::geometry::Vec3d::new(best[0] as f64, best[1] as f64, best[2] as f64)
    }

    /// remove duplicate orientations
    ///
    /// `tol` tolerance. default 0.01 =sin(0.57\degree)
    /// `void remove_duplicates(double tol=0.0000001)`
    /// Orient.cpp:300-322
    pub fn remove_duplicates(&mut self, tol: f64) {
        // Orient.cpp:306 — for (auto it = orientations.begin()+1; it < orientations.end();)
        let mut it = 1usize;
        while it < self.orientations.len() {
            // Orient.cpp:308
            let mut duplicate = false;
            // Orient.cpp:309-315
            for it_ok in 0..it {
                if is_approx_vec3f(&self.orientations[it_ok], &self.orientations[it], tol) {
                    duplicate = true;
                    break;
                }
            }
            // Orient.cpp:316
            let all_zero = Vec3f::new(0.0, 0.0, 0.0);
            // Orient.cpp:317-320
            if duplicate || is_approx_vec3f(&self.orientations[it], &all_zero, tol) {
                self.orientations.remove(it);
            } else {
                it += 1;
            }
        }
    }

    /// `static Eigen::VectorXi argsort(const Eigen::VectorXf& vec, std::string order="ascend")`
    /// Orient.cpp:356-377
    pub fn argsort(vec: &DVector<f32>, order: &str) -> Vec<i32> {
        // Eigen::VectorXi ind = Eigen::VectorXi::LinSpaced(vec.size(), 0, vec.size() - 1);
        // Orient.cpp:358
        let mut ind: Vec<i32> = (0..vec.len() as i32).collect();
        // Orient.cpp:360-370: `std::sort(ind.data(), ind.data() + ind.size(), rule)`, libc++'s introsort
        // (crates/libcxx-sort), so equal values keep libc++'s order (R1042; Rust's sort_unstable_by placed ties
        // elsewhere). Nothing on a slicing path calls this.
        if order == "ascend" {
            // Orient.cpp:361-363 — rule = [vec](i,j){ return vec(i) < vec(j); };
            libcxx_sort::libcxx_sort(&mut ind, |&i, &j| vec[i as usize] < vec[j as usize]);
        } else {
            // Orient.cpp:366-368 — rule = [vec](i,j){ return vec(i) > vec(j); };
            libcxx_sort::libcxx_sort(&mut ind, |&i, &j| vec[i as usize] > vec[j as usize]);
        }
        // Orient.cpp:371
        ind
    }

    /// `float target_function(CostItems& costs, bool min_volume)`
    /// Orient.cpp:470-489
    pub fn target_function(&self, costs: &mut CostItems, min_volume: bool) -> f32 {
        // R1042: Orient.cpp 527 / 531 as clang contracts them (-ffp-contract=on): every `x + p * q` of the sums is
        // fma(p, q, x), and in the min_volume arm `TAR_A * (overhang + TAR_B) + RELATIVE_F * num / den` is
        // fma(TAR_A, overhang + TAR_B, RELATIVE_F * num / den). Nothing on a slicing path calls the orienter.
        let p = &self.params;
        let mut cost: f32;
        let bottom = costs.bottom;
        let bottom_hull = costs.bottom_hull;
        let low_angle = p.use_low_angle_face as i32 as f32;
        if min_volume {
            let overhang = costs.overhang / 25.0;
            let num = (p.tar_laf * costs.area_laf).mul_add(low_angle, overhang.mul_add(p.tar_c, p.tar_d));
            let den = p.tar_proj_area.mul_add(
                costs.area_projected,
                p.tar_e.mul_add(
                    overhang,
                    p.bottom_hull_f.mul_add(bottom_hull, p.bottom_f.mul_add(bottom, p.contour_f.mul_add(costs.contour, p.tar_d))),
                ),
            );
            cost = p.tar_a.mul_add(overhang + p.tar_b, p.relative_f * num / den);
        } else {
            let num = (p.tar_laf * costs.area_laf).mul_add(low_angle, costs.overhang.mul_add(p.tar_c, p.tar_d));
            let den = p.tar_proj_area.mul_add(
                costs.area_projected,
                p.bottom_hull_f.mul_add(bottom_hull, p.bottom_f.mul_add(bottom, p.contour_f.mul_add(costs.contour, p.tar_d))),
            );
            cost = p.relative_f * num / den;
        }
        cost += ((costs.bottom < self.params.bottom_min) as i32 as f32) * 100.0;

        // Orient.cpp:486 — costs.unprintability = costs.unprintability = cost;
        costs.unprintability = cost;
        costs.unprintability = cost;

        // Orient.cpp:488
        cost
    }

    // -----------------------------------------------------------------
    // BLOCKED methods — preserved as documentation, not implemented.
    // -----------------------------------------------------------------
    //
    // The following members of `AutoOrienter` require mesh API that is not
    // present in the Rust crate (see module-level note). They are reproduced
    // here verbatim from the C++ source so a future porter can finish them
    // once `TriangleMesh::its` (facet_area/get_vertex/get_property),
    // `TriangleMesh::convex_hull_3d`, `its_volume`, `its_face_normals`,
    // `BoundingBoxf3::area()/radius()`, the mesh `rotate_*`/`center`/`translate`
    // helpers, and `Geometry::rotation_from_two_vectors`/`extract_euler_angles`
    // are ported.
    //
    // Orient.cpp:82-104 — AutoOrienter(orient_mesh, params, progressind, stopcond)
    //                     and AutoOrienter(mesh) constructors (call preprocess()).
    // Orient.cpp:116-184 — Vec3d process()
    // Orient.cpp:186-232 — void preprocess()  (facet_area, get_property,
    //                     convex_hull_3d, its_face_normals)
    // Orient.cpp:324-354 — void project_vertices(Vec3f orientation)  (get_vertex)
    // Orient.cpp:380-468 — CostItems get_features(orientation, min_volume)
    //                     (bounding_box().area()/radius(), stats().volume,
    //                      its_volume)
    // Orient.cpp:491-557 — Vec3d find_cooling_direction2(...)  (TriangleMesh(its),
    //                     rotate_x/y/z, center, translate, its_face_normals)
    // Orient.cpp:559-604 — Vec3d find_cooling_direction(...)  (same as above)
}

impl AutoOrienter {
    /// Orient.cpp 186-232 `void preprocess()`: the faces' normals (`its_face_normals`), quantized normals and areas
    /// (`its.facet_area`), whether each face is an exterior-appearance face, and the same for the convex hull
    /// `mesh->convex_hull_3d()` (TriangleMesh.cpp 560-566: `TriangleMesh(its_convex_hull(this->its))`, whose
    /// constructor keeps the set as it is, :89-98), on qhull 2020.2 "Qt" (crates/qhull-min, R1050). The pin reads
    /// `its.get_property(i).type`; the port takes the appearance flags from the caller (one per face, or empty for a
    /// mesh without face properties, where `get_property` gives the default type). Returns the hull
    /// (`mesh_convex_hull.its`), which `process()` reads.
    pub fn preprocess(&mut self, its: &crate::normal_utils::indexed_triangle_set, exterior_appearance: &[bool]) -> crate::normal_utils::indexed_triangle_set {
        let hull = crate::triangle_mesh::its_convex_hull(&its.vertices); // mesh->convex_hull_3d().its
        self.preprocess_with_hull(its, exterior_appearance, &hull);
        hull
    }

    /// The body of [`AutoOrienter::preprocess`] on a hull the caller computed (R1045's signature).
    pub fn preprocess_with_hull(
        &mut self,
        its: &crate::normal_utils::indexed_triangle_set,
        exterior_appearance: &[bool],
        hull: &crate::normal_utils::indexed_triangle_set,
    ) {
        use crate::triangle_set_sampling::{eigen_cross3f, eigen_normalized3f};
        // TriangleMesh.hpp 338-341 its_face_normal: face_normal(vertex).normalized(), face_normal being
        // (v1 - v0).cross(v2 - v1).normalized()
        let face_normal = |its: &crate::normal_utils::indexed_triangle_set, f: usize| -> Vec3f {
            let ix = its.indices[f];
            let (v0, v1, v2) = (its.vertices[ix[0] as usize], its.vertices[ix[1] as usize], its.vertices[ix[2] as usize]);
            eigen_normalized3f(&eigen_normalized3f(&eigen_cross3f(&(v1 - v0), &(v2 - v1))))
        };
        // stl.h 251-253 facet_area: std::abs((v0 - v1).cross(v0 - v2).norm()) / 2
        let facet_area = |its: &crate::normal_utils::indexed_triangle_set, f: usize| -> f32 {
            let ix = its.indices[f];
            let (v0, v1, v2) = (its.vertices[ix[0] as usize], its.vertices[ix[1] as usize], its.vertices[ix[2] as usize]);
            let c = eigen_cross3f(&(v0 - v1), &(v0 - v2));
            // ORIENT_AREA_BY_EIGEN (on unless =0): =0 sums the squares as Eigen 5 does for Eigen 3.3 too. Equal areas
            // decide the order of the orientations.
            let squared = if crate::faithful_gate("ORIENT_AREA_BY_EIGEN") {
                crate::triangle_set_sampling::eigen_squared_norm3f(&c)
            } else {
                eigen_min::core::dot::squared_norm3f(&[c.x, c.y, c.z])
            };
            squared.sqrt().abs() / 2.0
        };
        // Orient.cpp:192-205
        let face_count = its.indices.len();
        self.face_normals = (0..face_count).map(|f| face_normal(its, f)).collect();
        self.areas = DVector::zeros(face_count);
        self.is_apperance = DVector::zeros(face_count);
        self.normals = DMatrix::zeros(face_count, 3);
        self.normals_quantize = DMatrix::zeros(face_count, 3);
        for i in 0..face_count {
            let area = facet_area(its, i);
            let q = self.quantize_vec3f(self.face_normals[i]);
            for c in 0..3 {
                self.normals[(i, c)] = self.face_normals[i][c];
                self.normals_quantize[(i, c)] = q[c];
            }
            self.areas[i] = area;
            self.is_apperance[i] = if exterior_appearance.get(i).copied().unwrap_or(false) { 1.0 } else { 0.0 };
        }
        // Orient.cpp:211-230 — get convex hull statistics
        let face_count = hull.indices.len();
        self.face_count_hull = face_count as i32;
        self.face_normals_hull = (0..face_count).map(|f| face_normal(hull, f)).collect();
        self.areas_hull = DVector::zeros(face_count);
        self.normals_hull = DMatrix::zeros(face_count, 3);
        self.normals_hull_quantize = DMatrix::zeros(face_count, 3);
        for i in 0..face_count {
            let area = facet_area(hull, i);
            // We cannot use quantized vector here, the accumulated error will result in bad orientations.
            let q = self.quantize_vec3f(self.face_normals_hull[i]);
            for c in 0..3 {
                self.normals_hull[(i, c)] = self.face_normals_hull[i][c];
                self.normals_hull_quantize[(i, c)] = q[c];
            }
            self.areas_hull[i] = area;
        }
    }
}

impl AutoOrienter {
    /// Orient.cpp 116-187 `Vec3d process()`, after `preprocess()`. The pin reads `mesh->its`, `mesh_convex_hull.its`
    /// and the mesh's bounding box and volume; the port takes them from the caller (its AutoOrienter has no mesh
    /// members, as for `project_vertices` and `get_features`). `results` is libc++'s
    /// `std::unordered_map<Vec3f, CostItems, VecHash>` ([`LibcxxUnorderedMap`]) and the sort libc++'s `std::sort`
    /// (crates/libcxx-sort), so equal unprintabilities keep the pin's order (R1045). Nothing on a slicing path calls
    /// the orienter.
    pub fn process(
        &mut self,
        its: &crate::normal_utils::indexed_triangle_set,
        hull: &crate::normal_utils::indexed_triangle_set,
        bbox_area: f64,
        bbox_radius: f64,
        volume: f32,
    ) -> crate::geometry::geometry::Vec3d {
        // Orient.cpp:118 — orientations = { { 0,0,-1 } }; // original orientation
        self.orientations = vec![Vec3f::new(0.0, 0.0, -1.0)];
        // Orient.cpp:120-122
        let face_normals = self.face_normals.clone();
        let normals_quantize = self.normals_quantize.clone();
        let areas = self.areas.clone();
        self.area_cumulation_accurate(&face_normals, &normals_quantize, &areas, 10);
        let face_normals_hull = self.face_normals_hull.clone();
        let normals_hull_quantize = self.normals_hull_quantize.clone();
        let areas_hull = self.areas_hull.clone();
        self.area_cumulation_accurate(&face_normals_hull, &normals_hull_quantize, &areas_hull, 14);
        // Orient.cpp:124
        let rules = crate::engine::engine().orient_rules();
        if rules.principal_axes {
            self.add_principal_axes(its);
        }
        // Orient.cpp:126
        self.add_supplements();
        // Orient.cpp:128-129 — if(progressind) progressind(20); (no indicator here)
        // Orient.cpp:131 — remove_duplicates(); (the default tolerance)
        self.remove_duplicates(0.0000001);
        // Orient.cpp:136 — std::unordered_map<Vec3f, CostItems, VecHash> results;
        let mut results: LibcxxUnorderedMap<Option<CostItems>> = LibcxxUnorderedMap::new();
        log_line(CostItems::field_names);
        // Orient.cpp:138-149
        for i in 0..self.orientations.len() {
            let orientation = -self.orientations[i];
            self.project_vertices(orientation, its, hull);
            let mut cost_items = self.get_features(orientation, self.params.min_volume, bbox_area, bbox_radius, volume);
            let unprintability = self.target_function(&mut cost_items, self.params.min_volume);
            if crate::probe_enabled("ORIENT_PROCESS_PROBE") {
                let h = f32::to_bits;
                eprintln!(
                    "ORI {i} {:08x} {:08x} {:08x} ov {:08x} bo {:08x} hu {:08x} co {:08x} laf {:08x} un {:08x}",
                    h(orientation.x),
                    h(orientation.y),
                    h(orientation.z),
                    h(cost_items.overhang),
                    h(cost_items.bottom),
                    h(cost_items.bottom_hull),
                    h(cost_items.contour),
                    h(cost_items.area_laf),
                    h(unprintability)
                );
            }
            log_line(|| format!("orientation:{}, cost:{}", row_text(&orientation, 4), cost_items.field_values()));
            // results[orientation] = cost_items;
            let k = results.emplace_unique(orientation, || None);
            results.nodes[k].value = Some(cost_items);
        }
        // Orient.cpp:153-155 — std::vector<PAIR> results_vector(results.begin(), results.end()); sorted by
        // unprintability, ascending (libc++'s std::sort over the pairs; sorted here as node indices with the same
        // comparator, which moves the same positions)
        let mut results_vector: Vec<usize> = results.iteration_order();
        let unprint = |k: &usize| results.nodes[*k].value.as_ref().expect("cost").unprintability;
        libcxx_sort::libcxx_sort(&mut results_vector, |p1, p2| unprint(p1) < unprint(p2));
        // Orient.cpp:161-164
        let n1 = Vec3f::new(0.0, 0.0, 1.0);
        let first = &results.nodes[results_vector[0]];
        let mut best_orientation = first.key;
        let first_cost = first.value.as_ref().expect("cost");
        self.areas_cooling = first_cost.areas_cooling.clone();
        // Orient.cpp:166-178 — `abs` of a float is the float overload; `x.dot(n1)` a Vec3f dot (the third product
        // fused); EPSILON a double, so the comparisons are in double.
        use crate::geometry::geometry::eigen::vec3f_dot as dot3f;
        let dot_n1 = |v: &Vec3f| dot3f(&[v.x, v.y, v.z], &[n1.x, n1.y, n1.z]);
        let first_unprint = first_cost.unprintability;
        let first_key = first.key;
        let mut i = 1usize;
        while i < results_vector.len().wrapping_sub(1) {
            let node = &results.nodes[results_vector[i]];
            let unprint_i = node.value.as_ref().expect("cost").unprintability;
            if (((unprint_i - first_unprint).abs()) as f64) < EPSILON && (((dot_n1(&first_key) - 1.0).abs()) as f64) > EPSILON {
                if (((dot_n1(&node.key) - 1.0).abs()) as f64) < EPSILON * EPSILON {
                    best_orientation = n1;
                    if rules.cooling_of_the_chosen {
                        self.areas_cooling = node.value.as_ref().expect("cost").areas_cooling.clone();
                    }
                    break;
                }
            } else {
                break;
            }
            i += 1;
        }
        log_line(|| format!("best:{}, costs:{}", row_text(&best_orientation, 6), first_cost.field_values()));
        // Orient.cpp:182 — return best_orientation.cast<double>();
        crate::geometry::geometry::Vec3d::new(best_orientation.x as f64, best_orientation.y as f64, best_orientation.z as f64)
    }
}

/// `bool isApprox(const Vec3f&, tol)` equivalent for `Vec3f` orientations.
/// Eigen's `isApprox` uses `(a-b).squaredNorm() <= tol*tol * min(a.sn, b.sn)`.
/// Used by `remove_duplicates`. Orient.cpp:311,317
#[inline]
fn is_approx_vec3f(a: &Vec3f, b: &Vec3f, tol: f64) -> bool {
    let tol = tol as f32;
    let diff_sn = (a - b).norm_squared();
    let min_sn = a.norm_squared().min(b.norm_squared());
    diff_sn <= tol * tol * min_sn
}

// =====================================================================
// Free functions — BLOCKED on mesh / Model / Geometry / TBB dependencies.
// =====================================================================
//
// Orient.cpp:607-647 — void _orient(OrientMeshs&, params, progressfn, stopfn)
//   Constructs `AutoOrienter` (=> preprocess), calls process(), and uses
//   `Geometry::rotation_from_two_vectors` / `extract_euler_angles` /
//   `find_cooling_direction2`, plus `tbb::parallel_for`. BLOCKED.
//
// Orient.cpp:649-659 — void orient(OrientMeshs&, const OrientMeshs&, OrientParams&)
//   Thin wrapper over `_orient`. BLOCKED (depends on `_orient`).
//
// Orient.cpp:661-679 — void orient(ModelObject* obj)
//   Uses `obj->mesh()`, `obj->config.has/opt_int`, `obj->rotate`,
//   `obj->ensure_on_bed`, and `memcpy(&orienter.params, &params_area, ...)`.
//   The Rust `model.rs` is a simplified subset without these. BLOCKED.
//
// Orient.cpp:681-691 — void orient(ModelInstance* instance)
//   Uses `instance->get_object()->mesh()` and `instance->rotate(Matrix3d)`.
//   No `ModelInstance` type in Rust `model.rs`. BLOCKED.
//
// Orient.cpp:693-785 — void orient_for_cooling(TriangleMesh&, const FanDirection&)
//   Uses `mesh.facets_count()`, `its_face_normals(mesh.its)`,
//   `mesh.its.facet_area(i)`, `mesh.rotate(angle, axis)`, and
//   `Geometry::rotation_from_two_vectors`. BLOCKED.

// `#define MAX3(a,b,c) std::max(std::max(a,b),c)`   Orient.cpp:17
// `#define MEDIAN3(a,b,c) std::max(std::min(a,b), std::min(std::max(a,b),c))`  Orient.cpp:20
// `#define SQ(x) ((x)*(x))`   Orient.cpp:22
// These macros are only used inside the BLOCKED `project_vertices`/`get_features`
// methods; they will be ported alongside those methods.
/// `std::max(a, b)` == `(a < b) ? b : a`. Differs from `f32::max` on NaN/-0.0,
/// so mirror libstdc++ exactly to stay faithful to the macros.
#[allow(unused)]
#[inline]
fn std_max(a: f32, b: f32) -> f32 {
    if a < b {
        b
    } else {
        a
    }
}

/// `std::min(a, b)` == `(b < a) ? b : a`.
#[allow(unused)]
#[inline]
fn std_min(a: f32, b: f32) -> f32 {
    if b < a {
        b
    } else {
        a
    }
}

#[allow(unused)]
#[inline]
fn max3(a: f32, b: f32, c: f32) -> f32 {
    // Orient.cpp:17 — #define MAX3(a,b,c) std::max(std::max(a,b),c)
    std_max(std_max(a, b), c)
}

#[allow(unused)]
#[inline]
fn median3(a: f32, b: f32, c: f32) -> f32 {
    // Orient.cpp:20 — #define MEDIAN3(a,b,c) std::max(std::min(a,b), std::min(std::max(a,b),c))
    std_max(std_min(a, b), std_min(std_max(a, b), c))
}

#[allow(unused)]
#[inline]
fn sq(x: f32) -> f32 {
    // Orient.cpp:22
    x * x
}

/// Suppress dead-code warnings for the genuinely-unused-until-unblocked
/// constants imported for the future port.
#[allow(unused)]
const _UNUSED_GUARD: (f64, f64) = (PI, EPSILON);

/// Orient.cpp 549-556 / 617-624: the mesh copy of the cooling-direction functions: `TriangleMesh(mesh.its)` rotated
/// about X, Y, Z by the Euler angles (each as a float, TriangleMesh::rotate converting to degrees for admesh), then
/// translated by `(-center.x, -center.y, -bbox.min.z)` (floats).
fn cooling_mesh_copy(euler_angles: crate::geometry::geometry::Vec3d, mesh: &crate::model::ModelMesh) -> crate::model::ModelMesh {
    let mut mesh_copy = crate::model::ModelMesh::from_its(mesh.its.clone());
    mesh_copy.rotate_x(euler_angles.x as f32);
    mesh_copy.rotate_y(euler_angles.y as f32);
    mesh_copy.rotate_z(euler_angles.z as f32);
    let bounding_box = mesh_copy.bounding_box();
    let translate_z = bounding_box.min.z as f32;
    let mesh_center = mesh_copy.center();
    mesh_copy.translate(&Vec3f::new(-mesh_center.x as f32, -mesh_center.y as f32, -translate_z));
    mesh_copy
}

/// Orient.cpp 559-604 / 780-818, shared by find_cooling_direction2 and orient_for_cooling: the 180 sampled XY
/// directions (`float(i * (360.0 / 180))` degrees, `float(deg * (PI / 180.0))` radians, cosf / sinf), for each the
/// sum of `weight(i) * projection` over the faces with a positive weight and projection (the product fused into the
/// sum, `tmp += a * b`), the first maximum, and the sum along the machine's direction (dot > 0.999). None when the
/// best is within 1 of the machine's (the pin then keeps the machine's direction, or does not rotate).
fn best_cooling_direction(face_normals: &[Vec3f], num_faces: usize, weight: impl Fn(usize) -> f32, machine: [f32; 3]) -> Option<[f32; 3]> {
    use crate::geometry::geometry::eigen::vec3f_dot as dot3f;
    let sample_nums = 180usize;
    let mut best_direction = [0.0f32; 3];
    let mut overhang_projected_max = 0.0f32;
    let mut overhang_projected_origin = 0.0f32;
    for i in 0..sample_nums {
        let angle_deg = (i as f64 * (360.0 / sample_nums as f64)) as f32;
        let angle_rad = (angle_deg as f64 * (std::f64::consts::PI / 180.0)) as f32;
        let cool_dir = [angle_rad.cos(), angle_rad.sin(), 0.0f32];
        let mut tmp = 0.0f32;
        for f in 0..num_faces {
            let n = face_normals[f];
            let projection = dot3f(&[n.x, n.y, n.z], &cool_dir);
            let w = weight(f);
            if w > 0.0 && projection > 0.0 {
                tmp = w.mul_add(projection, tmp);
            }
        }
        if tmp > overhang_projected_max {
            overhang_projected_max = tmp;
            best_direction = cool_dir;
        }
        if (dot3f(&cool_dir, &machine) as f64) > 0.999 {
            overhang_projected_origin = tmp;
        }
    }
    if (overhang_projected_origin - overhang_projected_max).abs() < 1.0 {
        None
    } else {
        Some(best_direction)
    }
}

/// Orient.cpp 742-835 `void orient_for_cooling(TriangleMesh& mesh, const FanDirection& fan_dir)`: the overhang
/// faces (normal z in (-0.97, -0.6427)) weighted by `facet_area * (1 - nz)`, the best of the 180 sampled cooling
/// directions, and the mesh rotated about Z (rotation_from_two_vectors from the best to the machine's direction)
/// unless the best is within 1 of the machine's (R1044).
pub fn orient_for_cooling(mesh: &mut crate::model::ModelMesh, fan_dir: FanDirection) {
    use crate::geometry::geometry::eigen::vec3f_dot as dot3f;
    use eigen_min::geometry::ortho_methods::cross3;
    let machine_cool_dir: [f32; 3] = match fan_dir {
        FanDirection::FdUndefine => [0.0, 0.0, 0.0],
        FanDirection::FdRight => [1.0, 0.0, 0.0],
        _ => [-1.0, 0.0, 0.0],
    };
    // 1. filter the overhang areas
    let nfaces = mesh.its.indices.len();
    let face_normals = crate::triangle_mesh::its_face_normals(&mesh.its);
    let normal_projection: Vec<f32> = face_normals.iter().map(|n| dot3f(&[n.x, n.y, n.z], &[0.0, 0.0, 1.0])).collect();
    let (angle_thres_high, angle_thres_low) = (-0.6427f32, -0.97f32);
    // 2. the weighted overhang faces' areas: stl.h 251-254 facet_area, |(v0 - v1) x (v0 - v2)| / 2 in float
    let facet_area = |i: usize| -> f32 {
        let f = mesh.its.indices[i];
        let v = |k: usize| mesh.its.vertices[f[k] as usize];
        let (v0, v1, v2) = (v(0), v(1), v(2));
        let c = cross3(&[v0.x - v1.x, v0.y - v1.y, v0.z - v1.z], &[v0.x - v2.x, v0.y - v2.y, v0.z - v2.z]);
        ((c[0] * c[0] + c[1] * c[1]) + c[2] * c[2]).sqrt().abs() / 2.0
    };
    let weighted_areas: Vec<f32> = (0..nfaces)
        .map(|i| {
            let np = normal_projection[i];
            if np < angle_thres_high && np > angle_thres_low {
                facet_area(i) * (1.0 - np)
            } else {
                0.0
            }
        })
        .collect();
    // 3. the best sampled direction
    let best_direction = match best_cooling_direction(&face_normals, nfaces, |i| weighted_areas[i], machine_cool_dir) {
        Some(b) => b,
        None => return,
    };
    // rotate the mesh
    let mut axis = crate::geometry::geometry::Vec3d::zeros();
    let mut angle = 0.0f64;
    let mut rotation_matrix = nalgebra::Matrix3::<f64>::zeros();
    crate::geometry::geometry::rotation_from_two_vectors(
        crate::geometry::geometry::Vec3d::new(best_direction[0] as f64, best_direction[1] as f64, best_direction[2] as f64),
        crate::geometry::geometry::Vec3d::new(machine_cool_dir[0] as f64, machine_cool_dir[1] as f64, machine_cool_dir[2] as f64),
        &mut axis,
        &mut angle,
        Some(&mut rotation_matrix),
    );
    crate::triangle_mesh::TriangleMeshRotateVec3d::rotate(mesh, angle as f32, &axis);
}

/// `memcpy(&orienter.params, &params_area, sizeof(orienter.params))` (Orient.cpp 715): OrientParamsArea and
/// OrientParams have the same members in the same order (Orient.hpp 52-98 / 101-147), so the copy is member by member.
pub fn orient_params_from_area(a: &OrientParamsArea) -> OrientParams {
    OrientParams {
        tar_a: a.tar_a,
        tar_b: a.tar_b,
        relative_f: a.relative_f,
        contour_f: a.contour_f,
        bottom_f: a.bottom_f,
        bottom_hull_f: a.bottom_hull_f,
        tar_c: a.tar_c,
        tar_d: a.tar_d,
        tar_e: a.tar_e,
        first_lay_h: a.first_lay_h,
        vector_tol: a.vector_tol,
        negl_face_size: a.negl_face_size,
        ascent: a.ascent,
        plafond_adv: a.plafond_adv,
        contour_amount: a.contour_amount,
        ov_h: a.ov_h,
        height_offset: a.height_offset,
        height_log: a.height_log,
        height_log_k: a.height_log_k,
        laf_max: a.laf_max,
        laf_min: a.laf_min,
        tar_laf: a.tar_laf,
        tar_proj_area: a.tar_proj_area,
        bottom_min: a.bottom_min,
        bottom_max: a.bottom_max,
        height_to_bottom_hull_ratio_min: a.height_to_bottom_hull_ratio_min,
        bottom_hull_max: a.bottom_hull_max,
        apperance_face_supp: a.apperance_face_supp,
        overhang_angle: a.overhang_angle,
        use_low_angle_face: a.use_low_angle_face,
        min_volume: a.min_volume,
        fun_dir: a.fun_dir,
        parallel: a.parallel,
    }
}

impl AutoOrienter {
    /// The members of a new AutoOrienter before `preprocess()` (Orient.cpp 59-79: Eigen's default-constructed
    /// matrices are empty, `params` default-constructed, `has_cooling_fan = false`).
    pub fn with_params(params: OrientParams, has_cooling_fan: bool) -> Self {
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
            params,
            has_cooling_fan,
            orientations: Vec::new(),
        }
    }

    /// Orient.cpp 105-109 `AutoOrienter(TriangleMesh* mesh_)`: default params, then `preprocess()` on the mesh (a mesh
    /// whose faces carry no properties: `get_property(i).type` is the default, not an exterior-appearance face).
    /// Returns the orienter and `mesh_convex_hull.its`.
    pub fn new_on_mesh(mesh: &crate::model::ModelMesh) -> (Self, crate::normal_utils::indexed_triangle_set) {
        let mut orienter = Self::with_params(OrientParams::default(), false);
        let hull = orienter.preprocess(&mesh.its, &[]);
        (orienter, hull)
    }

    /// Orient.cpp 87-103 `AutoOrienter(OrientMesh*, const OrientParams&, progressind, stopcond)`: the params, the
    /// mesh's cooling fan, `params.ASCENT = cos(PI - orient_mesh->overhang_angle * PI / 180)` (the per-object overhang
    /// angle, a double), then `preprocess()`. Returns the orienter, `mesh->its` as a float set (OrientMesh::mesh is
    /// the crate's f64 mesh of float coordinates) and `mesh_convex_hull.its`.
    pub fn new_on_orient_mesh(
        orient_mesh: &OrientMesh,
        params: &OrientParams,
    ) -> (Self, crate::model::ModelMesh, crate::normal_utils::indexed_triangle_set) {
        let mut orienter = Self::with_params(params.clone(), orient_mesh.has_cooling_fan);
        orienter.params.ascent = (PI - orient_mesh.overhang_angle * PI / 180.0).cos() as f32;
        let mesh = crate::model::ModelMesh::from_triangle_mesh(&orient_mesh.mesh);
        let hull = orienter.preprocess(&mesh.its, &[]);
        (orienter, mesh, hull)
    }

    /// `process()` (Orient.cpp 116-187) with the mesh reads of `get_features` (Orient.cpp 434-437):
    /// `mesh->bounding_box().area()` (BoundingBoxBase::area, BoundingBox.hpp 44: the XY extent), `radius()`
    /// (BoundingBox3Base, BoundingBox.cpp 203-210) and `stats().volume > 0 ? stats().volume : its_volume(its)`.
    pub fn process_mesh(&mut self, mesh: &crate::model::ModelMesh, hull: &crate::normal_utils::indexed_triangle_set) -> Vec3d {
        let bb = mesh.bounding_box();
        let area = (bb.max.x - bb.min.x) * (bb.max.y - bb.min.y);
        let radius = bb.radius();
        let volume = if mesh.stats().volume > 0.0 { mesh.stats().volume } else { crate::triangle_mesh::its_volume(&mesh.its) };
        self.process(&mesh.its, hull, area, radius, volume)
    }
}

/// Orient.cpp 656-696 `void _orient(OrientMeshs& meshs_, const OrientParams &params, progressfn, stopfn)`: for each
/// mesh an AutoOrienter, its `process()` as the orientation and `rotation_from_two_vectors(orientation, {0,0,1})` as
/// axis, angle and rotation matrix. With `params.parallel` the pin runs the meshes in a `tbb::parallel_for` (each one
/// on its own, so the order does not matter here) and also sets the Euler angles and, for a mesh with a cooling fan,
/// `find_cooling_direction2` with its rotation (Orient.cpp 680-689). `stopfn` is not read by the pin's loop.
pub fn _orient(meshs_: &mut OrientMeshs, params: &OrientParams, progressfn: &mut dyn FnMut(u32, &str), _stopfn: &dyn Fn() -> bool) {
    use crate::geometry::geometry::{extract_euler_angles_from_matrix, rotation_from_two_vectors};
    for (i, mesh_) in meshs_.iter_mut().enumerate() {
        progressfn(i as u32, &mesh_.name);
        let (mut orienter, mesh, hull) = AutoOrienter::new_on_orient_mesh(mesh_, params);
        mesh_.orientation = orienter.process_mesh(&mesh, &hull);
        let mut rotation_matrix = mesh_.rotation_matrix;
        rotation_from_two_vectors(mesh_.orientation, Vec3d::new(0.0, 0.0, 1.0), &mut mesh_.axis, &mut mesh_.angle, Some(&mut rotation_matrix));
        mesh_.rotation_matrix = rotation_matrix;
        if params.parallel {
            // Orient.cpp 678: Geometry::extract_euler_angles(const Eigen::Matrix<double, 3, 3, Eigen::DontAlign>&)
            mesh_.euler_angles = extract_euler_angles_from_matrix(&mesh_.rotation_matrix);
            // find cool direction
            if mesh_.has_cooling_fan {
                let areas_cooling = orienter.areas_cooling.clone();
                // find_cooling_direction2 reads this->orient_mesh->cooling_direction (Orient.cpp 542)
                mesh_.orientation_vertical = orienter.find_cooling_direction2(mesh_.euler_angles, &areas_cooling, &mesh, mesh_.cooling_direction);
                let mut rotation_matrix_vertical = mesh_.rotation_matrix_vertical;
                rotation_from_two_vectors(
                    mesh_.orientation_vertical,
                    mesh_.cooling_direction,
                    &mut mesh_.axis_vertical,
                    &mut mesh_.angle_vertical,
                    Some(&mut rotation_matrix_vertical),
                );
                mesh_.rotation_matrix_vertical = rotation_matrix_vertical;
            }
        }
    }
}

/// Orient.cpp 698-708 `void orient(OrientMeshs &arrangables, const OrientMeshs &excludes, const OrientParams &params)`:
/// `_orient` with the params' progress indicator and stop condition (`excludes` is not read).
pub fn orient(arrangables: &mut OrientMeshs, _excludes: &OrientMeshs, params: &OrientParams, progressind: &mut dyn FnMut(u32, &str), stopcondition: &dyn Fn() -> bool) {
    _orient(arrangables, params, progressind, stopcondition);
}

/// Orient.cpp 710-728 `void orient(ModelObject* obj)`.
pub mod orient_model_object {
    use super::*;

    /// Orient.cpp 710-728 `void orient(ModelObject* obj)`: an AutoOrienter on `obj->mesh()` with OrientParamsArea's
    /// params (the memcpy), the object's `support_threshold_angle` as overhang angle with
    /// `ASCENT = cos(PI - overhang_angle * PI / 180)` (the float angle widened), `process()`, then
    /// `rotation_from_two_vectors(orientation, {0,0,1})`, `obj->rotate(angle, axis)` and `obj->ensure_on_bed()`.
    pub fn orient(obj: &mut crate::model::ModelObject) {
        let m = obj.mesh();
        let (mut orienter, hull) = AutoOrienter::new_on_mesh(&m);
        let area_params = crate::engine::engine().orient_rules().object_area_params;
        if area_params {
            orienter.params = orient_params_from_area(&OrientParamsArea::default());
        }
        if area_params && obj.config.has("support_threshold_angle") {
            orienter.params.overhang_angle = obj.config.opt_int("support_threshold_angle") as f32;
            orienter.params.ascent = (PI - orienter.params.overhang_angle as f64 * PI / 180.0).cos() as f32;
        }
        let orientation = orienter.process_mesh(&m, &hull);
        let mut axis = Vec3d::zeros();
        let mut angle = 0.0f64;
        crate::geometry::geometry::rotation_from_two_vectors(orientation, Vec3d::new(0.0, 0.0, 1.0), &mut axis, &mut angle, None);

        obj.rotate(angle, &axis);
        obj.ensure_on_bed(false);
    }
}

/// Orient.cpp 730-740 `void orient(ModelInstance* instance)`.
pub mod orient_model_instance {
    use super::*;

    /// Orient.cpp 730-740 `void orient(ModelInstance* instance)`: an AutoOrienter with the default params on
    /// `instance->get_object()->mesh()` (the object is passed with the instance's index), `process()`, then
    /// `rotation_from_two_vectors(orientation, {0,0,1}, axis, angle, &rotation_matrix)` and
    /// `instance->rotate(rotation_matrix)`.
    pub fn orient(object: &mut crate::model::ModelObject, instance_idx: usize) {
        let m = object.mesh();
        let (mut orienter, hull) = AutoOrienter::new_on_mesh(&m);
        let orientation = orienter.process_mesh(&m, &hull);
        let mut axis = Vec3d::zeros();
        let mut angle = 0.0f64;
        let mut rotation_matrix = Matrix3d::zeros();
        crate::geometry::geometry::rotation_from_two_vectors(orientation, Vec3d::new(0.0, 0.0, 1.0), &mut axis, &mut angle, Some(&mut rotation_matrix));
        object.instances[instance_idx].rotate(&rotation_matrix);
    }
}
