//! Faithful 1:1 port of `ModelArrange.cpp` / `ModelArrange.hpp`.
//!
//! C++ Reference:
//! - src/libslic3r/ModelArrange.cpp
//! - src/libslic3r/ModelArrange.hpp
//!
//! This module also ports the data structures from `Arrange.hpp`
//! (the `arrangement` namespace) that `ModelArrange.cpp` depends on directly,
//! since `Arrange.cpp`/`Arrange.hpp` have not yet been ported as their own unit.
//! These are pure-data carriers (`ArrangePolygon`, `ArrangeParams`, `CircleBed`,
//! `InfiniteBed`) used verbatim by the functions below.
//!
//! Functions that require not-yet-ported `Model.cpp` instance methods
//! (`ModelInstance::get_arrange_polygon`, `apply_arrange_result`, `arrange_order`,
//! `ModelObject::add_instance(const ModelInstance&)`,
//! `instance_convex_hull_bounding_box`) or `Print.cpp` /
//! `DynamicPrintConfig` config plumbing (`get_instance_arrange_poly`) are
//! documented as blocked at the bottom of this file. Everything tractable
//! against the `ArrangePolygon` abstraction is ported faithfully.
//!
//! AUDIT (2026-06-13): the blocking root is the full C++ `Model` /
//! `ModelObject` / `ModelInstance` / `ModelVolume` hierarchy — `model.rs`
//! retains a divergent simplified shim (single merged mesh, POD `Instance`, no
//! per-volume/`Geometry::Transformation`, no `extruderParamsMap`) to keep the
//! format loaders compiling. The 2026-06-12 config-hierarchy threading covers
//! `Layer`/`PrintObject`/`LayerRegion` (print_object.rs), NOT the Model side, so
//! it does not unblock these. No wasm-unsafe native backend is involved. No
//! stubs/fakes were introduced; the per-symbol blockers are enumerated below.

use crate::geometry::{convex_hull_points, ExPolygon, Point, Points};
use crate::Coord;

// ============================================================================
// arrangement namespace types (Arrange.hpp) that ModelArrange.cpp depends on.
// ============================================================================

/// A geometry abstraction for a circular print bed. Similarly to BoundingBox.
/// Arrange.hpp:16
#[derive(Debug, Clone, Copy)]
pub struct CircleBed {
    // Arrange.hpp:17
    center_: Point,
    // Arrange.hpp:18
    radius_: f64,
}

impl CircleBed {
    /// Arrange.hpp:21
    /// C++: inline CircleBed(): center_(0, 0), radius_(std::nan("")) {}
    #[inline]
    pub fn new() -> Self {
        Self {
            center_: Point::new(0, 0),
            radius_: f64::NAN,
        }
    }

    /// Arrange.hpp:22
    /// C++: explicit inline CircleBed(const Point& c, double r): center_(c), radius_(r) {}
    #[inline]
    pub fn with_center_radius(c: Point, r: f64) -> Self {
        Self {
            center_: c,
            radius_: r,
        }
    }

    /// Arrange.hpp:24
    /// C++: inline double radius() const { return radius_; }
    #[inline]
    pub fn radius(&self) -> f64 {
        self.radius_
    }

    /// Arrange.hpp:25
    /// C++: inline const Point& center() const { return center_; }
    #[inline]
    pub fn center(&self) -> &Point {
        &self.center_
    }
}

impl Default for CircleBed {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

/// Representing an unbounded bed.
/// Arrange.hpp:29
#[derive(Debug, Clone, Copy)]
pub struct InfiniteBed {
    // Arrange.hpp:30
    pub center: Point,
}

impl InfiniteBed {
    /// Arrange.hpp:31
    /// C++: explicit InfiniteBed(const Point &p = {0, 0}): center{p} {}
    #[inline]
    pub fn new(p: Point) -> Self {
        Self { center: p }
    }
}

impl Default for InfiniteBed {
    #[inline]
    fn default() -> Self {
        // Arrange.hpp:31 default argument {0, 0}
        Self {
            center: Point::new(0, 0),
        }
    }
}

/// A logical bed representing an object not being arranged. Either the arrange
/// has not yet successfully run on this ArrangePolygon or it could not fit the
/// object due to overly large size or invalid geometry.
/// Arrange.hpp:37
/// C++: static const constexpr int UNARRANGED = -1;
pub const UNARRANGED: i32 = -1;

/// Input/Output structure for the arrange() function. The poly field will not
/// be modified during arrangement. Instead, the translation and rotation fields
/// will mark the needed transformation for the polygon to be in the arranged
/// position. These can also be set to an initial offset and rotation.
///
/// The bed_idx field will indicate the logical bed into which the
/// polygon belongs: UNARRANGED means no place for the polygon
/// (also the initial state before arrange), 0..N means the index of the bed.
/// Zero is the physical bed, larger than zero means a virtual bed.
/// Arrange.hpp:48
#[derive(Clone)]
pub struct ArrangePolygon {
    /// The 2D silhouette to be arranged
    /// Arrange.hpp:49
    pub poly: ExPolygon,
    /// The translation of the poly
    /// Arrange.hpp:50  C++: Vec2crd translation{0, 0};
    pub translation: Point,
    /// The rotation of the poly in radians
    /// Arrange.hpp:51
    pub rotation: f64,
    /// Arrange with inflated polygon
    /// Arrange.hpp:52  C++: coord_t inflation = 0;
    pub inflation: Coord,
    /// To which logical bed does poly belong...
    /// Arrange.hpp:53  C++: int bed_idx{UNARRANGED};
    pub bed_idx: i32,
    /// Arrange.hpp:54
    pub priority: i32,
    //BBS: add locked_plate to indicate whether it is in the locked plate
    /// Arrange.hpp:56  C++: int locked_plate{ -1 };
    pub locked_plate: i32,
    /// Arrange.hpp:57
    pub is_virt_object: bool,
    /// Arrange.hpp:58
    pub is_extrusion_cali_object: bool,
    /// Arrange.hpp:59
    pub is_wipe_tower: bool,
    /// Arrange.hpp:60
    pub has_tree_support: bool,
    //BBS: add row/col for sudoku-style layout
    /// Arrange.hpp:62
    pub row: i32,
    /// Arrange.hpp:63
    pub col: i32,
    /// extruder_id for least extruder switch, filament type for different material judge
    /// Arrange.hpp:64  C++: std::map<int, std::string> extrude_id_filament_types;
    pub extrude_id_filament_types: std::collections::BTreeMap<i32, String>,
    /// The same of OrcaSlicer and Snapmaker Orca: `std::vector<int> extrude_ids{}`, the filaments of the parts and the supports.
    pub extrude_ids: Vec<i32>,
    /// Arrange.hpp:65  C++: int filament_temp_type{ -1 };
    pub filament_temp_type: i32,
    /// bed temperature for different material judge
    /// Arrange.hpp:66
    pub bed_temp: i32,
    /// print temperature for different material judge
    /// Arrange.hpp:67
    pub print_temp: i32,
    /// first layer bed temperature for different material judge
    /// Arrange.hpp:68
    pub first_bed_temp: i32,
    /// first layer print temperature for different material judge
    /// Arrange.hpp:69
    pub first_print_temp: i32,
    /// max bed temperature for material compatibility, which is usually the filament vitrification temp
    /// Arrange.hpp:70
    pub vitrify_temp: i32,
    /// item id in the vector, used for accessing all possible params like extrude_id
    /// Arrange.hpp:71
    pub itemid: i32,
    /// transform has been applied
    /// Arrange.hpp:72
    pub is_applied: i32,
    /// item height
    /// Arrange.hpp:73
    pub height: f64,
    /// brim width
    /// Arrange.hpp:74
    pub brim_width: f64,
    /// Arrange.hpp:75
    pub name: String,

    // If empty, any rotation is allowed (currently unsupported)
    // If only a zero is there, no rotation is allowed
    /// Arrange.hpp:79  C++: std::vector<double> allowed_rotations = {0.};
    pub allowed_rotations: Vec<f64>,

    /// Optional setter function which can store arbitrary data in its closure
    /// Arrange.hpp:82  C++: std::function<void(const ArrangePolygon&)> setter = nullptr;
    pub setter: Option<std::rc::Rc<dyn Fn(&ArrangePolygon)>>,
}

impl Default for ArrangePolygon {
    /// Arrange.hpp:48 — default member initializers
    fn default() -> Self {
        Self {
            poly: ExPolygon::default(),
            translation: Point::new(0, 0), // Arrange.hpp:50
            rotation: 0.0,                 // Arrange.hpp:51
            inflation: 0,                  // Arrange.hpp:52
            bed_idx: UNARRANGED,           // Arrange.hpp:53
            priority: 0,                   // Arrange.hpp:54
            locked_plate: -1,              // Arrange.hpp:56
            is_virt_object: false,         // Arrange.hpp:57
            is_extrusion_cali_object: false, // Arrange.hpp:58
            is_wipe_tower: false,          // Arrange.hpp:59
            has_tree_support: false,       // Arrange.hpp:60
            row: 0,                        // Arrange.hpp:62
            col: 0,                        // Arrange.hpp:63
            extrude_id_filament_types: std::collections::BTreeMap::new(), // Arrange.hpp:64
            extrude_ids: Vec::new(),
            filament_temp_type: -1,        // Arrange.hpp:65
            bed_temp: 0,                   // Arrange.hpp:66
            print_temp: 0,                 // Arrange.hpp:67
            first_bed_temp: 0,             // Arrange.hpp:68
            first_print_temp: 0,           // Arrange.hpp:69
            vitrify_temp: 0,               // Arrange.hpp:70
            itemid: 0,                     // Arrange.hpp:71
            is_applied: 0,                 // Arrange.hpp:72
            height: 0.0,                   // Arrange.hpp:73
            brim_width: 0.0,               // Arrange.hpp:74
            name: String::new(),           // Arrange.hpp:75
            allowed_rotations: vec![0.0],  // Arrange.hpp:79
            setter: None,                  // Arrange.hpp:82
        }
    }
}

impl ArrangePolygon {
    /// Helper function to call the setter with the arrange data arguments
    /// Arrange.hpp:85
    /// C++: void apply() { if (setter && !is_applied) { setter(*this); is_applied = 1; } }
    pub fn apply(&mut self) {
        if self.setter.is_some() && self.is_applied == 0 {
            // Clone the Rc so we don't hold a borrow of `self.setter` while
            // passing `&*self` (which references the same ArrangePolygon) —
            // semantically identical to C++ `setter(*this)`.
            let setter = self.setter.clone().unwrap();
            setter(self);
            self.is_applied = 1;
        }
    }

    /// Test if arrange() was called previously and gave a successful result.
    /// Arrange.hpp:93
    /// C++: bool is_arranged() const { return bed_idx != UNARRANGED; }
    #[inline]
    pub fn is_arranged(&self) -> bool {
        self.bed_idx != UNARRANGED
    }

    /// Arrange.hpp:95
    /// C++: inline ExPolygon transformed_poly() const
    #[inline]
    pub fn transformed_poly(&self) -> ExPolygon {
        // Arrange.hpp:97
        let mut ret: ExPolygon = self.poly.clone();
        // Arrange.hpp:98  C++: ret.rotate(rotation);
        ret.rotate(self.rotation);
        // Arrange.hpp:99  C++: ret.translate(translation.x(), translation.y());
        ret.translate(Point::new(self.translation.x, self.translation.y));

        ret
    }
}

/// Arrange.hpp:105  C++: using ArrangePolygons = std::vector<ArrangePolygon>;
pub type ArrangePolygons = Vec<ArrangePolygon>;

// ============================================================================
// ModelArrange.hpp
// ============================================================================

/// Do something with ArrangePolygons in virtual beds
/// ModelArrange.hpp:18
/// C++: using VirtualBedFn = std::function<void(arrangement::ArrangePolygon&)>;
pub type VirtualBedFn<'a> = Option<&'a mut dyn FnMut(&mut ArrangePolygon)>;

/// ModelArrange.hpp:20
/// C++: [[noreturn]] inline void throw_if_out_of_bed(arrangement::ArrangePolygon&)
/// C++: { throw Slic3r::RuntimeError("Objects could not fit on the bed"); }
///
/// Returns an Err mirroring the thrown `Slic3r::RuntimeError`.
pub fn throw_if_out_of_bed(_ap: &mut ArrangePolygon) -> crate::Result<()> {
    // ModelArrange.hpp:22
    // C++: throw Slic3r::RuntimeError("Objects could not fit on the bed");
    Err(crate::Error::InvalidInput(
        "Objects could not fit on the bed".to_string(),
    ))
}

// ============================================================================
// ModelArrange.cpp
// ============================================================================

/// ModelArrange.cpp 10-27 `ArrangePolygons get_arrange_polys(const Model &model, ModelInstancePtrs &instances)`: every
/// instance's arrange polygon (`ModelInstance::get_arrange_polygon(&ap)` with the default, empty config), in object and
/// instance order, the one `ap` reused from item to item as the C++ reuses it; `instances` gets (object, instance)
/// indices in place of the pointers.
pub fn get_arrange_polys(model: &crate::model::Model, instances: &mut Vec<(usize, usize)>) -> ArrangePolygons {
    // ModelArrange.cpp 12-13
    let count: usize = model.objects.iter().map(|obj| obj.instances.len()).sum();
    // ModelArrange.cpp 15-17
    let mut input = ArrangePolygons::with_capacity(count);
    instances.clear();
    instances.reserve(count);
    let mut ap = ArrangePolygon::default();
    let config = crate::print_config::config_def::DynamicPrintConfig::default();
    let extruder_params = crate::model::extruder_params_map_default();
    // ModelArrange.cpp 19-24
    for (oi, mo) in model.objects.iter().enumerate() {
        for (ii, minst) in mo.instances.iter().enumerate() {
            minst.get_arrange_polygon(mo, &mut ap, &config, &extruder_params);
            input.push(ap.clone());
            instances.push((oi, ii));
        }
    }
    // ModelArrange.cpp 26
    input
}

/// ModelArrange.cpp 29-41 `bool apply_arrange_polys(ArrangePolygons &input, ModelInstancePtrs &instances, VirtualBedFn
/// vfn)`: `instances` the (object, instance) indices [`get_arrange_polys`] gave; each placed item's translation and
/// rotation go to its instance (`ModelInstance::apply_arrange_result`), `vfn` sees each item off the first bed.
pub fn apply_arrange_polys(
    input: &mut ArrangePolygons,
    model: &mut crate::model::Model,
    instances: &[(usize, usize)],
    mut vfn: VirtualBedFn,
) -> bool {
    // ModelArrange.cpp 31
    let mut ret = true;
    // ModelArrange.cpp 33
    for i in 0..input.len() {
        // ModelArrange.cpp 34
        if input[i].bed_idx != 0 {
            ret = false;
            if let Some(f) = vfn.as_deref_mut() {
                f(&mut input[i]);
            }
        }
        // ModelArrange.cpp 35-37
        if input[i].bed_idx >= 0 {
            let (oi, ii) = instances[i];
            let t = nalgebra::Vector2::new(input[i].translation.x as f64, input[i].translation.y as f64);
            crate::engine::engine().apply_arrange_result(&mut model.objects[oi], ii, &t, input[i].rotation);
        }
    }
    // ModelArrange.cpp 40
    ret
}

/// ModelArrange.cpp 61-77 `void duplicate(Model &model, ArrangePolygons &copies, VirtualBedFn vfn)`: every instance
/// replaced by one copy per item of `copies`, moved by the item's translation; `vfn` sees each item off the first bed.
pub fn duplicate(model: &mut crate::model::Model, copies: &mut ArrangePolygons, mut vfn: VirtualBedFn) {
    for o in model.objects.iter_mut() {
        // ModelArrange.cpp 64-66: a copy of the instances, then the object's list cleared
        let instances = std::mem::take(&mut o.instances);
        for i in &instances {
            for ap in copies.iter_mut() {
                // ModelArrange.cpp 68
                if ap.bed_idx != 0 {
                    if let Some(f) = vfn.as_deref_mut() {
                        f(ap);
                    }
                }
                // ModelArrange.cpp 69-71
                let pos = crate::geometry::Vec2d::new(crate::unscale(ap.translation.x), crate::unscale(ap.translation.y));
                let instance = o.add_instance_copy(i);
                let offset = instance.get_offset() + nalgebra::Vector3::new(pos.x, pos.y, 0.0);
                instance.set_offset(&offset);
            }
        }
        // ModelArrange.cpp 74
        o.invalidate_bounding_box();
    }
}

/// ModelArrange.cpp 79-88 `void duplicate_objects(Model &model, size_t copies_num)`: copies 2..=`copies_num` of every
/// instance appended to its object.
pub fn duplicate_objects(model: &mut crate::model::Model, copies_num: usize) {
    for o in model.objects.iter_mut() {
        // ModelArrange.cpp 82-83: a copy of the instances
        let instances = o.instances.clone();
        for i in &instances {
            for _k in 2..=copies_num {
                o.add_instance_copy(i);
            }
        }
    }
}

/// ModelArrange.hpp 32-43 `template<class TBed> bool arrange_objects(Model &model, const TBed &bed, const ArrangeParams
/// &params, VirtualBedFn vfn = throw_if_out_of_bed)` with the bed given as its points (`arrangement::arrange(input, bed,
/// params)`, Arrange.cpp's Points overload with no excluded items).
pub fn arrange_objects(
    model: &mut crate::model::Model,
    bed: &crate::geometry::Points,
    params: &crate::arrange::ArrangeParams,
    vfn: VirtualBedFn,
) -> bool {
    let mut instances = Vec::new();
    let mut input = get_arrange_polys(model, &mut instances);
    crate::arrange::arrange(&mut input, &ArrangePolygons::new(), bed, params);
    apply_arrange_polys(&mut input, model, &instances, vfn)
}

/// ModelArrange.hpp 57-66 `template<class TBed> void duplicate_objects(Model &model, size_t copies_num, const TBed &bed,
/// const ArrangeParams &params, VirtualBedFn vfn)`.
pub fn duplicate_objects_arranged(
    model: &mut crate::model::Model,
    copies_num: usize,
    bed: &crate::geometry::Points,
    params: &crate::arrange::ArrangeParams,
    vfn: VirtualBedFn,
) {
    duplicate_objects(model, copies_num);
    arrange_objects(model, bed, params, vfn);
}

/// main.cpp 2258-2272 `engine_profiles_dir` and 2918-2940 `engine_resources_root` (Bambu build): the resources root the
/// front end hands `set_resources_dir` (`configure_engine_resources`, 2951-2961): the parent of the first profiles
/// directory that exists beside the executable (a checkout's references/BambuStudio/resources/profiles one or two
/// levels up, a package's resources/profiles), canonical; `None` when there is none (slicer_cli then prints
/// `Engine resources: <not found>`). The main.cpp list ends with one absolute path of its author's machine, left out
/// here.
pub fn engine_resources_root(exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
    crate::engine::engine().engine_resources_root(exe_dir)
}

/// The first of `places`, read from `exe_dir`, that is a directory.
pub fn first_directory(exe_dir: &std::path::Path, places: &[&str]) -> Option<std::path::PathBuf> {
    places.iter().map(|place| exe_dir.join(place)).find(|path| path.is_dir()).and_then(|path| std::fs::canonicalize(path).ok())
}

/// cli_printer_catalog.cpp:72-86 `engine_profiles_dir`, Bambu Studio's profiles.
pub fn engine_profiles_dir_bambu(exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
    first_directory(
        exe_dir,
        &[
            "../references/BambuStudio/resources/profiles",
            "../../references/BambuStudio/resources/profiles",
            "../resources/profiles",
            "resources/profiles",
        ],
    )
}

/// cli_preset_staging.cpp:200-225 `engine_resources_root`, Bambu Studio's: the folder of its profiles.
pub fn engine_resources_root_bambu(exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
    std::fs::canonicalize(engine_profiles_dir_bambu(exe_dir)?.join("..")).ok()
}

/// Print.cpp 3116-3153 `Print::get_filament_temp_type` with its resources lookup: the three lists from
/// `<resources>/info/filament_info.json` (`high_temp_filament`, `low_temp_filament`, `high_low_compatible_filament`)
/// when the file parses, else Print.cpp's fallback lists (3140-3142), built once per process as the C++ static map
/// is. `resources` is the root [`engine_resources_root`] gives for this executable (`None`: not found).
pub fn filament_temp_type_lists(resources: Option<&std::path::Path>) -> [Vec<String>; 3] {
    let parsed = resources.and_then(|root| {
        let text = std::fs::read_to_string(root.join("info").join("filament_info.json")).ok()?;
        let j: serde_json::Value = serde_json::from_str(&text).ok()?;
        let list = |key: &str| -> Option<Vec<String>> {
            j.get(key)?.as_array()?.iter().map(|v| v.as_str().map(str::to_owned)).collect()
        };
        Some([list("high_temp_filament")?, list("low_temp_filament")?, list("high_low_compatible_filament")?])
    });
    parsed.unwrap_or_else(|| {
        let v = |items: &[&str]| items.iter().map(|s| (*s).to_owned()).collect::<Vec<_>>();
        // Print.cpp 3132-3134 (7aff212): the fallback lists of that pin, which are those of its filament_info.json.
        if crate::pin_7aff212!("PRINT") {
            return [
                v(&[
                    "ABS", "ASA", "ASA-CF", "PC", "PA", "PA-CF", "PA-GF", "PA6-CF", "PET-CF", "PPS", "PPS-CF", "PPA-CF", "PPA-GF",
                    "ABS-GF", "ASA-AERO",
                ]),
                v(&["PLA", "TPU", "TPU-AMS", "PLA-CF", "PLA-AERO", "PVA", "BVOH", "PCTG", "PETG", "PETG-CF"]),
                v(&["HIPS", "PE", "PP", "EVA", "PE-CF", "PP-CF", "PP-GF", "PHA"]),
            ];
        }
        [
            v(&["ABS", "ASA", "PC", "PA", "PA-CF", "PA-GF", "PA6-CF", "PET-CF", "PPS", "PPS-CF", "PPA-GF", "PPA-CF", "ABS-Aero", "ABS-GF"]),
            v(&["PLA", "TPU", "PLA-CF", "PLA-AERO", "PVA", "BVOH"]),
            v(&["HIPS", "PETG", "PCTG", "PE", "PP", "EVA", "PE-CF", "PP-CF", "PP-GF", "PHA"]),
        ]
    })
}

/// Print.cpp 3146-3152: the type of `filament_type` in the three lists (high-low compatible first, then high, then
/// low temperature; Undefine when in none).
pub fn filament_temp_type_in(lists: &[Vec<String>; 3], filament_type: &str) -> crate::print::FilamentTempType {
    use crate::print::FilamentTempType;
    let has = |list: &Vec<String>| list.iter().any(|s| s == filament_type);
    if has(&lists[2]) {
        FilamentTempType::HighLowCompatible
    } else if has(&lists[0]) {
        FilamentTempType::HighTemp
    } else if has(&lists[1]) {
        FilamentTempType::LowTemp
    } else {
        FilamentTempType::Undefine
    }
}

/// R1043 gate FILAMENT_TEMP_TYPE_RESOURCES (faithful): Print.cpp 3116-3153 `Print::get_filament_temp_type` for this
/// executable, its lists read once (the C++ static map) from the resources root the front end's lookup finds beside it
/// ([`engine_resources_root`]): filament_info.json with resources, the fallback lists without (what a slicer_cli build
/// that finds none, like the one-worker reference build, uses). `=0`: print.rs's table (the fallback lists).
pub fn get_filament_temp_type(filament_type: &str) -> crate::print::FilamentTempType {
    static LISTS: std::sync::OnceLock<[Vec<String>; 3]> = std::sync::OnceLock::new();
    let lists = LISTS.get_or_init(|| {
        let root = std::env::current_exe().ok().and_then(|exe| exe.parent().and_then(engine_resources_root));
        filament_temp_type_lists(root.as_deref())
    });
    filament_temp_type_in(lists, filament_type)
}

/// ModelArrange.cpp 117-182 `ArrangePolygon get_instance_arrange_poly(ModelInstance* instance, const DynamicPrintConfig&
/// config)` (the ModelInstance's object passed beside it): `get_arrange_poly` (91-111: the instance's arrange polygon,
/// `bed_idx` 0), the first extruder's bed and print temperatures (121-144), and (R1040, gate
/// CLI_ARRANGE_SUPPORT_BRIM_WIDTH) the supports' brim width, the height and the name (158-181). Moved here from
/// app_slice.rs in R1041. The filament temperature types (146-155, R1042 CLI_ARRANGE_FILAMENT_TEMP_TYPE) go through
/// [`get_filament_temp_type`] (R1043 FILAMENT_TEMP_TYPE_RESOURCES): filament_info.json when the front end's resources
/// lookup finds a resources root beside the executable, Print.cpp's fallback lists (3140-3142) when it does not.
pub fn get_instance_arrange_poly_bambu(
    object: &crate::model::ModelObject,
    instance: &crate::model::ModelInstance,
    config: &crate::print_config::config_def::DynamicPrintConfig,
) -> ArrangePolygon {
    use crate::config::ConfigOptionResolver;
    let mut ap = crate::arrange::ArrangePolygon::default();
    instance.get_arrange_polygon(object, &mut ap, config, &std::collections::BTreeMap::new());
    ap.bed_idx = 0;
    let filaments: Vec<i32> = ap.extrude_id_filament_types.keys().copied().collect();
    set_arrange_poly_temperatures(&mut ap, config, &filaments);
    // R1040 gate CLI_ARRANGE_SUPPORT_BRIM_WIDTH (faithful): ModelArrange.cpp 158-181. The object's supports
    // widen the item (6 mm for normal(auto) / normal(manual), max(24, raft_first_layer_expansion) and
    // `has_tree_support` for the tree types, 0 without supports; each read through
    // `ModelObject::get_config_value`, the object's own option before the global one), and the item carries the
    // instance's convex-hull height and the object's name. `=0`: all three stay at their defaults (0, false,
    // 0, empty). The filament temperature types (146-155) are not set (FIDELITY-NOTE: Print::
    // get_filament_temp_type reads resources/info/filament_info.json, which the port does not ship).
    if crate::faithful_gate("CLI_ARRANGE_SUPPORT_BRIM_WIDTH") {
        use crate::print_config::enums::SupportType;
        ap.brim_width = 0.0;
        let enable_support = object.get_config_value(config, "enable_support").and_then(|o| o.get_bool().ok()).unwrap_or(false);
        let support_type = object.get_config_value(config, "support_type").and_then(|o| o.get_int().ok()).unwrap_or(SupportType::StNormalAuto as i32);
        let raft_expansion = object
            .get_config_value(config, "raft_first_layer_expansion")
            .and_then(|o| o.get_float().ok())
            .map(|v| v as f32)
            .unwrap_or(0.0);
        if enable_support && (support_type == SupportType::StNormalAuto as i32 || support_type == SupportType::StNormal as i32) {
            ap.brim_width = 6.0;
        } else if enable_support {
            // std::max(24.0f, raft_expansion): float, then widened to the double member
            ap.brim_width = f64::from(24.0f32.max(raft_expansion));
            ap.has_tree_support = true;
        }
        let bb = object.instance_convex_hull_bounding_box_of(instance, false);
        ap.height = bb.max.z - bb.min.z;
        ap.name = object.name.clone();
    }
    ap
}

/// ModelArrange.cpp:123-155 of `get_instance_arrange_poly`: the temperatures of the first of the item's `filaments` (1-based) and
/// the temperature type of all of them.
pub fn set_arrange_poly_temperatures(ap: &mut ArrangePolygon, config: &crate::print_config::config_def::DynamicPrintConfig, filaments: &[i32]) {
    use crate::config::ConfigOptionResolver;
    let first_extruder_id = filaments.first().copied().unwrap_or(1) - 1;
    let int_at = |key: &str, idx: i32| -> Option<i32> {
        let opt = config.option(key)?;
        let v = opt.as_vector_base()?.vserialize().ok()?;
        let s = v.get(idx.max(0) as usize).or_else(|| v.first())?;
        s.parse::<i32>().ok()
    };
    if config.option("curr_bed_type").is_some() {
        ap.bed_temp = 0;
        ap.first_bed_temp = 0;
        let bed = config.option("curr_bed_type").and_then(|o| o.get_int().ok()).unwrap_or(0);
        if let Some(v) = int_at(&crate::print_config::config_def::bed_temp_key_of_engine(bed, false), first_extruder_id) {
            ap.bed_temp = v;
        }
        if let Some(v) = int_at(&crate::print_config::config_def::bed_temp_key_of_engine(bed, true), first_extruder_id) {
            ap.first_bed_temp = v;
        }
    }
    if let Some(v) = int_at("nozzle_temperature", first_extruder_id) {
        ap.print_temp = v;
    }
    if let Some(v) = int_at("nozzle_temperature_initial_layer", first_extruder_id) {
        ap.first_print_temp = v;
    }
    if let Some(v) = int_at("temperature_vitrification", first_extruder_id) {
        ap.vitrify_temp = v;
    }
    // R1042 gate CLI_ARRANGE_FILAMENT_TEMP_TYPE (faithful): ModelArrange.cpp 146-155, the filament temperature type of
    // the item from its filaments' types (Print::get_filament_temp_type, then get_compatible_filament_type).
    if crate::faithful_gate("CLI_ARRANGE_FILAMENT_TEMP_TYPE") {
        let types = config
            .option("filament_type")
            .and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionStrings>())
            .map(|o| o.values.clone());
        if let Some(types) = types {
            let mut filament_temp_types = std::collections::BTreeSet::new();
            for &id in filaments {
                // ConfigOptionVector::get_at: the value at the index, the first one past the end
                let idx = (id - 1).max(0) as usize;
                let type_str = types.get(idx).or_else(|| types.first()).cloned().unwrap_or_default();
                let temp_type = if crate::faithful_gate("FILAMENT_TEMP_TYPE_RESOURCES") {
                    get_filament_temp_type(&type_str)
                } else {
                    crate::print::Print::get_filament_temp_type(&type_str)
                };
                filament_temp_types.insert(temp_type as i32);
            }
            ap.filament_temp_type = crate::print::Print::get_compatible_filament_type(&filament_temp_types);
        }
    }
}

/// ModelArrange.cpp:43
/// C++: Slic3r::arrangement::ArrangePolygon get_arrange_poly(const Model &model)
///
/// Pure-geometry portion of the per-model arrange polygon: rotate/translate
/// each instance's arrange polygon contour and accumulate the points, then take
/// the convex hull. The per-instance arrange polygons are supplied via the
/// `instance_polys` iterator (each item is the result of
/// `ModelInstance::get_arrange_polygon`), because that method lives in the
/// not-yet-ported `Model.cpp`.
pub fn get_arrange_poly<I>(instance_polys: I) -> ArrangePolygon
where
    I: IntoIterator<Item = ArrangePolygon>,
{
    // ModelArrange.cpp:45
    let mut ap = ArrangePolygon::default();
    // ModelArrange.cpp:46  C++: Points &apts = ap.poly.contour.points;
    // `apts` aliases `ap.poly.contour.points`; in Rust we operate on the field
    // directly so the per-iteration rotate/translate mutate the SAME accumulated
    // points (matching the C++ reference semantics exactly).
    // ModelArrange.cpp:47-48  for each instance arrange polygon
    for obj_ap in instance_polys {
        // ModelArrange.cpp:51  C++: ap.poly.contour.rotate(obj_ap.rotation);
        ap.poly.contour.rotate(obj_ap.rotation);
        // ModelArrange.cpp:52  C++: ap.poly.contour.translate(obj_ap.translation.x(), obj_ap.translation.y());
        ap.poly
            .contour
            .translate(Point::new(obj_ap.translation.x, obj_ap.translation.y));
        // ModelArrange.cpp:53  C++: const Points &pts = obj_ap.poly.contour.points;
        let pts = &obj_ap.poly.contour.points;
        // ModelArrange.cpp:54  C++: std::copy(pts.begin(), pts.end(), std::back_inserter(apts));
        ap.poly.contour.points.extend_from_slice(pts);
    }

    // ModelArrange.cpp:57  C++: apts = std::move(Geometry::convex_hull(apts).points);
    let apts: Points = convex_hull_points(std::mem::take(&mut ap.poly.contour.points)).points;
    // apts is ap.poly.contour.points in C++ (a reference); write the hull back.
    ap.poly.contour.points = apts;
    // ModelArrange.cpp:58
    ap
}

// Set up arrange polygon for a ModelInstance and Wipe tower
// ModelArrange.cpp:91
// C++: template<class T> arrangement::ArrangePolygon get_arrange_poly(T obj, const DynamicPrintConfig& config)
//
// `get_arrange_poly<T>` wires `obj.apply_arrange_result(t, rotation, itemid)`
// into the `ArrangePolygon::setter` closure. The `setter` field above provides
// exactly this capability; the concrete `T` (e.g. `PtrWrapper<ModelInstance>`)
// requires `ModelInstance::get_arrange_polygon` / `apply_arrange_result` which
// live in the not-yet-ported `Model.cpp`, so the generic shell is documented as
// blocked rather than stubbed. The line-for-line body is:
//   ArrangePolygon ap = obj.get_arrange_polygon(config);   // :94
//   ap.bed_idx = 0;                                        // :98
//   ap.setter = [obj](const ArrangePolygon& p) {           // :99
//       if (p.is_arranged()) {                             // :100
//           Vec2d t = p.translation.cast<double>();        // :101
//           T{ obj }.apply_arrange_result(t, p.rotation, p.itemid); // :106
//       }
//   };
//   return ap;                                             // :110

// ---------------------------------------------------------------------------
// BLOCKED symbols — every one of these is gated on the full C++
// `Model`/`ModelObject`/`ModelInstance`/`ModelVolume` class hierarchy, which is
// NOT ported into this crate. The Rust `model.rs` deliberately retains a
// divergent *simplified* shim (a single merged `mesh: TriangleMesh` per object,
// a `Instance { position, rotation_z, scale }` POD, and a small `ObjectConfig`)
// to keep the 3MF/STL/OBJ/AMF/SVG/STEP loaders working; its own module header
// states this rework "must not be done piecemeal without breaking those
// consumers". The 2026-06-12 config-hierarchy threading (Layer -> PrintObject ->
// Print, LayerRegion -> PrintRegion in print_object.rs) is independent of and
// does NOT supply the Model-side accessors below, so these stay blocked. None of
// the missing pieces is a wasm-unsafe native backend — they are pure not-yet-
// ported Model.cpp / Print.cpp symbols. Documented, never stubbed.
//
// * get_arrange_polys(const Model&, ModelInstancePtrs&)        ModelArrange.cpp:10
//     Needs ModelInstance::get_arrange_polygon(&ap) (Model.cpp:4129) and a real
//     ModelInstancePtrs collection of pointer-stable `ModelInstance*`; the Rust
//     `Instance` POD has none of get_arrange_polygon/apply_arrange_result.
//
// * get_arrange_poly(const Model&) full version              ModelArrange.cpp:43
//     The pure-geometry core (rotate/translate per-instance contour + convex
//     hull) is ported above as `get_arrange_poly<I>`; the per-instance source
//     `minst->get_arrange_polygon(&obj_ap)` needs Model.cpp:4129, which itself
//     pulls in Geometry::Transformation, ModelObject::convex_hull_2d, the
//     `ModelVolume volumes` collection (is_model_part/get_extruders), and the
//     static Model::extruderParamsMap — none present in the model.rs shim.
//
// * duplicate(Model&, ArrangePolygons&, VirtualBedFn)        ModelArrange.cpp:61
//     Needs ModelObject::add_instance(const ModelInstance&) (copy-ctor add),
//     ModelInstance::set_offset/get_offset (Vec3d offset, not the shim's POD),
//     unscale(Vec2crd)->Vec2d, to_3d, ModelObject::invalidate_bounding_box.
//
// * duplicate_objects(Model&, size_t)                        ModelArrange.cpp:79
//     Needs ModelObject::add_instance(const ModelInstance&) (copy-ctor add).
//
// * get_arrange_poly<T> generic + ModelInstance* spec.       ModelArrange.cpp:91/113
//     Needs PtrWrapper<ModelInstance> (ModelArrange.hpp:68) wrapping
//     ModelInstance::get_arrange_polygon/apply_arrange_result and the
//     `arrange_order` field (Model.cpp:4129/4189) — the setter-closure plumbing
//     for this already exists on ArrangePolygon::setter above, but the concrete
//     `T = PtrWrapper<ModelInstance>` cannot be built without those methods.
//
// * get_instance_arrange_poly(ModelInstance*, DynamicPrintConfig&) ModelArrange.cpp:119
//     Even the config-reading tail (curr_bed_type/nozzle_temperature/
//     temperature_vitrification/filament_type, get_bed_temp_key /
//     get_bed_temp_1st_layer_key in print_config.rs, Print::get_filament_temp_type
//     / get_compatible_filament_type which ARE ported in print.rs:1698/1786)
//     operates on an ArrangePolygon produced by PtrWrapper{instance}.
//     get_arrange_polygon and reads obj->instance_convex_hull_bounding_box
//     (Model.cpp:1604), obj->get_config_value (Model.hpp), support_type
//     (SupportType, ported in print_config.rs:3323). All of these hang off the
//     un-ported ModelInstance/ModelObject, so the whole function is blocked.
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Polygon;

    #[test]
    fn test_arrange_polygon_defaults() {
        let ap = ArrangePolygon::default();
        assert_eq!(ap.bed_idx, UNARRANGED);
        assert_eq!(ap.locked_plate, -1);
        assert_eq!(ap.filament_temp_type, -1);
        assert_eq!(ap.allowed_rotations, vec![0.0]);
        assert!(!ap.is_arranged());
    }

    #[test]
    fn test_apply_arrange_polys_bed_idx() {
        let mut polys: ArrangePolygons = vec![
            ArrangePolygon {
                bed_idx: 0,
                ..ArrangePolygon::default()
            },
            ArrangePolygon {
                bed_idx: 1,
                ..ArrangePolygon::default()
            },
        ];
        // bed_idx != 0 on the second poly => ret should be false.
        let mut model = crate::model::Model::new();
        let object = model.add_object_new();
        object.add_instance();
        object.add_instance();
        let ret = apply_arrange_polys(&mut polys, &mut model, &[(0, 0), (0, 1)], None);
        assert!(!ret);
    }

    #[test]
    fn test_get_arrange_poly_convex_hull() {
        // Two unit-ish square instance polygons; the convex hull of all points
        // should be returned in ap.poly.contour.points.
        let mut a = ArrangePolygon::default();
        a.poly.contour = Polygon::from(vec![
            Point::new(0, 0),
            Point::new(10, 0),
            Point::new(10, 10),
            Point::new(0, 10),
        ]);
        let result = get_arrange_poly(vec![a]);
        assert!(!result.poly.contour.points.is_empty());
    }
}

#[cfg(test)]
mod filament_temp_type_tests {
    use super::*;

    /// R1043 FILAMENT_TEMP_TYPE_RESOURCES: Print::get_filament_temp_type against the pin's
    /// (tests/data/filament_temp_type: gen.cpp run with the pinned BambuStudio resources and without a resources
    /// directory), 20 filament types each way; and the front end's lookup of the resources root from an executable
    /// two levels below the repository (as `target/<dir>/slicer_cli-rust`) and from a directory with none.
    #[test]
    fn filament_temp_types_match_the_pin_with_and_without_resources() {
        let manifest = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let repo = manifest.join("../..");
        let vectors = if crate::faithful_gate("PIN_7AFF212_VERSION") { "vectors.txt" } else { "vectors_pin_56a57d0.txt" };
        let text = std::fs::read_to_string(manifest.join("tests/data/filament_temp_type").join(vectors)).unwrap();
        // An existing directory two levels below the repository, as target/<dir> is for a job-check binary.
        let exe_dir = repo.join("crates").join("libslic3r");
        let found = engine_resources_root(&exe_dir).expect("a resources root two levels below the repository");
        assert_eq!(found, std::fs::canonicalize(repo.join("references/BambuStudio/resources")).unwrap());
        assert!(engine_resources_root(&std::env::temp_dir().join("no-such-dir").join("x")).is_none());
        let with = filament_temp_type_lists(Some(&found));
        let without = filament_temp_type_lists(None);
        let mut lists = &with;
        let mut checked = 0;
        for line in text.lines() {
            match line {
                "with" => lists = &with,
                "without" => lists = &without,
                _ => {
                    let (name, want) = line.split_once(' ').unwrap();
                    assert_eq!(filament_temp_type_in(lists, name) as i32, want.parse::<i32>().unwrap(), "{line}");
                    checked += 1;
                }
            }
        }
        assert_eq!(checked, 40);
    }
}
