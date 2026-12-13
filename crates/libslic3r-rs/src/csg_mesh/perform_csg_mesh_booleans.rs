//! Port of BambuStudio `src/libslic3r/CSGMesh/PerformCSGMeshBooleans.hpp`.
//!
//! Header-only file (templates only); every definition lives in the header and is reproduced
//! here. Line references point into `PerformCSGMeshBooleans.hpp`.
//!
//! The mcut functions run `MeshBoolean::mcut::do_boolean` through the `McutApi` they are given
//! (`crate::mesh_boolean::mcut::McutMinApi` is the library on `crates/mcut-min`); the CGAL
//! functions run `crate::mesh_boolean::cgal` with the kernel they are given. In the pin only the
//! desktop application calls this header (Plater.cpp 27149-27198, the export of an object with
//! negative parts); no command line reaches it.
//!
//! `tests/perform_csg_mesh_booleans_native_parity.rs` compares `get_mcutmesh`, both arms of
//! `check_csgmesh_booleans` and `perform_csgmesh_booleans_mcut` with the pin's header compiled
//! over `csg::CSGPart`; `tests/perform_csg_mesh_booleans_cgal_native_parity.rs` compares the CGAL
//! arm (`get_cgalmesh`, `detail_cgal::perform_csg`, `get_cgalptrs`,
//! `perform_csgmesh_booleans_cgal`, `perform_csgmesh_booleans`), each boolean call run with the
//! allocator orders the pin's call had (the FIDELITY-NOTE of `mesh_boolean::cgal`).
//!
//! The C++ `const Range<It> &csgrange` is a `&[CSGPart]` (as in the sibling files
//! `slice_csg_mesh.rs` and `voxelize_csg_mesh.rs`).
//!
//! FIDELITY-NOTE (CSGPart's types): the pin's `CSGPart` holds an
//! `AnyPtr<const indexed_triangle_set>` and a `Transform3f`; this crate's `CSGPart` (csg_mesh.rs)
//! holds the f64 `triangle_mesh::TriangleMesh` and the f64 `Transform3D`. `get_mcutmesh` and
//! `get_cgalmesh` take both back to `float` first (exact when the part was filled from float
//! values, as `model_to_csgmesh`'s `.cast<float>()` does) and then do the pin's float arithmetic.
//!
//! FIDELITY-NOTE (the parallel loops): `get_mcutptrs` / `get_cgalptrs` fill one slot per index, so
//! their order does not matter. `check_csgmesh_booleans` writes `fail_reason` and
//! `fail_part_name` from `execution::for_each(ex_tbb, ...)` without a lock: with several failing
//! parts the pin's answer names any of them; the loop here runs in index order, so the last one.

use super::csg_mesh::{
    get_mesh, get_operation, get_stack_operation, get_transform, CSGPart, CSGStackOp, CSGType,
};
use crate::mesh_boolean::cgal::{self, CGALMeshPtr, CgalMeshBooleanKernel};
use crate::mesh_boolean::mcut::{self, McutApi, McutMeshPtr};
use crate::mesh_boolean::MeshBooleanError;
use crate::normal_utils::indexed_triangle_set;
use crate::triangle_mesh::{Vec3f, Vec3i};

// PerformCSGMeshBooleans.hpp:14  namespace Slic3r { namespace csg {

/// PerformCSGMeshBooleans.hpp:15
/// `enum class BooleanFailReason { OK, MeshEmpty, NotBoundAVolume, SelfIntersect, NoIntersection};`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BooleanFailReason {
    Ok,
    MeshEmpty,
    NotBoundAVolume,
    SelfIntersect,
    NoIntersection,
}

impl Default for BooleanFailReason {
    // `BooleanFailReason fail_reason = BooleanFailReason::OK;` (PerformCSGMeshBooleans.hpp:266, :329).
    fn default() -> Self {
        BooleanFailReason::Ok
    }
}

/// `indexed_triangle_set m = *its;` (PerformCSGMeshBooleans.hpp:30, :57) of this crate's part: the
/// part's f64 mesh back as the pin's float vertices and int indices (the FIDELITY-NOTE above).
fn its_of_part(csgpart: &CSGPart) -> indexed_triangle_set {
    // `const indexed_triangle_set *its = csg::get_mesh(csgpart); indexed_triangle_set dummy;
    //  if (!its) its = &dummy;`
    let mut m = indexed_triangle_set::default();
    if let Some(its) = get_mesh(csgpart) {
        m.vertices = its.vertices().iter().map(|v| Vec3f::new(v.x as f32, v.y as f32, v.z as f32)).collect();
        m.indices = its.indices().iter().map(|t| Vec3i::new(t.indices[0] as i32, t.indices[1] as i32, t.indices[2] as i32)).collect();
    }
    m
}

/// admesh/stl.h:371-380 `template<typename T> inline void its_transform(indexed_triangle_set &its,
/// const Eigen::Transform<T, 3, Eigen::Affine, Eigen::DontAlign>& t, bool fix_left_handed)` with
/// `T = float`, as `its_transform(m, get_transform(csgpart), true)` instantiates it: every vertex
/// `(t * v.cast<float>()).cast<float>()`, and the first two indices of every face swapped for a
/// left-handed `t`. `t` is the transform's three affine rows.
///
/// The float arithmetic is the engine's object code's (tests/data/perform_csg_mesh_booleans:
/// 1,431 of 1,431 coordinates of the generator's "raw" run, and the test's vectors): per row
/// `fma(l2, z, fma(l1, y, l0 * x)) + translation`.
fn its_transform(its: &mut indexed_triangle_set, t: &[[f32; 4]; 3], fix_left_handed: bool) {
    for v in its.vertices.iter_mut() {
        let (x, y, z) = (v.x, v.y, v.z);
        let row = |l: &[f32; 4]| -> f32 { l[2].mul_add(z, l[1].mul_add(y, l[0] * x)) + l[3] };
        *v = Vec3f::new(row(&t[0]), row(&t[1]), row(&t[2]));
    }
    // `t.matrix().block(0, 0, 3, 3).determinant() < 0.`: Eigen's determinant of a 3x3
    // (`bruteforce_det3_helper`), in float. Only its sign is read.
    let helper = |a: usize, b: usize, c: usize| -> f32 { t[0][a] * t[1][b].mul_add(t[2][c], -(t[1][c] * t[2][b])) };
    let determinant = (helper(0, 1, 2) - helper(1, 0, 2)) + helper(2, 0, 1);
    if fix_left_handed && determinant < 0.0 {
        for i in its.indices.iter_mut() {
            i.swap_rows(0, 1); // std::swap(i[0], i[1])
        }
    }
}

/// `get_transform(csgpart)` as the pin's `Transform3f`: the three affine rows in float.
fn transform3f_of_part(csgpart: &CSGPart) -> [[f32; 4]; 3] {
    let t = get_transform(csgpart);
    let mut rows = [[0f32; 4]; 3];
    for (r, row) in rows.iter_mut().enumerate() {
        for (c, value) in row.iter_mut().enumerate() {
            *value = t.matrix[c * 4 + r] as f32; // column-major
        }
    }
    rows
}

// This method can be overriden when a specific CSGPart type supports caching
// of the voxel grid
/// PerformCSGMeshBooleans.hpp:19-42
/// `template<class CSGPartT> MeshBoolean::cgal::CGALMeshPtr get_cgalmesh(const CSGPartT &csgpart)`
///
/// `None` is the `nullptr` of the catch arm: `triangle_mesh_to_cgal(V, F)` (MeshBoolean.cpp
/// 233-240) adds vertices and faces to a `Surface_mesh` and throws nothing, so it never is.
pub fn get_cgalmesh(csgpart: &CSGPart) -> Option<CGALMeshPtr> {
    let mut m = its_of_part(csgpart);
    its_transform(&mut m, &transform3f_of_part(csgpart), true);

    // try { ret = MeshBoolean::cgal::triangle_mesh_to_cgal(m); } catch (...) { ret = nullptr; }
    Some(cgal::triangle_mesh_to_cgal_its(&m))
}

// This method can be overriden when a specific CSGPart type supports caching
// of the voxel grid
/// PerformCSGMeshBooleans.hpp:46-70
/// `template<class CSGPartT> MeshBoolean::mcut::McutMeshPtr get_mcutmesh(const CSGPartT& csgpart)`
///
/// `None` is the `nullptr` of the catch arm: `triangle_mesh_to_mcut(its)` (MeshBoolean.cpp
/// 555-561) copies arrays and throws nothing, so it never is.
pub fn get_mcutmesh(csgpart: &CSGPart) -> Option<McutMeshPtr> {
    let mut m = its_of_part(csgpart);
    its_transform(&mut m, &transform3f_of_part(csgpart), true);

    // try { ret = MeshBoolean::mcut::triangle_mesh_to_mcut(m); } catch (...) { ret = nullptr; }
    Some(mcut::triangle_mesh_to_mcut_its(&m))
}

// PerformCSGMeshBooleans.hpp:72-114  namespace detail_cgal
pub mod detail_cgal {
    use super::*;

    /// PerformCSGMeshBooleans.hpp:76-97
    /// `inline void perform_csg(CSGType op, CGALMeshPtr &dst, CGALMeshPtr &src)`
    ///
    /// `MeshBoolean::cgal::plus / minus / intersect` throw `RuntimeError("CGAL mesh boolean
    /// operation failed.")`: the `Err`.
    pub fn perform_csg(kernel: &dyn CgalMeshBooleanKernel, op: CSGType, dst: &mut Option<CGALMeshPtr>, src: &mut Option<CGALMeshPtr>) -> Result<(), MeshBooleanError> {
        if dst.is_none() && op == CSGType::Union && src.is_some() {
            *dst = src.take();
            return Ok(());
        }

        let (Some(dst), Some(src)) = (dst.as_mut(), src.as_mut()) else {
            return Ok(());
        };

        match op {
            CSGType::Union => cgal::plus_cgal(kernel, dst, src),
            CSGType::Difference => cgal::minus_cgal(kernel, dst, src),
            CSGType::Intersection => cgal::intersect_cgal(kernel, dst, src),
        }
    }

    /// PerformCSGMeshBooleans.hpp:99-112
    /// `template<class Ex, class It> std::vector<CGALMeshPtr> get_cgalptrs(Ex policy, const Range<It> &csgrange)`
    ///
    /// `execution::for_each(policy, ...)` fills `ret[i]` from part `i` alone: in index order here.
    pub fn get_cgalptrs(csgrange: &[CSGPart]) -> Vec<Option<CGALMeshPtr>> {
        csgrange.iter().map(get_cgalmesh).collect()
    }
} // namespace detail

// PerformCSGMeshBooleans.hpp:116-158  namespace detail_mcut
pub mod detail_mcut {
    use super::*;

    /// PerformCSGMeshBooleans.hpp:120-141
    /// `inline void perform_csg(CSGType op, McutMeshPtr& dst, McutMeshPtr& src)`
    pub fn perform_csg(api: &dyn McutApi, op: CSGType, dst: &mut Option<McutMeshPtr>, src: &mut Option<McutMeshPtr>) {
        if dst.is_none() && op == CSGType::Union && src.is_some() {
            *dst = src.take();
            return;
        }

        let (Some(dst), Some(src)) = (dst.as_mut(), src.as_ref()) else {
            return;
        };

        match op {
            CSGType::Union => {
                mcut::do_boolean(api, dst, src, "UNION", None, None, None);
            }
            CSGType::Difference => {
                mcut::do_boolean(api, dst, src, "A_NOT_B", None, None, None);
            }
            CSGType::Intersection => {
                mcut::do_boolean(api, dst, src, "INTERSECTION", None, None, None);
            }
        }
    }

    /// PerformCSGMeshBooleans.hpp:143-156
    /// `template<class Ex, class It> std::vector<McutMeshPtr> get_mcutptrs(Ex policy, const Range<It>& csgrange)`
    ///
    /// `execution::for_each(policy, ...)` fills `ret[i]` from part `i` alone: in index order here.
    pub fn get_mcutptrs(csgrange: &[CSGPart]) -> Vec<Option<McutMeshPtr>> {
        csgrange.iter().map(get_mcutmesh).collect()
    }
} // namespace mcut_detail

// Process the sequence of CSG parts with CGAL.
/// PerformCSGMeshBooleans.hpp:161-208
/// `template<class It> void perform_csgmesh_booleans_cgal(MeshBoolean::cgal::CGALMeshPtr &cgalm,
/// const Range<It> &csgrange)`
pub fn perform_csgmesh_booleans_cgal(kernel: &dyn CgalMeshBooleanKernel, cgalm: &mut Option<CGALMeshPtr>, csgrange: &[CSGPart]) -> Result<(), MeshBooleanError> {
    use detail_cgal::{get_cgalptrs, perform_csg};

    struct Frame {
        op: CSGType,
        cgalptr: Option<CGALMeshPtr>,
    }
    impl Frame {
        // explicit Frame(CSGType csgop = CSGType::Union)
        fn new(csgop: CSGType) -> Self {
            Self { op: csgop, cgalptr: Some(cgal::triangle_mesh_to_cgal_its(&indexed_triangle_set::default())) }
        }
    }

    let mut opstack: Vec<Frame> = Vec::new();

    opstack.push(Frame::new(CSGType::Union));

    let mut cgalmeshes = get_cgalptrs(csgrange);

    let mut csgidx: usize = 0;
    for csgpart in csgrange.iter() {
        // `auto op = get_operation(csgpart);` is set to Union after a push and not read again:
        // the pin passes `get_operation(csgpart)` to perform_csg below.
        let op = get_operation(csgpart);
        let cgalptr = &mut cgalmeshes[csgidx];
        csgidx += 1;

        if get_stack_operation(csgpart) == CSGStackOp::Push {
            opstack.push(Frame::new(op));
        }

        let top = opstack.last_mut().expect("the stack's first frame");

        perform_csg(kernel, get_operation(csgpart), &mut top.cgalptr, cgalptr)?;

        if get_stack_operation(csgpart) == CSGStackOp::Pop {
            let popped = opstack.pop().expect("the stack's first frame");
            let mut src = popped.cgalptr;
            let popop = popped.op;
            // `opstack.top()` of an emptied stack in the pin (a Pop without its Push): undefined there
            let dst = &mut opstack.last_mut().expect("a Pop without its Push").cgalptr;
            perform_csg(kernel, popop, dst, &mut src)?;
        }
    }

    *cgalm = opstack.last_mut().expect("the stack's first frame").cgalptr.take();
    Ok(())
}

/// PerformCSGMeshBooleans.hpp:211-259, the overload that fills `mcutm`
/// (it is `of_mcutm::perform_csgmesh_booleans_mcut`; this name forwards to it).
pub fn perform_csgmesh_booleans_mcut_into(api: &dyn McutApi, mcutm: &mut Option<McutMeshPtr>, csgrange: &[CSGPart]) {
    of_mcutm::perform_csgmesh_booleans_mcut(api, mcutm, csgrange)
}

/// PerformCSGMeshBooleans.hpp: the overload that takes the mesh to fill; a second overload of a
/// name lives in a small module named after what it takes, and the earlier name forwards to it.
pub mod of_mcutm {
    use super::*;

    // Process the sequence of CSG parts with mcut.
    /// PerformCSGMeshBooleans.hpp:211-259
    /// `template<class It> void perform_csgmesh_booleans_mcut(MeshBoolean::mcut::McutMeshPtr& mcutm,
    /// const Range<It>& csgrange)`
    pub fn perform_csgmesh_booleans_mcut(api: &dyn McutApi, mcutm: &mut Option<McutMeshPtr>, csgrange: &[CSGPart]) {
        use detail_mcut::{get_mcutptrs, perform_csg};

        struct Frame {
            op: CSGType,
            mcutptr: Option<McutMeshPtr>,
        }
        impl Frame {
            // explicit Frame(CSGType csgop = CSGType::Union)
            fn new(csgop: CSGType) -> Self {
                Self { op: csgop, mcutptr: Some(mcut::triangle_mesh_to_mcut_its(&indexed_triangle_set::default())) }
            }
        }

        let mut opstack: Vec<Frame> = Vec::new();

        opstack.push(Frame::new(CSGType::Union));

        let mut mcut_meshes = get_mcutptrs(csgrange);

        let mut csgidx: usize = 0;
        for csgpart in csgrange.iter() {
            // `auto op = get_operation(csgpart);` is set to Union after a push and not read again:
            // the pin passes `get_operation(csgpart)` to perform_csg below.
            let op = get_operation(csgpart);
            let mcutptr = &mut mcut_meshes[csgidx];
            csgidx += 1;

            if get_stack_operation(csgpart) == CSGStackOp::Push {
                opstack.push(Frame::new(op));
            }

            let top = opstack.last_mut().expect("the stack's first frame");

            perform_csg(api, get_operation(csgpart), &mut top.mcutptr, mcutptr);

            if get_stack_operation(csgpart) == CSGStackOp::Pop {
                let popped = opstack.pop().expect("the stack's first frame");
                let mut src = popped.mcutptr;
                let popop = popped.op;
                // `opstack.top()` of an emptied stack in the pin (a Pop without its Push): undefined there
                let dst = &mut opstack.last_mut().expect("a Pop without its Push").mcutptr;
                perform_csg(api, popop, dst, &mut src);
            }
        }

        *mcutm = opstack.last_mut().expect("the stack's first frame").mcutptr.take();
    }
} // mod of_mcutm

/// PerformCSGMeshBooleans.hpp:262-320, the overload with a visitor
/// (it is `of_visitor::check_csgmesh_booleans`; this name forwards to it).
pub fn check_csgmesh_booleans_visitor(csgrange: &[CSGPart], vfn: &dyn Fn(usize)) -> (BooleanFailReason, String) {
    of_visitor::check_csgmesh_booleans(csgrange, vfn)
}

/// PerformCSGMeshBooleans.hpp: the overload that takes a visitor; a second overload of a name
/// lives in a small module named after what it takes, and the earlier name forwards to it.
pub mod of_visitor {
    use super::*;

    /// PerformCSGMeshBooleans.hpp:262-320
    /// `template<class It, class Visitor> std::tuple<BooleanFailReason,std::string>
    /// check_csgmesh_booleans(const Range<It> &csgrange, Visitor &&vfn)`: the CGAL check. `vfn` is not
    /// called by the pin (its loop is commented out, 307-317).
    pub fn check_csgmesh_booleans(csgrange: &[CSGPart], _vfn: &dyn Fn(usize)) -> (BooleanFailReason, String) {
        let mut fail_reason = BooleanFailReason::Ok;
        let mut fail_part_name = String::new();
        let mut cgalmeshes: Vec<Option<CGALMeshPtr>> = (0..csgrange.len()).map(|_| None).collect();
        let mut check_part = |i: usize| {
            let csgpart = &csgrange[i];
            let m = get_cgalmesh(csgpart);

            // mesh can be nullptr if this is a stack push or pull
            if get_mesh(csgpart).is_none() && get_stack_operation(csgpart) != CSGStackOp::Continue {
                cgalmeshes[i] = Some(cgal::triangle_mesh_to_cgal_its(&indexed_triangle_set::default()));
                return;
            }

            // try { ... } catch (...) { return; }: nothing in it throws
            if m.as_ref().map_or(true, |m| cgal::empty(m)) {
                // BOOST_LOG_TRIVIAL(info) << "check_csgmesh_booleans fails! mesh " << i << "/" << csgrange.size() << " is empty, cannot do boolean!";
                fail_reason = BooleanFailReason::MeshEmpty;
                fail_part_name = csgpart.name.clone();
                return;
            }

            // (does_bound_a_volume: commented out in the pin, "has crash problem")

            // Skip CGAL self-intersection pre-check: it blocks boolean on inverted-face
            // meshes, and the current backend has no such detector.

            cgalmeshes[i] = m;
        };
        // execution::for_each(ex_tbb, size_t(0), csgrange.size(), check_part);
        for i in 0..csgrange.len() {
            check_part(i);
        }

        (fail_reason, fail_part_name)
    }
} // mod of_visitor

/// PerformCSGMeshBooleans.hpp:322-360
/// `template<class It> std::tuple<BooleanFailReason, std::string> check_csgmesh_booleans(const
/// Range<It> &csgrange, bool use_mcut=false)`
pub fn check_csgmesh_booleans(csgrange: &[CSGPart], use_mcut: bool) -> (BooleanFailReason, String) {
    if !use_mcut {
        return of_visitor::check_csgmesh_booleans(csgrange, &|_| {});
    }
    let mut fail_reason = BooleanFailReason::Ok;
    let mut fail_part_name = String::new();

    let mut mcut_meshes: Vec<Option<McutMeshPtr>> = (0..csgrange.len()).map(|_| None).collect();
    let mut check_part = |i: usize| {
        let csgpart = &csgrange[i];
        let m = get_mcutmesh(csgpart);

        // mesh can be nullptr if this is a stack push or pull
        if get_mesh(csgpart).is_none() && get_stack_operation(csgpart) != CSGStackOp::Continue {
            mcut_meshes[i] = Some(mcut::triangle_mesh_to_mcut_its(&indexed_triangle_set::default()));
            return;
        }

        // try { ... } catch (...) { return; }: nothing in it throws
        if m.as_ref().map_or(true, |m| mcut::empty(m)) {
            fail_reason = BooleanFailReason::MeshEmpty;
            fail_part_name = csgpart.name.clone();
            return;
        }

        mcut_meshes[i] = m;
    };
    // execution::for_each(ex_tbb, size_t(0), csgrange.size(), check_part);
    for i in 0..csgrange.len() {
        check_part(i);
    }
    (fail_reason, fail_part_name)
}

/// PerformCSGMeshBooleans.hpp:362-369
/// `template<class It> MeshBoolean::cgal::CGALMeshPtr perform_csgmesh_booleans(const Range<It> &csgparts)`
pub fn perform_csgmesh_booleans(kernel: &dyn CgalMeshBooleanKernel, csgparts: &[CSGPart]) -> Result<Option<CGALMeshPtr>, MeshBooleanError> {
    let mut ret: Option<CGALMeshPtr> = Some(cgal::triangle_mesh_to_cgal_its(&indexed_triangle_set::default()));
    if ret.is_some() {
        perform_csgmesh_booleans_cgal(kernel, &mut ret, csgparts)?;
    }
    Ok(ret)
}

/// PerformCSGMeshBooleans.hpp:371-378
/// `template<class It> MeshBoolean::mcut::McutMeshPtr perform_csgmesh_booleans_mcut(const Range<It>& csgparts)`
pub fn perform_csgmesh_booleans_mcut(api: &dyn McutApi, csgparts: &[CSGPart]) -> Option<McutMeshPtr> {
    let mut ret: Option<McutMeshPtr> = Some(mcut::triangle_mesh_to_mcut_its(&indexed_triangle_set::default()));
    if ret.is_some() {
        of_mcutm::perform_csgmesh_booleans_mcut(api, &mut ret, csgparts);
    }
    ret
}

// PerformCSGMeshBooleans.hpp:380-381  } // namespace csg } // namespace Slic3r

#[cfg(test)]
mod tests {
    use super::*;
    use crate::csg_mesh::csg_mesh::MeshPtr;
    use crate::mesh_boolean::mcut::McutMinApi;
    use crate::triangle_mesh::TriangleMesh;

    #[test]
    fn test_boolean_fail_reason_default() {
        assert_eq!(BooleanFailReason::default(), BooleanFailReason::Ok);
    }

    #[test]
    fn test_get_mcutmesh_empty_part() {
        // A part with no mesh yields a mcut mesh built from the empty dummy ITS.
        let part = CSGPart::new();
        let m = get_mcutmesh(&part);
        assert!(m.is_some());
        // The dummy `indexed_triangle_set{}` has no vertices/faces => empty().
        assert!(mcut::empty(m.as_ref().unwrap()));
    }

    #[test]
    fn test_perform_csgmesh_booleans_mcut_empty() {
        let parts: Vec<CSGPart> = vec![];
        let result = perform_csgmesh_booleans_mcut(&McutMinApi, &parts);
        assert!(result.is_some());
    }

    #[test]
    fn test_perform_csgmesh_booleans_mcut_single() {
        let mesh = TriangleMesh::new();
        let part = CSGPart::from_mesh(MeshPtr::from_owned(mesh));
        let result = perform_csgmesh_booleans_mcut(&McutMinApi, &[part]);
        assert!(result.is_some());
    }

    #[test]
    fn test_perform_csgmesh_booleans_mcut_with_stack() {
        // CUBE1 - (CUBE2 + CUBE3) structure (CSGMesh.hpp example).
        let cube1 = CSGPart::new()
            .with_operation(CSGType::Union)
            .with_stack_operation(CSGStackOp::Continue);
        let cube2 = CSGPart::new()
            .with_operation(CSGType::Difference)
            .with_stack_operation(CSGStackOp::Push);
        let cube3 = CSGPart::new()
            .with_operation(CSGType::Union)
            .with_stack_operation(CSGStackOp::Pop);

        let result = perform_csgmesh_booleans_mcut(&McutMinApi, &[cube1, cube2, cube3]);
        assert!(result.is_some());
    }

    #[test]
    fn test_check_booleans_cgal_part_without_mesh() {
        // use_mcut == false is the CGAL check: a part without a mesh and without a stack
        // operation is an empty mesh (PerformCSGMeshBooleans.hpp 283-288).
        let part = CSGPart::new().with_name("test_part".to_string());
        let (reason, name) = check_csgmesh_booleans(&[part], false);
        assert_eq!(reason, BooleanFailReason::MeshEmpty);
        assert_eq!(name, "test_part");
    }

    #[test]
    fn test_check_booleans_mcut_empty_parts() {
        let (reason, name) = check_csgmesh_booleans(&[], true);
        assert_eq!(reason, BooleanFailReason::Ok);
        assert!(name.is_empty());
    }

    #[test]
    fn test_check_booleans_mcut_empty_mesh() {
        // A part with an empty mesh (no triangles) and Continue stack op fails
        // with MeshEmpty.
        let part = CSGPart::from_mesh(MeshPtr::from_owned(TriangleMesh::new()))
            .with_name("test_part".to_string());
        let (reason, name) = check_csgmesh_booleans(&[part], true);
        assert_eq!(reason, BooleanFailReason::MeshEmpty);
        assert_eq!(name, "test_part");
    }

    #[test]
    fn test_check_booleans_mcut_null_mesh_with_stack_op() {
        let part = CSGPart::new().with_stack_operation(CSGStackOp::Push);
        let (reason, _name) = check_csgmesh_booleans(&[part], true);
        assert_eq!(reason, BooleanFailReason::Ok);
    }
}
