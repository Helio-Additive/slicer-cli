//! CGAL/Surface_mesh/Surface_mesh.h and CGAL/Surface_mesh/Properties.h (with the Euler `add_face`
//! of CGAL/boost/graph/Euler_operations.h and the walks of CGAL/boost/graph/helpers.h and
//! iterator.h): `CGAL::Surface_mesh<Epick::Point_3>`, the halfedge mesh libslic3r's TextureToColor,
//! MeshBoolean and CutSurface units build. The line numbers cited are those of the CGAL 5.4
//! headers the pin builds.
//!
//! One port since R1040: the one libslic3r's `cut_surface.rs` carried (written from 5.4: the
//! properties by name in `Property_container`s, the removal flags with their free lists, the
//! garbage collection) moved here, and the members the earlier port of this file had (written from
//! 6.1.1 over fixed arrays, R1037-R1039) are kept by name on it: the per-element `is_valid`
//! (`is_valid_v`, `is_valid_h`, `is_valid_e`, `is_valid_f`), `has_valid_index_*`, `is_removed_*`,
//! `halfedge_v` / `_f` / `_e`, `set_halfedge_v` / `_f`, `halfedge_vv`, `is_border_h` / `_e`, each
//! the CGAL member of that name for one index type. libslic3r's `texture_to_color::cgal_utils`
//! re-exports the type as `CGALMesh` (CgalUtils.hpp:18) and `cut_surface` as its module
//! `surface_mesh` (`CutMesh`, CutSurface.cpp:73).
//!
//! Indices, the numbering of halfedges (`2*e` and `2*e+1`), the properties by name, the removal
//! flags with their free lists and the garbage collection are those of CGAL. A `Property_map` is a
//! handle on an array the mesh shares with it (CGAL: a pointer to a `Property_array` the container
//! owns), so a visitor can write a property of a mesh while the mesh is being refined, as in C++.
//! `Surface_mesh::join` and the I/O are not here: no libslic3r unit the crate serves calls them.
//!
//! The per-element `is_valid` (5.4:1531-1600) has no `has_valid_index` pre-test in 5.4 (an index
//! past the arrays reads out of bounds, undefined behaviour); the port keeps 6.1.1's test there and
//! answers false. For every index in range the two agree.

#![allow(non_camel_case_types, non_snake_case, clippy::len_without_is_empty)]

use std::any::Any;
use std::cell::RefCell;
use std::marker::PhantomData;
use std::rc::Rc;

/// Surface_mesh.h:62 `typedef boost::uint32_t size_type;`
pub type size_type = u32;
/// `EpicKernel::Point_3`: three doubles
pub type Point_3 = [f64; 3];
/// `Kernel::Vector_3`: three doubles
pub type Vector_3 = [f64; 3];
/// `(std::numeric_limits<size_type>::max)()`: the index of a null descriptor
pub const SM_NULL: size_type = u32::MAX;

// Surface_mesh.h:58-88 `class SM_Index<T>` and the three classes derived from it
macro_rules! sm_index {
    ($name:ident) => {
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub size_type);
        impl $name {
            /// `explicit SM_Index(size_type _idx)`
            pub fn new(idx: size_type) -> Self {
                $name(idx)
            }
            /// `SM_Index()`: the null descriptor
            pub fn null() -> Self {
                $name(SM_NULL)
            }
            /// `SM_Index::reset()`
            pub fn reset(&mut self) {
                self.0 = SM_NULL;
            }
            /// `SM_Index::is_valid()`
            pub fn is_valid(&self) -> bool {
                self.0 != SM_NULL
            }
            /// `SM_Index::idx()`
            pub fn idx(&self) -> size_type {
                self.0
            }
        }
        impl Default for $name {
            fn default() -> Self {
                Self::null()
            }
        }
    };
}
sm_index!(SM_Vertex_index);
sm_index!(SM_Halfedge_index);
sm_index!(SM_Face_index);

/// Surface_mesh.h:232-290 `class SM_Edge_index`: it keeps the halfedge it was made from; its
/// index, and what `==` and `<` compare, is that halfedge's index halved.
#[derive(Debug, Clone, Copy)]
pub struct SM_Edge_index {
    halfedge_: SM_Halfedge_index,
}

impl SM_Edge_index {
    /// `SM_Edge_index()`
    pub fn null() -> Self {
        SM_Edge_index { halfedge_: SM_Halfedge_index::null() }
    }
    /// `explicit SM_Edge_index(size_type idx) : halfedge_(idx * 2)`
    pub fn new(idx: size_type) -> Self {
        SM_Edge_index { halfedge_: SM_Halfedge_index(idx.wrapping_mul(2)) }
    }
    /// `explicit SM_Edge_index(SM_Halfedge_index he)`
    pub fn from_halfedge(he: SM_Halfedge_index) -> Self {
        SM_Edge_index { halfedge_: he }
    }
    /// `SM_Edge_index::halfedge()`
    pub fn halfedge(&self) -> SM_Halfedge_index {
        self.halfedge_
    }
    /// `SM_Edge_index::idx()`: `(size_type)halfedge_ / 2`
    pub fn idx(&self) -> size_type {
        self.halfedge_.0 / 2
    }
    /// `SM_Edge_index::reset()`
    pub fn reset(&mut self) {
        self.halfedge_.reset();
    }
    /// `SM_Edge_index::is_valid()`
    pub fn is_valid(&self) -> bool {
        self.halfedge_.is_valid()
    }
}
impl Default for SM_Edge_index {
    fn default() -> Self {
        Self::null()
    }
}
impl PartialEq for SM_Edge_index {
    fn eq(&self, other: &Self) -> bool {
        self.idx() == other.idx()
    }
}
impl Eq for SM_Edge_index {}
impl PartialOrd for SM_Edge_index {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}
impl std::hash::Hash for SM_Edge_index {
    /// `boost::hash<SM_Edge_index>` / `hash_value` (Surface_mesh.h:2865-2870 in 5.4: the index): consistent
    /// with `==`, which compares the halfedge index halved
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.idx().hash(state)
    }
}
impl Ord for SM_Edge_index {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.idx().cmp(&other.idx())
    }
}

/// Surface_mesh.h:474-478 `struct Vertex_connectivity`
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Vertex_connectivity {
    /// an incoming halfedge per vertex (it will be a border halfedge for border vertices)
    pub halfedge_: SM_Halfedge_index,
}

/// Surface_mesh.h:483-493 `struct Halfedge_connectivity`
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Halfedge_connectivity {
    /// face incident to halfedge
    pub face_: SM_Face_index,
    /// vertex the halfedge points to
    pub vertex_: SM_Vertex_index,
    /// next halfedge within a face (or along a border)
    pub next_halfedge_: SM_Halfedge_index,
    /// previous halfedge within a face (or along a border)
    pub prev_halfedge_: SM_Halfedge_index,
}

/// Surface_mesh.h:498-502 `struct Face_connectivity`
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Face_connectivity {
    /// a halfedge that is part of the face
    pub halfedge_: SM_Halfedge_index,
}

// -----------------------------------------------------------------------
// Properties.h
// -----------------------------------------------------------------------

/// Properties.h:37-87 `class Base_property_array`
trait Base_property_array {
    fn name(&self) -> &str;
    fn reserve(&self, n: usize);
    fn resize(&self, n: usize);
    fn shrink_to_fit(&self);
    fn push_back(&self);
    fn reset(&self, idx: usize);
    fn swap(&self, i0: usize, i1: usize);
    /// `clone()`: a deep copy of the array
    fn clone_array(&self) -> Rc<dyn Base_property_array>;
    fn as_any_rc(self: Rc<Self>) -> Rc<dyn Any>;
    /// the address of the array, what `Property_container::remove` compares
    fn address(&self) -> *const ();
}

/// Properties.h:96-213 `class Property_array<T>`: the values `data_` and the default `value_`
pub struct Property_array<T> {
    name_: String,
    data_: RefCell<Vec<T>>,
    value_: T,
}

impl<T: Clone + 'static> Base_property_array for Property_array<T> {
    fn name(&self) -> &str {
        &self.name_
    }
    // Properties.h:112-115
    fn reserve(&self, n: usize) {
        let mut d = self.data_.borrow_mut();
        let len = d.len();
        if n > len {
            d.reserve(n - len);
        }
    }
    // Properties.h:117-120 `data_.resize(n, value_)`
    fn resize(&self, n: usize) {
        self.data_.borrow_mut().resize(n, self.value_.clone());
    }
    // Properties.h:158-161
    fn shrink_to_fit(&self) {
        self.data_.borrow_mut().shrink_to_fit();
    }
    // Properties.h:122-125 `data_.push_back(value_)`
    fn push_back(&self) {
        self.data_.borrow_mut().push(self.value_.clone());
    }
    // Properties.h:127-130 `data_[idx] = value_`
    fn reset(&self, idx: usize) {
        self.data_.borrow_mut()[idx] = self.value_.clone();
    }
    // Properties.h:163-168
    fn swap(&self, i0: usize, i1: usize) {
        self.data_.borrow_mut().swap(i0, i1);
    }
    // Properties.h:170-175
    fn clone_array(&self) -> Rc<dyn Base_property_array> {
        Rc::new(Property_array { name_: self.name_.clone(), data_: RefCell::new(self.data_.borrow().clone()), value_: self.value_.clone() })
    }
    fn as_any_rc(self: Rc<Self>) -> Rc<dyn Any> {
        self
    }
    fn address(&self) -> *const () {
        self as *const Self as *const ()
    }
}

/// The index types a property is keyed by (`Property_selector<I>`, Surface_mesh.h:1901-1943)
pub trait SM_Key: Copy {
    /// `(size_type)i`: the position in the arrays
    fn index(self) -> usize;
    fn container(m: &Surface_mesh) -> &Property_container;
    fn container_mut(m: &mut Surface_mesh) -> &mut Property_container;
}
impl SM_Key for SM_Vertex_index {
    fn index(self) -> usize {
        self.0 as usize
    }
    fn container(m: &Surface_mesh) -> &Property_container {
        &m.vprops_
    }
    fn container_mut(m: &mut Surface_mesh) -> &mut Property_container {
        &mut m.vprops_
    }
}
impl SM_Key for SM_Halfedge_index {
    fn index(self) -> usize {
        self.0 as usize
    }
    fn container(m: &Surface_mesh) -> &Property_container {
        &m.hprops_
    }
    fn container_mut(m: &mut Surface_mesh) -> &mut Property_container {
        &mut m.hprops_
    }
}
impl SM_Key for SM_Edge_index {
    fn index(self) -> usize {
        self.idx() as usize
    }
    fn container(m: &Surface_mesh) -> &Property_container {
        &m.eprops_
    }
    fn container_mut(m: &mut Surface_mesh) -> &mut Property_container {
        &mut m.eprops_
    }
}
impl SM_Key for SM_Face_index {
    fn index(self) -> usize {
        self.0 as usize
    }
    fn container(m: &Surface_mesh) -> &Property_container {
        &m.fprops_
    }
    fn container_mut(m: &mut Surface_mesh) -> &mut Property_container {
        &mut m.fprops_
    }
}

/// Properties.h:496-600 `class Property_map_base<I, T, ...>` / Surface_mesh.h `Property_map<I, T>`:
/// a handle on a `Property_array<T>`. A default one refers to no array (`parray_ == nullptr`).
pub struct Property_map<I, T> {
    parray_: Option<Rc<Property_array<T>>>,
    _key: PhantomData<I>,
}

impl<I, T> Clone for Property_map<I, T> {
    fn clone(&self) -> Self {
        Property_map { parray_: self.parray_.clone(), _key: PhantomData }
    }
}
impl<I, T> Default for Property_map<I, T> {
    fn default() -> Self {
        Property_map { parray_: None, _key: PhantomData }
    }
}

impl<I: SM_Key, T: Clone + 'static> Property_map<I, T> {
    fn array(&self) -> &Rc<Property_array<T>> {
        self.parray_.as_ref().expect("Property_map: no property array (parray_ == nullptr)")
    }
    /// `Property_map_base::reset()`
    pub fn reset(&mut self) {
        self.parray_ = None;
    }
    /// `operator bool`: whether the handle refers to an array
    pub fn is_valid(&self) -> bool {
        self.parray_.is_some()
    }
    /// `operator[](const I& i) const`: the value of `i`
    pub fn get(&self, i: I) -> T {
        self.array().data_.borrow()[i.index()].clone()
    }
    /// `operator[](const I& i) = value`
    pub fn set(&self, i: I, value: T) {
        self.array().data_.borrow_mut()[i.index()] = value;
    }
    /// the number of values (`end() - begin()`)
    pub fn len(&self) -> usize {
        self.array().data_.borrow().len()
    }
    /// `begin()`..`end()`: a copy of the values of every index, removed ones included
    pub fn to_vec(&self) -> Vec<T> {
        self.array().data_.borrow().clone()
    }
    /// the value at a position of the array (`*(begin() + pos)`)
    pub fn get_at(&self, pos: usize) -> T {
        self.array().data_.borrow()[pos].clone()
    }
    /// `*(begin() + pos) = value`
    pub fn set_at(&self, pos: usize, value: T) {
        self.array().data_.borrow_mut()[pos] = value;
    }
}

/// Properties.h:231-491 `class Property_container<Ref_class, Key>`
#[derive(Default)]
pub struct Property_container {
    parrays_: Vec<Rc<dyn Base_property_array>>,
    size_: usize,
    capacity_: usize,
}

impl Clone for Property_container {
    // Properties.h:246-258 `operator=`: performs deep copy of property arrays
    fn clone(&self) -> Self {
        Property_container { parrays_: self.parrays_.iter().map(|a| a.clone_array()).collect(), size_: self.size_, capacity_: self.capacity_ }
    }
}

impl Property_container {
    // Properties.h:302-305
    pub fn size(&self) -> usize {
        self.size_
    }
    pub fn capacity(&self) -> usize {
        self.capacity_
    }
    pub fn n_properties(&self) -> usize {
        self.parrays_.len()
    }
    // Properties.h:311-317
    pub fn properties(&self) -> Vec<String> {
        self.parrays_.iter().map(|a| a.name().to_string()).collect()
    }

    // Properties.h:324-336 `get<T>(name, i)`: the array `i` when it has this name and this type
    fn get_at<I: SM_Key, T: Clone + 'static>(&self, name: &str, i: usize) -> (Property_map<I, T>, bool) {
        if self.parrays_[i].name() == name {
            if let Ok(array) = self.parrays_[i].clone().as_any_rc().downcast::<Property_array<T>>() {
                return (Property_map { parray_: Some(array), _key: PhantomData }, true);
            }
        }
        (Property_map::default(), false)
    }

    // Properties.h:338-360 `add<T>(name, t)`
    pub fn add<I: SM_Key, T: Clone + 'static>(&mut self, name: &str, t: T) -> (Property_map<I, T>, bool) {
        for i in 0..self.parrays_.len() {
            let mut out = self.get_at::<I, T>(name, i);
            if out.1 {
                out.1 = false;
                return out;
            }
        }
        // otherwise add the property
        let p = Rc::new(Property_array { name_: name.to_string(), data_: RefCell::new(Vec::new()), value_: t });
        p.reserve(self.capacity_);
        p.resize(self.size_);
        self.parrays_.push(p.clone());
        (Property_map { parray_: Some(p), _key: PhantomData }, true)
    }

    // Properties.h:363-376 `get<T>(name)`
    pub fn get<I: SM_Key, T: Clone + 'static>(&self, name: &str) -> (Property_map<I, T>, bool) {
        for i in 0..self.parrays_.len() {
            let out = self.get_at::<I, T>(name, i);
            if out.1 {
                return out;
            }
        }
        (Property_map::default(), false)
    }

    // Properties.h:403-420 `remove<T>(h)`
    pub fn remove<I: SM_Key, T: Clone + 'static>(&mut self, h: &mut Property_map<I, T>) -> bool {
        let Some(target) = h.parray_.as_ref().map(|a| Rc::as_ptr(a) as *const ()) else {
            return false;
        };
        for it in 0..self.parrays_.len() {
            if self.parrays_[it].address() == target {
                self.parrays_.remove(it);
                h.reset();
                return true;
            }
        }
        false
    }

    // Properties.h:424-430 `clear()`: delete all properties
    pub fn clear(&mut self) {
        self.parrays_.clear();
        self.size_ = 0;
    }
    // Properties.h:434-439
    pub fn reserve(&mut self, n: usize) {
        for a in &self.parrays_ {
            a.reserve(n);
        }
        self.capacity_ = n.max(self.capacity_);
    }
    // Properties.h:442-447
    pub fn resize(&mut self, n: usize) {
        for a in &self.parrays_ {
            a.resize(n);
        }
        self.size_ = n;
    }
    // Properties.h:450-457: deletes every property past the first `n`
    pub fn resize_property_array(&mut self, n: usize) {
        if self.parrays_.len() <= n {
            return;
        }
        self.parrays_.truncate(n);
    }
    // Properties.h:460-465
    pub fn shrink_to_fit(&mut self) {
        for a in &self.parrays_ {
            a.shrink_to_fit();
        }
        self.capacity_ = self.size_;
    }
    // Properties.h:468-474
    pub fn push_back(&mut self) {
        for a in &self.parrays_ {
            a.push_back();
        }
        self.size_ += 1;
        self.capacity_ = self.size_.max(self.capacity_);
    }
    // Properties.h:477-481
    pub fn reset(&mut self, idx: usize) {
        for a in &self.parrays_ {
            a.reset(idx);
        }
    }
    // Properties.h:484-488
    pub fn swap(&self, i0: usize, i1: usize) {
        for a in &self.parrays_ {
            a.swap(i0, i1);
        }
    }
}

/// The descriptors `Surface_mesh::halfedge` takes: a vertex (its incoming halfedge), a face
/// (a halfedge of it) or an edge (the halfedge it was made from)
pub trait Has_halfedge: Copy {
    fn halfedge_of(self, m: &Surface_mesh) -> SM_Halfedge_index;
    fn set_halfedge_of(self, m: &Surface_mesh, h: SM_Halfedge_index);
}
impl Has_halfedge for SM_Vertex_index {
    // Surface_mesh.h:1670-1673
    fn halfedge_of(self, m: &Surface_mesh) -> SM_Halfedge_index {
        m.vconn_.get(self).halfedge_
    }
    // Surface_mesh.h:1676-1679
    fn set_halfedge_of(self, m: &Surface_mesh, h: SM_Halfedge_index) {
        m.vconn_.set(self, Vertex_connectivity { halfedge_: h });
    }
}
impl Has_halfedge for SM_Face_index {
    // Surface_mesh.h:1683-1686
    fn halfedge_of(self, m: &Surface_mesh) -> SM_Halfedge_index {
        m.fconn_.get(self).halfedge_
    }
    // Surface_mesh.h:1689-1692
    fn set_halfedge_of(self, m: &Surface_mesh, h: SM_Halfedge_index) {
        m.fconn_.set(self, Face_connectivity { halfedge_: h });
    }
}
impl Has_halfedge for SM_Edge_index {
    // Surface_mesh.h:1763-1766
    fn halfedge_of(self, _m: &Surface_mesh) -> SM_Halfedge_index {
        self.halfedge()
    }
    fn set_halfedge_of(self, _m: &Surface_mesh, _h: SM_Halfedge_index) {
        unreachable!("Surface_mesh has no set_halfedge(Edge_index, Halfedge_index)")
    }
}

/// The descriptors `Surface_mesh::is_removed` and `has_valid_index` take
pub trait Removable: Copy {
    fn is_removed_in(self, m: &Surface_mesh) -> bool;
    fn has_valid_index_in(self, m: &Surface_mesh) -> bool;
}
impl Removable for SM_Vertex_index {
    // Surface_mesh.h:1311-1314
    fn is_removed_in(self, m: &Surface_mesh) -> bool {
        m.vremoved_.get(self)
    }
    // Surface_mesh.h:1385-1388
    fn has_valid_index_in(self, m: &Surface_mesh) -> bool {
        self.0 < m.num_vertices()
    }
}
impl Removable for SM_Halfedge_index {
    // Surface_mesh.h:1317-1320
    fn is_removed_in(self, m: &Surface_mesh) -> bool {
        m.eremoved_.get(m.edge(self))
    }
    // Surface_mesh.h:1391-1394
    fn has_valid_index_in(self, m: &Surface_mesh) -> bool {
        self.0 < m.num_halfedges()
    }
}
impl Removable for SM_Edge_index {
    // Surface_mesh.h:1323-1326
    fn is_removed_in(self, m: &Surface_mesh) -> bool {
        m.eremoved_.get(self)
    }
    // Surface_mesh.h:1396-1399
    fn has_valid_index_in(self, m: &Surface_mesh) -> bool {
        self.idx() < m.num_edges()
    }
}
impl Removable for SM_Face_index {
    // Surface_mesh.h:1329-1332
    fn is_removed_in(self, m: &Surface_mesh) -> bool {
        m.fremoved_.get(self)
    }
    // Surface_mesh.h:1401-1404
    fn has_valid_index_in(self, m: &Surface_mesh) -> bool {
        self.0 < m.num_faces()
    }
}

/// The state of a mesh as plain arrays, every index included (removed ones too): what a
/// `Surface_mesh` is set from by `Surface_mesh::set_raw`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Raw_surface_mesh {
    /// `v:connectivity`: the halfedge of each vertex
    pub vconn: Vec<size_type>,
    /// `h:connectivity`: face, vertex, next and previous halfedge of each halfedge
    pub hconn: Vec<[size_type; 4]>,
    /// `f:connectivity`: the halfedge of each face
    pub fconn: Vec<size_type>,
    /// `v:point`
    pub points: Vec<Point_3>,
    /// `v:removed`, `e:removed`, `f:removed`
    pub vremoved: Vec<bool>,
    pub eremoved: Vec<bool>,
    pub fremoved: Vec<bool>,
    /// `vertices_freelist_`, `edges_freelist_`, `faces_freelist_`
    pub freelists: [size_type; 3],
    /// `garbage_`
    pub garbage: bool,
}

/// Surface_mesh.h `class Surface_mesh<P>` with `P = EpicKernel::Point_3`
pub struct Surface_mesh {
    // Surface_mesh.h:2120-2145
    vprops_: Property_container,
    hprops_: Property_container,
    eprops_: Property_container,
    fprops_: Property_container,

    vconn_: Property_map<SM_Vertex_index, Vertex_connectivity>,
    hconn_: Property_map<SM_Halfedge_index, Halfedge_connectivity>,
    fconn_: Property_map<SM_Face_index, Face_connectivity>,

    vremoved_: Property_map<SM_Vertex_index, bool>,
    eremoved_: Property_map<SM_Edge_index, bool>,
    fremoved_: Property_map<SM_Face_index, bool>,

    vpoint_: Property_map<SM_Vertex_index, Point_3>,

    removed_vertices_: size_type,
    removed_edges_: size_type,
    removed_faces_: size_type,

    vertices_freelist_: size_type,
    edges_freelist_: size_type,
    faces_freelist_: size_type,
    garbage_: bool,
    recycle_: bool,

    anonymous_property_: size_type,
}

impl Default for Surface_mesh {
    fn default() -> Self {
        Self::new()
    }
}

impl Clone for Surface_mesh {
    // Surface_mesh.h:2215-2250 `operator=`: a deep copy of all properties
    fn clone(&self) -> Self {
        // deep copy of property containers
        let vprops_ = self.vprops_.clone();
        let hprops_ = self.hprops_.clone();
        let eprops_ = self.eprops_.clone();
        let fprops_ = self.fprops_.clone();
        // property handles contain pointers, have to be reassigned
        Surface_mesh {
            vconn_: vprops_.get("v:connectivity").0,
            hconn_: hprops_.get("h:connectivity").0,
            fconn_: fprops_.get("f:connectivity").0,
            vremoved_: vprops_.get("v:removed").0,
            eremoved_: eprops_.get("e:removed").0,
            fremoved_: fprops_.get("f:removed").0,
            vpoint_: vprops_.get("v:point").0,
            vprops_,
            hprops_,
            eprops_,
            fprops_,
            // how many elements are removed?
            removed_vertices_: self.removed_vertices_,
            removed_edges_: self.removed_edges_,
            removed_faces_: self.removed_faces_,
            vertices_freelist_: self.vertices_freelist_,
            edges_freelist_: self.edges_freelist_,
            faces_freelist_: self.faces_freelist_,
            garbage_: self.garbage_,
            recycle_: self.recycle_,
            anonymous_property_: self.anonymous_property_,
        }
    }
}

impl Surface_mesh {
    /// Surface_mesh.h:2192-2211 `Surface_mesh()`
    pub fn new() -> Self {
        let mut vprops_ = Property_container::default();
        let mut hprops_ = Property_container::default();
        let mut eprops_ = Property_container::default();
        let mut fprops_ = Property_container::default();
        // allocate standard properties
        let vconn_ = vprops_.add("v:connectivity", Vertex_connectivity::default()).0;
        let hconn_ = hprops_.add("h:connectivity", Halfedge_connectivity::default()).0;
        let fconn_ = fprops_.add("f:connectivity", Face_connectivity::default()).0;
        let vpoint_ = vprops_.add("v:point", [0.0f64; 3]).0;
        let vremoved_ = vprops_.add("v:removed", false).0;
        let eremoved_ = eprops_.add("e:removed", false).0;
        let fremoved_ = fprops_.add("f:removed", false).0;
        Surface_mesh {
            vprops_,
            hprops_,
            eprops_,
            fprops_,
            vconn_,
            hconn_,
            fconn_,
            vremoved_,
            eremoved_,
            fremoved_,
            vpoint_,
            removed_vertices_: 0,
            removed_edges_: 0,
            removed_faces_: 0,
            vertices_freelist_: SM_NULL,
            edges_freelist_: SM_NULL,
            faces_freelist_: SM_NULL,
            garbage_: false,
            recycle_: true,
            anonymous_property_: 0,
        }
    }

    // ---- Adding Vertices, Edges, and Faces ----

    /// Surface_mesh.h:931-945 `add_vertex()`
    pub fn add_vertex_empty(&mut self) -> SM_Vertex_index {
        let inf = SM_NULL;
        if self.recycle_ && self.vertices_freelist_ != inf {
            let idx = self.vertices_freelist_;
            self.vertices_freelist_ = self.vconn_.get(SM_Vertex_index(self.vertices_freelist_)).halfedge_.0;
            self.removed_vertices_ -= 1;
            self.vremoved_.set(SM_Vertex_index(idx), false);
            self.vprops_.reset(idx as usize);
            SM_Vertex_index(idx)
        } else {
            self.vprops_.push_back();
            SM_Vertex_index(self.num_vertices() - 1)
        }
    }

    /// Surface_mesh.h:950-955 `add_vertex(const Point& p)`
    pub fn add_vertex(&mut self, p: Point_3) -> SM_Vertex_index {
        let v = self.add_vertex_empty();
        self.vpoint_.set(v, p);
        v
    }

    /// Surface_mesh.h:962-982 `add_edge()`
    pub fn add_edge_empty(&mut self) -> SM_Halfedge_index {
        let inf = SM_NULL;
        if self.recycle_ && self.edges_freelist_ != inf {
            let idx = self.edges_freelist_;
            self.edges_freelist_ = self.hconn_.get(SM_Halfedge_index(self.edges_freelist_)).next_halfedge_.0;
            self.removed_edges_ -= 1;
            self.eremoved_.set(SM_Edge_index::from_halfedge(SM_Halfedge_index(idx)), false);
            self.hprops_.reset(idx as usize);
            self.hprops_.reset(self.opposite(SM_Halfedge_index(idx)).0 as usize);
            self.eprops_.reset(SM_Edge_index::from_halfedge(SM_Halfedge_index(idx)).idx() as usize);
            SM_Halfedge_index(idx)
        } else {
            self.eprops_.push_back();
            self.hprops_.push_back();
            self.hprops_.push_back();
            SM_Halfedge_index(self.num_halfedges() - 2)
        }
    }

    /// Surface_mesh.h:990-999 `add_edge(Vertex_index v0, Vertex_index v1)`: the halfedge with
    /// `v1` as target
    pub fn add_edge(&mut self, v0: SM_Vertex_index, v1: SM_Vertex_index) -> SM_Halfedge_index {
        debug_assert!(v0 != v1);
        let h = self.add_edge_empty();
        self.set_target(h, v1);
        self.set_target(self.opposite(h), v0);
        h
    }

    /// Surface_mesh.h:1002-1016 `add_face()`
    pub fn add_face_empty(&mut self) -> SM_Face_index {
        let inf = SM_NULL;
        if self.recycle_ && self.faces_freelist_ != inf {
            let idx = self.faces_freelist_;
            self.faces_freelist_ = self.fconn_.get(SM_Face_index(self.faces_freelist_)).halfedge_.0;
            self.removed_faces_ -= 1;
            self.fprops_.reset(idx as usize);
            self.fremoved_.set(SM_Face_index(idx), false);
            SM_Face_index(idx)
        } else {
            self.fprops_.push_back();
            SM_Face_index(self.num_faces() - 1)
        }
    }

    /// Surface_mesh.h:1029-1034 `add_face(Vertex_index v0, Vertex_index v1, Vertex_index v2)`
    pub fn add_face(&mut self, v0: SM_Vertex_index, v1: SM_Vertex_index, v2: SM_Vertex_index) -> SM_Face_index {
        self.add_face_range(&[v0, v1, v2])
    }

    /// Surface_mesh.h:2431-2437 `add_face(const Range& vertices)`, which is
    /// `CGAL::Euler::add_face(vr, g)` (Euler_operations.h:694-869): the face over the
    /// vertices in this order, or the null face when it cannot be added.
    pub fn add_face_range(&mut self, vr: &[SM_Vertex_index]) -> SM_Face_index {
        let mut vertices: Vec<SM_Vertex_index> = vr.to_vec(); // quick and dirty copy
        let n = vertices.len();
        // check that every vertex is unique
        vertices.sort();
        if vertices.windows(2).any(|w| w[0] == w[1]) {
            return Self::null_face();
        }
        vertices.copy_from_slice(vr);
        // don't allow degenerated faces
        if n <= 2 {
            return Self::null_face();
        }

        let mut halfedges = vec![SM_Halfedge_index::null(); n];
        let mut is_new = vec![false; n];

        for i in 0..n {
            let ii = (i + 1) % n;
            // internal::is_isolated(vertices[i], g) is `halfedge(v, g) == null_halfedge()`;
            // is_border(vertices[i], g) is CGAL/boost/graph/helpers.h:61-73
            if !self.is_isolated(vertices[i]) && !self.is_border_vertex(vertices[i], true) {
                return Self::null_face();
            }

            // std::pair<halfedge_descriptor, bool> he = halfedge(vertices[i], vertices[ii], g);
            let he = self.halfedge_between(vertices[i], vertices[ii]);
            halfedges[i] = he; // collect if exists
            is_new[i] = !he.is_valid();

            if !is_new[i] && !self.is_border(halfedges[i]) {
                return Self::null_face();
            }
        }

        let mut inner_next;
        let mut inner_prev;
        let mut outer_next;
        let mut outer_prev;
        let mut border_next;
        let mut border_prev;
        let mut patch_start;
        let mut patch_end;
        // cache for set_next and vertex' set_halfedge
        let mut next_cache: Vec<(SM_Halfedge_index, SM_Halfedge_index)> = Vec::with_capacity(3 * n);

        // re-link patches if necessary
        for i in 0..n {
            let ii = (i + 1) % n;
            if !is_new[i] && !is_new[ii] {
                inner_prev = halfedges[i];
                inner_next = halfedges[ii];

                if self.next(inner_prev) != inner_next {
                    // here comes the ugly part... we have to relink a whole patch

                    // search a free gap
                    // free gap will be between border_prev and border_next
                    outer_prev = self.opposite(inner_next);
                    border_prev = outer_prev;
                    loop {
                        border_prev = self.opposite(self.next(border_prev));
                        if !(!self.is_border(border_prev) || border_prev == inner_prev) {
                            break;
                        }
                    }
                    border_next = self.next(border_prev);
                    debug_assert!(self.is_border(border_prev));
                    debug_assert!(self.is_border(border_next));

                    if border_next == inner_next {
                        return Self::null_face();
                    }

                    // other halfedges' indices
                    patch_start = self.next(inner_prev);
                    patch_end = self.prev(inner_next);

                    // relink
                    next_cache.push((border_prev, patch_start));
                    next_cache.push((patch_end, border_next));
                    next_cache.push((inner_prev, inner_next));
                }
            }
        }
        // create missing edges
        for i in 0..n {
            let ii = (i + 1) % n;
            if is_new[i] {
                // edge_descriptor ne = add_edge(vertices[i], vertices[ii], g); halfedges[i] = halfedge(ne, g);
                halfedges[i] = self.add_edge(vertices[i], vertices[ii]);
                debug_assert!(halfedges[i] != Self::null_halfedge());

                // as it may be recycled we have to reset it
                self.set_face(self.opposite(halfedges[i]), Self::null_face());
                debug_assert!(self.source(halfedges[i]) == vertices[i]);
            }
        }
        // create the face
        let f = self.add_face_empty();
        self.set_halfedge(f, halfedges[n - 1]);

        // setup halfedges
        for i in 0..n {
            let ii = (i + 1) % n;
            let v = vertices[ii];
            inner_prev = halfedges[i];
            inner_next = halfedges[ii];

            let mut id = 0u32;
            if is_new[i] {
                id |= 1;
            }
            if is_new[ii] {
                id |= 2;
            }

            if id != 0 {
                outer_prev = self.opposite(inner_next);
                outer_next = self.opposite(inner_prev);

                // set outer links
                match id {
                    1 => {
                        // prev is new, next is old
                        border_prev = self.prev(inner_next);
                        next_cache.push((border_prev, outer_next));
                        self.set_halfedge(v, border_prev);
                    }
                    2 => {
                        // next is new, prev is old
                        border_next = self.next(inner_prev);
                        next_cache.push((outer_prev, border_next));
                        self.set_halfedge(v, outer_prev);
                    }
                    _ => {
                        // both are new
                        // try to pick a border halfedge with v as target
                        let mut hv = self.halfedge(v);
                        if hv != Self::null_halfedge() && !self.is_border(hv) {
                            for h_around_v in self.halfedges_around_target(hv) {
                                if self.is_border(h_around_v) {
                                    hv = h_around_v;
                                    break;
                                }
                            }
                            if !self.is_border(hv) {
                                hv = Self::null_halfedge();
                            }
                        }

                        if hv == Self::null_halfedge() {
                            self.set_halfedge(v, outer_prev);
                            next_cache.push((outer_prev, outer_next));
                        } else {
                            border_prev = hv;
                            border_next = self.next(border_prev);
                            next_cache.push((border_prev, outer_next));
                            next_cache.push((outer_prev, border_next));
                        }
                    }
                }

                // set inner link
                next_cache.push((inner_prev, inner_next));
            }

            // set face index
            self.set_face(halfedges[i], f);
        }

        // process next halfedge cache
        for &(first, second) in next_cache.iter() {
            self.set_next(first, second);
        }

        // adjust vertices' halfedge index
        for i in 0..n {
            self.adjust_incoming_halfedge(vertices[i]);
        }

        f
    }

    // ---- Low-Level Removal Functions ----

    /// Surface_mesh.h:1063-1068
    pub fn remove_vertex(&mut self, v: SM_Vertex_index) {
        self.vremoved_.set(v, true);
        self.removed_vertices_ += 1;
        self.garbage_ = true;
        self.vconn_.set(v, Vertex_connectivity { halfedge_: SM_Halfedge_index(self.vertices_freelist_) });
        self.vertices_freelist_ = v.0;
    }

    /// Surface_mesh.h:1072-1077
    pub fn remove_edge(&mut self, e: SM_Edge_index) {
        self.eremoved_.set(e, true);
        self.removed_edges_ += 1;
        self.garbage_ = true;
        let h = SM_Halfedge_index(e.idx() << 1);
        let mut c = self.hconn_.get(h);
        c.next_halfedge_ = SM_Halfedge_index(self.edges_freelist_);
        self.hconn_.set(h, c);
        self.edges_freelist_ = e.idx() << 1;
    }

    /// Surface_mesh.h:1082-1087
    pub fn remove_face(&mut self, f: SM_Face_index) {
        self.fremoved_.set(f, true);
        self.removed_faces_ += 1;
        self.garbage_ = true;
        self.fconn_.set(f, Face_connectivity { halfedge_: SM_Halfedge_index(self.faces_freelist_) });
        self.faces_freelist_ = f.0;
    }

    // ---- Memory Management ----

    /// Surface_mesh.h:1100-1103
    pub fn number_of_vertices(&self) -> size_type {
        self.num_vertices() - self.number_of_removed_vertices()
    }
    /// Surface_mesh.h:1106-1109
    pub fn number_of_halfedges(&self) -> size_type {
        self.num_halfedges() - self.number_of_removed_halfedges()
    }
    /// Surface_mesh.h:1112-1115
    pub fn number_of_edges(&self) -> size_type {
        self.num_edges() - self.number_of_removed_edges()
    }
    /// Surface_mesh.h:1118-1121
    pub fn number_of_faces(&self) -> size_type {
        self.num_faces() - self.number_of_removed_faces()
    }
    /// Surface_mesh.h:1124-1129
    pub fn is_empty(&self) -> bool {
        self.num_vertices() == self.number_of_removed_vertices()
            && self.num_halfedges() == self.number_of_removed_halfedges()
            && self.num_faces() == self.number_of_removed_faces()
    }

    /// Surface_mesh.h:2316-2336 `clear_without_removing_property_maps()`
    pub fn clear_without_removing_property_maps(&mut self) {
        self.vprops_.resize(0);
        self.hprops_.resize(0);
        self.eprops_.resize(0);
        self.fprops_.resize(0);

        self.vprops_.shrink_to_fit();
        self.hprops_.shrink_to_fit();
        self.eprops_.shrink_to_fit();
        self.fprops_.shrink_to_fit();

        self.removed_vertices_ = 0;
        self.removed_edges_ = 0;
        self.removed_faces_ = 0;
        self.vertices_freelist_ = SM_NULL;
        self.edges_freelist_ = SM_NULL;
        self.faces_freelist_ = SM_NULL;
        self.garbage_ = false;
        self.recycle_ = true;
        self.anonymous_property_ = 0;
    }

    /// Surface_mesh.h:2306-2314 `clear()`
    pub fn clear(&mut self) {
        self.clear_without_removing_property_maps();
        self.remove_all_property_maps();
    }

    /// Surface_mesh.h:1142-1150
    pub fn reserve(&mut self, nvertices: size_type, nedges: size_type, nfaces: size_type) {
        self.vprops_.reserve(nvertices as usize);
        self.hprops_.reserve(2 * nedges as usize);
        self.eprops_.reserve(nedges as usize);
        self.fprops_.reserve(nfaces as usize);
    }

    /// Surface_mesh.h:1152-1160
    pub fn resize(&mut self, nvertices: size_type, nedges: size_type, nfaces: size_type) {
        self.vprops_.resize(nvertices as usize);
        self.hprops_.resize(2 * nedges as usize);
        self.eprops_.resize(nedges as usize);
        self.fprops_.resize(nfaces as usize);
    }

    // ---- Garbage Collection ----

    /// Surface_mesh.h:1282 the number of used and removed vertices
    pub fn num_vertices(&self) -> size_type {
        self.vprops_.size() as size_type
    }
    /// Surface_mesh.h:1285
    pub fn num_halfedges(&self) -> size_type {
        self.hprops_.size() as size_type
    }
    /// Surface_mesh.h:1288
    pub fn num_edges(&self) -> size_type {
        self.eprops_.size() as size_type
    }
    /// Surface_mesh.h:1291
    pub fn num_faces(&self) -> size_type {
        self.fprops_.size() as size_type
    }
    /// Surface_mesh.h:1296
    pub fn number_of_removed_vertices(&self) -> size_type {
        self.removed_vertices_
    }
    /// Surface_mesh.h:1299
    pub fn number_of_removed_halfedges(&self) -> size_type {
        2 * self.removed_edges_
    }
    /// Surface_mesh.h:1302
    pub fn number_of_removed_edges(&self) -> size_type {
        self.removed_edges_
    }
    /// Surface_mesh.h:1305
    pub fn number_of_removed_faces(&self) -> size_type {
        self.removed_faces_
    }
    /// Surface_mesh.h:1311-1332 `is_removed(v | h | e | f)`
    pub fn is_removed<K: Removable>(&self, k: K) -> bool {
        k.is_removed_in(self)
    }
    /// Surface_mesh.h:1336
    pub fn has_garbage(&self) -> bool {
        self.garbage_
    }
    /// Surface_mesh.h:1385-1404 `has_valid_index(v | h | e | f)`
    pub fn has_valid_index<K: Removable>(&self, k: K) -> bool {
        k.has_valid_index_in(self)
    }
    /// Surface_mesh.h:2700-2707
    pub fn set_recycle_garbage(&mut self, b: bool) {
        self.recycle_ = b;
    }
    /// Surface_mesh.h:2710-2716
    pub fn does_recycle_garbage(&self) -> bool {
        self.recycle_
    }

    /// Surface_mesh.h:2482-2677 `collect_garbage()`: really removes vertices, halfedges, edges
    /// and faces which are marked removed
    pub fn collect_garbage(&mut self) {
        if !self.has_garbage() {
            return;
        }

        let mut nV = self.num_vertices() as i32;
        let mut nE = self.num_edges() as i32;
        let mut nH = self.num_halfedges() as i32;
        let mut nF = self.num_faces() as i32;

        // setup index mapping
        let mut vmap: Property_map<SM_Vertex_index, SM_Vertex_index> = self.add_property_map("v:garbage-collection", SM_Vertex_index::null()).0;
        let mut hmap: Property_map<SM_Halfedge_index, SM_Halfedge_index> = self.add_property_map("h:garbage-collection", SM_Halfedge_index::null()).0;
        let mut fmap: Property_map<SM_Face_index, SM_Face_index> = self.add_property_map("f:garbage-collection", SM_Face_index::null()).0;
        for i in 0..nV {
            vmap.set(SM_Vertex_index(i as u32), SM_Vertex_index(i as u32));
        }
        for i in 0..nH {
            hmap.set(SM_Halfedge_index(i as u32), SM_Halfedge_index(i as u32));
        }
        for i in 0..nF {
            fmap.set(SM_Face_index(i as u32), SM_Face_index(i as u32));
        }

        // really remove vertices
        if nV > 0 {
            let mut i0 = 0i32;
            let mut i1 = nV - 1;
            loop {
                // find first removed and last un-removed
                while !self.vremoved_.get(SM_Vertex_index(i0 as u32)) && i0 < i1 {
                    i0 += 1;
                }
                while self.vremoved_.get(SM_Vertex_index(i1 as u32)) && i0 < i1 {
                    i1 -= 1;
                }
                if i0 >= i1 {
                    break;
                }
                // swap
                self.vprops_.swap(i0 as usize, i1 as usize);
            }
            // remember new size
            nV = if self.vremoved_.get(SM_Vertex_index(i0 as u32)) { i0 } else { i0 + 1 };
        }

        // really remove edges
        if nE > 0 {
            let mut i0 = 0i32;
            let mut i1 = nE - 1;
            loop {
                // find first removed and last un-removed
                while !self.eremoved_.get(SM_Edge_index::new(i0 as u32)) && i0 < i1 {
                    i0 += 1;
                }
                while self.eremoved_.get(SM_Edge_index::new(i1 as u32)) && i0 < i1 {
                    i1 -= 1;
                }
                if i0 >= i1 {
                    break;
                }
                // swap
                self.eprops_.swap(i0 as usize, i1 as usize);
                self.hprops_.swap(2 * i0 as usize, 2 * i1 as usize);
                self.hprops_.swap(2 * i0 as usize + 1, 2 * i1 as usize + 1);
            }
            // remember new size
            nE = if self.eremoved_.get(SM_Edge_index::new(i0 as u32)) { i0 } else { i0 + 1 };
            nH = 2 * nE;
        }

        // really remove faces
        if nF > 0 {
            let mut i0 = 0i32;
            let mut i1 = nF - 1;
            loop {
                // find 1st removed and last un-removed
                while !self.fremoved_.get(SM_Face_index(i0 as u32)) && i0 < i1 {
                    i0 += 1;
                }
                while self.fremoved_.get(SM_Face_index(i1 as u32)) && i0 < i1 {
                    i1 -= 1;
                }
                if i0 >= i1 {
                    break;
                }
                // swap
                self.fprops_.swap(i0 as usize, i1 as usize);
            }
            // remember new size
            nF = if self.fremoved_.get(SM_Face_index(i0 as u32)) { i0 } else { i0 + 1 };
        }

        // update vertex connectivity
        for i in 0..nV {
            let v = SM_Vertex_index(i as u32);
            if !self.is_isolated(v) {
                self.set_halfedge(v, hmap.get(self.halfedge(v)));
            }
        }

        // update halfedge connectivity
        for i in 0..nH {
            let h = SM_Halfedge_index(i as u32);
            self.set_target(h, vmap.get(self.target(h)));
            self.set_next(h, hmap.get(self.next(h)));
            if !self.is_border(h) {
                self.set_face(h, fmap.get(self.face(h)));
            }
        }

        // update indices of faces
        for i in 0..nF {
            let f = SM_Face_index(i as u32);
            self.set_halfedge(f, hmap.get(self.halfedge(f)));
        }

        // remove index maps
        self.remove_property_map(&mut vmap);
        self.remove_property_map(&mut hmap);
        self.remove_property_map(&mut fmap);

        // finally resize arrays
        self.vprops_.resize(nV as usize);
        self.vprops_.shrink_to_fit();
        self.hprops_.resize(nH as usize);
        self.hprops_.shrink_to_fit();
        self.eprops_.resize(nE as usize);
        self.eprops_.shrink_to_fit();
        self.fprops_.resize(nF as usize);
        self.fprops_.shrink_to_fit();

        self.removed_vertices_ = 0;
        self.removed_edges_ = 0;
        self.removed_faces_ = 0;
        self.vertices_freelist_ = SM_NULL;
        self.edges_freelist_ = SM_NULL;
        self.faces_freelist_ = SM_NULL;
        self.garbage_ = false;
    }

    // ---- Validity Checks ----

    /// Surface_mesh.h:1419-1527 `is_valid(bool verbose)`: an expensive validity check on the
    /// data structure
    pub fn is_valid(&self, verbose: bool) -> bool {
        let mut valid = true;
        let (mut vcount, mut hcount, mut fcount) = (0 as size_type, 0 as size_type, 0 as size_type);
        for it in self.halfedges() {
            hcount += 1;
            valid = valid && self.next(it).is_valid();
            valid = valid && self.opposite(it).is_valid();
            if !valid {
                if verbose {
                    eprintln!("Integrity of halfedge h{} corrupted.", it.0);
                }
                break;
            }

            valid = valid && (self.opposite(it) != it);
            valid = valid && (self.opposite(self.opposite(it)) == it);
            if !valid {
                if verbose {
                    eprintln!("Integrity of opposite halfedge of h{} corrupted.", it.0);
                }
                break;
            }

            valid = valid && (self.next(self.prev(it)) == it);
            if !valid {
                if verbose {
                    eprintln!("Integrity of previous halfedge of h{} corrupted.", it.0);
                }
                break;
            }

            valid = valid && (self.prev(self.next(it)) == it);
            if !valid {
                if verbose {
                    eprintln!("Integrity of next halfedge of h{} corrupted.", it.0);
                }
                break;
            }

            valid = valid && self.target(it).is_valid();
            if !valid {
                if verbose {
                    eprintln!("Integrity of vertex of halfedge h{} corrupted.", it.0);
                }
                break;
            }

            valid = valid && (self.target(it) == self.target(self.opposite(self.next(it))));
            if !valid {
                if verbose {
                    eprintln!("Halfedge vertex of next opposite is not the same for h{}.", it.0);
                }
                break;
            }
        }

        for it in self.vertices() {
            vcount += 1;
            if self.halfedge(it).is_valid() {
                // not an isolated vertex
                valid = valid && (self.target(self.halfedge(it)) == it);
                if !valid {
                    if verbose {
                        eprintln!("Halfedge of v{} is not an incoming halfedge.", it.0);
                    }
                    break;
                }
            }
        }
        for _it in self.faces() {
            fcount += 1;
        }

        valid = valid && (vcount == self.number_of_vertices());
        if !valid && verbose {
            eprintln!("#vertices: iterated: {} vs number_of_vertices(): {}", vcount, self.number_of_vertices());
        }

        valid = valid && (hcount == self.number_of_halfedges());
        if !valid && verbose {
            eprintln!("#halfedges: iterated: {} vs number_of_halfedges(): {}", hcount, self.number_of_halfedges());
        }

        valid = valid && (fcount == self.number_of_faces());
        if !valid && verbose {
            eprintln!("#faces: iterated: {} vs number_of_faces(): {}", fcount, self.number_of_faces());
        }

        let inf = SM_NULL;
        let mut vfl = self.vertices_freelist_;
        let mut rv: size_type = 0;
        while vfl != inf {
            vfl = self.vconn_.get(SM_Vertex_index(vfl)).halfedge_.0;
            rv += 1;
        }
        valid = valid && (rv == self.removed_vertices_);

        let mut efl = self.edges_freelist_;
        let mut re: size_type = 0;
        while efl != inf {
            efl = self.hconn_.get(SM_Halfedge_index(efl)).next_halfedge_.0;
            re += 1;
        }
        valid = valid && (re == self.removed_edges_);

        let mut ffl = self.faces_freelist_;
        let mut rf: size_type = 0;
        while ffl != inf {
            ffl = self.fconn_.get(SM_Face_index(ffl)).halfedge_.0;
            rf += 1;
        }
        valid = valid && (rf == self.removed_faces_);

        valid
    }

    // ---- Low-Level Connectivity ----

    /// Surface_mesh.h:1608-1611
    pub fn target(&self, h: SM_Halfedge_index) -> SM_Vertex_index {
        self.hconn_.get(h).vertex_
    }
    /// Surface_mesh.h:1614-1617
    pub fn set_target(&self, h: SM_Halfedge_index, v: SM_Vertex_index) {
        let mut c = self.hconn_.get(h);
        c.vertex_ = v;
        self.hconn_.set(h, c);
    }
    /// Surface_mesh.h:1620-1623
    pub fn face(&self, h: SM_Halfedge_index) -> SM_Face_index {
        self.hconn_.get(h).face_
    }
    /// Surface_mesh.h:1626-1629
    pub fn set_face(&self, h: SM_Halfedge_index, f: SM_Face_index) {
        let mut c = self.hconn_.get(h);
        c.face_ = f;
        self.hconn_.set(h, c);
    }
    /// Surface_mesh.h:1632-1635
    pub fn next(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.hconn_.get(h).next_halfedge_
    }
    /// Surface_mesh.h:1638-1641
    pub fn prev(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.hconn_.get(h).prev_halfedge_
    }
    /// Surface_mesh.h:1645-1648
    pub fn set_next_only(&self, h: SM_Halfedge_index, nh: SM_Halfedge_index) {
        let mut c = self.hconn_.get(h);
        c.next_halfedge_ = nh;
        self.hconn_.set(h, c);
    }
    /// Surface_mesh.h:1651-1656
    pub fn set_prev_only(&self, h: SM_Halfedge_index, nh: SM_Halfedge_index) {
        if h != Self::null_halfedge() {
            let mut c = self.hconn_.get(h);
            c.prev_halfedge_ = nh;
            self.hconn_.set(h, c);
        }
    }
    /// Surface_mesh.h:1661-1665
    pub fn set_next(&self, h: SM_Halfedge_index, nh: SM_Halfedge_index) {
        self.set_next_only(h, nh);
        self.set_prev_only(nh, h);
    }
    /// Surface_mesh.h:1670-1673, 1683-1686, 1763-1766 `halfedge(v | f | e)`
    pub fn halfedge<K: Has_halfedge>(&self, k: K) -> SM_Halfedge_index {
        k.halfedge_of(self)
    }
    /// Surface_mesh.h:1676-1679, 1689-1692 `set_halfedge(v | f, h)`
    pub fn set_halfedge<K: Has_halfedge>(&self, k: K, h: SM_Halfedge_index) {
        k.set_halfedge_of(self, h)
    }
    /// Surface_mesh.h:1695-1698
    pub fn opposite(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        SM_Halfedge_index(if (h.0 & 1) != 0 { h.0.wrapping_sub(1) } else { h.0.wrapping_add(1) })
    }
    /// Surface_mesh.h:1706-1709
    pub fn source(&self, h: SM_Halfedge_index) -> SM_Vertex_index {
        self.target(self.opposite(h))
    }
    /// Surface_mesh.h:1713-1716
    pub fn next_around_target(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.opposite(self.next(h))
    }
    /// Surface_mesh.h:1720-1723
    pub fn prev_around_target(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.prev(self.opposite(h))
    }
    /// Surface_mesh.h:2369-2392 `halfedge(Vertex_index source, Vertex_index target)`: the
    /// halfedge between two vertices, null when they are not connected
    pub fn halfedge_between(&self, source: SM_Vertex_index, target: SM_Vertex_index) -> SM_Halfedge_index {
        debug_assert!(self.has_valid_index(source) && self.has_valid_index(target));

        let mut h = self.halfedge(target);
        let hh = h;

        if h.is_valid() {
            loop {
                if self.source(h) == source {
                    return h;
                }
                h = self.next_around_target(h);
                if h == hh {
                    break;
                }
            }
        }

        SM_Halfedge_index::null()
    }
    /// Surface_mesh.h:1757-1760
    pub fn edge(&self, h: SM_Halfedge_index) -> SM_Edge_index {
        SM_Edge_index::from_halfedge(h)
    }
    /// Surface_mesh.h:1769-1773 `halfedge(Edge_index e, unsigned int i)`
    pub fn halfedge_of_edge(&self, e: SM_Edge_index, i: u32) -> SM_Halfedge_index {
        debug_assert!(i <= 1);
        SM_Halfedge_index((e.idx() << 1) + i)
    }

    // ---- Borders ----

    /// Surface_mesh.h:1813-1829 `is_border(Vertex_index v, bool check_all_incident_halfedges)`
    pub fn is_border_vertex(&self, v: SM_Vertex_index, check_all_incident_halfedges: bool) -> bool {
        let h = self.halfedge(v);
        if h == Self::null_halfedge() {
            return true;
        }
        if check_all_incident_halfedges {
            let done = h;
            let mut hatc = h;
            loop {
                if self.is_border(hatc) {
                    return true;
                }
                hatc = self.opposite(self.next(hatc));
                if hatc == done {
                    break;
                }
            }
            return false;
        }
        self.is_border(h)
    }
    /// Surface_mesh.h:1832-1835 `is_border(Halfedge_index h)`
    pub fn is_border(&self, h: SM_Halfedge_index) -> bool {
        !self.face(h).is_valid()
    }
    /// Surface_mesh.h:1840-1843 `is_border(Edge_index e)`
    pub fn is_border_edge(&self, e: SM_Edge_index) -> bool {
        self.is_border(e.halfedge()) || self.is_border(self.opposite(e.halfedge()))
    }
    /// Surface_mesh.h:1892-1895
    pub fn is_isolated(&self, v: SM_Vertex_index) -> bool {
        !self.halfedge(v).is_valid()
    }

    // ---- Property Handling ----

    /// Surface_mesh.h:1974-1983 `add_property_map<I, T>(name, t)`: the map and whether it was
    /// created (an existing one of this name and type comes back with `false`)
    pub fn add_property_map<I: SM_Key, T: Clone + 'static>(&mut self, name: &str, t: T) -> (Property_map<I, T>, bool) {
        let mut name = name.to_string();
        if name.is_empty() {
            name = format!("anonymous-property-{}", self.anonymous_property_);
            self.anonymous_property_ += 1;
        }
        I::container_mut(self).add::<I, T>(&name, t)
    }
    /// Surface_mesh.h:1989-1993 `property_map<I, T>(name)`
    pub fn property_map<I: SM_Key, T: Clone + 'static>(&self, name: &str) -> (Property_map<I, T>, bool) {
        I::container(self).get::<I, T>(name)
    }
    /// Surface_mesh.h:1998-2002 `remove_property_map(p)`
    pub fn remove_property_map<I: SM_Key, T: Clone + 'static>(&mut self, p: &mut Property_map<I, T>) {
        I::container_mut(self).remove::<I, T>(p);
    }
    /// Surface_mesh.h:2015-2021: the properties the mesh itself keeps stay (three of the
    /// vertices, one of the halfedges, one of the edges, two of the faces)
    pub fn remove_all_property_maps(&mut self) {
        self.vprops_.resize_property_array(3);
        self.fprops_.resize_property_array(2);
        self.eprops_.resize_property_array(1);
        self.hprops_.resize_property_array(1);
    }
    /// Surface_mesh.h:2039-2043 `properties<I>()`: the names of the properties of `I`
    pub fn properties<I: SM_Key>(&self) -> Vec<String> {
        I::container(self).properties()
    }
    /// Surface_mesh.h:2046-2050 `points()`: the property "v:point"
    pub fn points(&self) -> Property_map<SM_Vertex_index, Point_3> {
        self.vpoint_.clone()
    }
    /// Surface_mesh.h:2053-2054 `point(Vertex_index v)`
    pub fn point(&self, v: SM_Vertex_index) -> Point_3 {
        self.vpoint_.get(v)
    }
    /// Surface_mesh.h:2057-2058 `point(Vertex_index v) = p`
    pub fn set_point(&self, v: SM_Vertex_index, p: Point_3) {
        self.vpoint_.set(v, p);
    }

    // ---- Null Elements ----

    /// Surface_mesh.h:2072-2075
    pub fn null_vertex() -> SM_Vertex_index {
        SM_Vertex_index::null()
    }
    /// Surface_mesh.h:2078-2081
    pub fn null_edge() -> SM_Edge_index {
        SM_Edge_index::null()
    }
    /// Surface_mesh.h:2083-2086
    pub fn null_halfedge() -> SM_Halfedge_index {
        SM_Halfedge_index::null()
    }
    /// Surface_mesh.h:2088-2091
    pub fn null_face() -> SM_Face_index {
        SM_Face_index::null()
    }

    /// Surface_mesh.h:2395-2425 `adjust_incoming_halfedge(Vertex_index v)`: make sure that the
    /// incoming halfedge of vertex v is a border halfedge if `v` is a border vertex
    pub fn adjust_incoming_halfedge(&mut self, v: SM_Vertex_index) {
        let mut h = self.halfedge(v);
        let mut hh = h;

        if h.is_valid() {
            if self.target(h) != v {
                // wrong target, flip
                h = self.opposite(h);
                hh = h;
                self.set_halfedge(v, h);
            }

            loop {
                if self.is_border(h) {
                    self.set_halfedge(v, h);
                    return;
                }
                h = self.next_around_target(h);
                if h == hh {
                    break;
                }
            }
        }
    }

    // ---- Ranges (Surface_mesh.h:506-830; Index_iterator skips removed elements when the
    // mesh has garbage) ----

    /// `vertices()`
    pub fn vertices(&self) -> impl Iterator<Item = SM_Vertex_index> + '_ {
        let g = self.has_garbage();
        (0..self.num_vertices()).map(SM_Vertex_index).filter(move |v| !(g && self.is_removed(*v)))
    }
    /// `halfedges()`
    pub fn halfedges(&self) -> impl Iterator<Item = SM_Halfedge_index> + '_ {
        let g = self.has_garbage();
        (0..self.num_halfedges()).map(SM_Halfedge_index).filter(move |h| !(g && self.is_removed(*h)))
    }
    /// `edges()`
    pub fn edges(&self) -> impl Iterator<Item = SM_Edge_index> + '_ {
        let g = self.has_garbage();
        (0..self.num_edges()).map(SM_Edge_index::new).filter(move |e| !(g && self.is_removed(*e)))
    }
    /// `faces()`
    pub fn faces(&self) -> impl Iterator<Item = SM_Face_index> + '_ {
        let g = self.has_garbage();
        (0..self.num_faces()).map(SM_Face_index).filter(move |f| !(g && self.is_removed(*f)))
    }

    /// CGAL/boost/graph/iterator.h:276-360 `halfedges_around_target(h, g)`: `h`, then
    /// `opposite(next(h))` and so on until `h` comes back. A null `h` gives an empty range.
    pub fn halfedges_around_target(&self, h: SM_Halfedge_index) -> Vec<SM_Halfedge_index> {
        let mut out = Vec::new();
        if !h.is_valid() {
            return out;
        }
        let mut pos = h;
        loop {
            out.push(pos);
            pos = self.opposite(self.next(pos));
            if pos == h {
                break;
            }
        }
        out
    }
    /// CGAL/boost/graph/iterator.h:186-266, 779-785 `halfedges_around_source(h, g)`: `h`, then
    /// `next(opposite(h))` and so on until `h` comes back. A null `h` gives an empty range.
    pub fn halfedges_around_source(&self, h: SM_Halfedge_index) -> Vec<SM_Halfedge_index> {
        let mut out = Vec::new();
        if !h.is_valid() {
            return out;
        }
        let mut pos = h;
        loop {
            out.push(pos);
            pos = self.next(self.opposite(pos));
            if pos == h {
                break;
            }
        }
        out
    }
    /// CGAL/boost/graph/iterator.h:366-440 `halfedges_around_face(h, g)`: `h`, then `next(h)`
    /// and so on until `h` comes back
    pub fn halfedges_around_face(&self, h: SM_Halfedge_index) -> Vec<SM_Halfedge_index> {
        let mut out = Vec::new();
        if !h.is_valid() {
            return out;
        }
        let mut pos = h;
        loop {
            out.push(pos);
            pos = self.next(pos);
            if pos == h {
                break;
            }
        }
        out
    }
    /// CGAL/boost/graph/iterator.h:1007-1050, 1279 `vertices_around_face(h, g)`: the targets of
    /// the halfedges around the face
    pub fn vertices_around_face(&self, h: SM_Halfedge_index) -> Vec<SM_Vertex_index> {
        self.halfedges_around_face(h).into_iter().map(|x| self.target(x)).collect()
    }
    /// CGAL/boost/graph/iterator.h:844-868, 943 `faces_around_face(h, g)`: the faces of the
    /// opposites of the halfedges around the face; the null face on a border
    pub fn faces_around_face(&self, h: SM_Halfedge_index) -> Vec<SM_Face_index> {
        self.halfedges_around_face(h).into_iter().map(|x| self.face(self.opposite(x))).collect()
    }
    /// CGAL/boost/graph/iterator.h:896-923, 931 `faces_around_target(h, g)`: the faces of the
    /// halfedges around the target of `h`; the null face on a border
    pub fn faces_around_target(&self, h: SM_Halfedge_index) -> Vec<SM_Face_index> {
        self.halfedges_around_target(h).into_iter().map(|x| self.face(x)).collect()
    }

    // ---- The state as plain arrays ----

    /// The state of the mesh as plain arrays (what `set_raw` takes).
    pub fn raw(&self) -> Raw_surface_mesh {
        Raw_surface_mesh {
            vconn: self.vconn_.to_vec().iter().map(|c| c.halfedge_.0).collect(),
            hconn: self.hconn_.to_vec().iter().map(|c| [c.face_.0, c.vertex_.0, c.next_halfedge_.0, c.prev_halfedge_.0]).collect(),
            fconn: self.fconn_.to_vec().iter().map(|c| c.halfedge_.0).collect(),
            points: self.vpoint_.to_vec(),
            vremoved: self.vremoved_.to_vec(),
            eremoved: self.eremoved_.to_vec(),
            fremoved: self.fremoved_.to_vec(),
            freelists: [self.vertices_freelist_, self.edges_freelist_, self.faces_freelist_],
            garbage: self.garbage_,
        }
    }

    /// Sets the connectivity, the points, the removal flags and the free lists of the mesh
    /// from plain arrays. Not a function of CGAL: it is how an implementation of
    /// `PolygonMeshProcessing` that computes outside this file (CGAL behind an FFI, a replay
    /// of recorded results) hands a refined mesh back. Every property array is resized to the
    /// new number of elements as `Property_container::resize` does: the values of the indices
    /// that stay are kept, new indices get the default of the property.
    pub fn set_raw(&mut self, raw: &Raw_surface_mesh) {
        assert!(raw.hconn.len() == 2 * raw.eremoved.len());
        assert!(raw.vconn.len() == raw.points.len() && raw.vconn.len() == raw.vremoved.len());
        assert!(raw.fconn.len() == raw.fremoved.len());
        self.vprops_.resize(raw.vconn.len());
        self.hprops_.resize(raw.hconn.len());
        self.eprops_.resize(raw.eremoved.len());
        self.fprops_.resize(raw.fconn.len());
        self.vprops_.capacity_ = self.vprops_.capacity_.max(self.vprops_.size_);
        self.hprops_.capacity_ = self.hprops_.capacity_.max(self.hprops_.size_);
        self.eprops_.capacity_ = self.eprops_.capacity_.max(self.eprops_.size_);
        self.fprops_.capacity_ = self.fprops_.capacity_.max(self.fprops_.size_);
        for (i, h) in raw.vconn.iter().enumerate() {
            self.vconn_.set_at(i, Vertex_connectivity { halfedge_: SM_Halfedge_index(*h) });
            self.vpoint_.set_at(i, raw.points[i]);
            self.vremoved_.set_at(i, raw.vremoved[i]);
        }
        for (i, c) in raw.hconn.iter().enumerate() {
            self.hconn_.set_at(
                i,
                Halfedge_connectivity {
                    face_: SM_Face_index(c[0]),
                    vertex_: SM_Vertex_index(c[1]),
                    next_halfedge_: SM_Halfedge_index(c[2]),
                    prev_halfedge_: SM_Halfedge_index(c[3]),
                },
            );
        }
        for (i, r) in raw.eremoved.iter().enumerate() {
            self.eremoved_.set_at(i, *r);
        }
        for (i, h) in raw.fconn.iter().enumerate() {
            self.fconn_.set_at(i, Face_connectivity { halfedge_: SM_Halfedge_index(*h) });
            self.fremoved_.set_at(i, raw.fremoved[i]);
        }
        self.removed_vertices_ = raw.vremoved.iter().filter(|r| **r).count() as size_type;
        self.removed_edges_ = raw.eremoved.iter().filter(|r| **r).count() as size_type;
        self.removed_faces_ = raw.fremoved.iter().filter(|r| **r).count() as size_type;
        self.vertices_freelist_ = raw.freelists[0];
        self.edges_freelist_ = raw.freelists[1];
        self.faces_freelist_ = raw.freelists[2];
        self.garbage_ = raw.garbage;
    }
}

// ---- The members of the R1037-R1039 port, one per index type, on the 5.4 mesh ----

impl Surface_mesh {
    /// Surface_mesh.h:1385-1389 `has_valid_index(Vertex_index v)`
    pub fn has_valid_index_v(&self, v: SM_Vertex_index) -> bool {
        self.has_valid_index(v)
    }
    /// Surface_mesh.h:1391-1394 `has_valid_index(Halfedge_index h)`
    pub fn has_valid_index_h(&self, h: SM_Halfedge_index) -> bool {
        self.has_valid_index(h)
    }
    /// Surface_mesh.h:1396-1399 `has_valid_index(Edge_index e)`
    pub fn has_valid_index_e(&self, e: SM_Edge_index) -> bool {
        self.has_valid_index(e)
    }
    /// Surface_mesh.h:1401-1404 `has_valid_index(Face_index f)`
    pub fn has_valid_index_f(&self, f: SM_Face_index) -> bool {
        self.has_valid_index(f)
    }

    /// Surface_mesh.h:1311-1314 `is_removed(Vertex_index v)`
    pub fn is_removed_v(&self, v: SM_Vertex_index) -> bool {
        self.is_removed(v)
    }
    /// Surface_mesh.h:1317-1320 `is_removed(Halfedge_index h)`: `eremoved_[edge(h)]`
    pub fn is_removed_h(&self, h: SM_Halfedge_index) -> bool {
        self.is_removed(h)
    }
    /// Surface_mesh.h:1323-1326 `is_removed(Edge_index e)`
    pub fn is_removed_e(&self, e: SM_Edge_index) -> bool {
        self.is_removed(e)
    }
    /// Surface_mesh.h:1329-1332 `is_removed(Face_index f)`
    pub fn is_removed_f(&self, f: SM_Face_index) -> bool {
        self.is_removed(f)
    }

    /// `Surface_mesh::is_valid(Vertex_index v)` (Surface_mesh.h:1531-1540 in 5.4; the first test,
    /// for an index out of range, is 6.1.1's: 5.4 reads past the array there)
    pub fn is_valid_v(&self, v: SM_Vertex_index) -> bool {
        if !self.has_valid_index_v(v) {
            return false;
        }
        let h = self.halfedge(v);
        if h != Self::null_halfedge() && (!self.has_valid_index_h(h) || self.is_removed_h(h)) {
            return false;
        }
        true
    }

    /// `Surface_mesh::is_valid(Halfedge_index h)` (Surface_mesh.h:1542-1581 in 5.4; the first test
    /// is 6.1.1's)
    pub fn is_valid_h(&self, h: SM_Halfedge_index) -> bool {
        if !self.has_valid_index_h(h) {
            return false;
        }

        let f = self.face(h);
        let v = self.target(h);
        let hn = self.next(h);
        let hp = self.prev(h);

        let mut valid = true;
        // don't validate the face if this is a border halfedge
        if !self.is_border_h(h) {
            if !self.has_valid_index_f(f) || self.is_removed_f(f) {
                valid = false;
            }
        }
        if !self.has_valid_index_v(v) || self.is_removed_v(v) {
            valid = false;
        }
        if !self.has_valid_index_h(hn) || self.is_removed_h(hn) {
            valid = false;
        }
        if !self.has_valid_index_h(hp) || self.is_removed_h(hp) {
            valid = false;
        }
        valid
    }

    /// `Surface_mesh::is_valid(Edge_index e)` (Surface_mesh.h:1583-1588 in 5.4; the first test is
    /// 6.1.1's)
    pub fn is_valid_e(&self, e: SM_Edge_index) -> bool {
        if !self.has_valid_index_e(e) {
            return false;
        }
        let h = self.halfedge_e(e);
        self.is_valid_h(h) && self.is_valid_h(self.opposite(h))
    }

    /// `Surface_mesh::is_valid(Face_index f)` (Surface_mesh.h:1590-1599 in 5.4; the first test is
    /// 6.1.1's)
    pub fn is_valid_f(&self, f: SM_Face_index) -> bool {
        if !self.has_valid_index_f(f) {
            return false;
        }
        let h = self.halfedge(f);
        if !self.has_valid_index_h(h) || self.is_removed_h(h) {
            return false;
        }
        true
    }

    /// Surface_mesh.h:1670-1673 `halfedge(Vertex_index v)`: an incoming halfedge of `v`, a border
    /// one when `v` is on the border
    pub fn halfedge_v(&self, v: SM_Vertex_index) -> SM_Halfedge_index {
        self.halfedge(v)
    }
    /// Surface_mesh.h:1676-1679 `set_halfedge(Vertex_index v, Halfedge_index h)`
    pub fn set_halfedge_v(&self, v: SM_Vertex_index, h: SM_Halfedge_index) {
        self.set_halfedge(v, h)
    }
    /// Surface_mesh.h:1683-1686 `halfedge(Face_index f)`
    pub fn halfedge_f(&self, f: SM_Face_index) -> SM_Halfedge_index {
        self.halfedge(f)
    }
    /// Surface_mesh.h:1689-1692 `set_halfedge(Face_index f, Halfedge_index h)`
    pub fn set_halfedge_f(&self, f: SM_Face_index, h: SM_Halfedge_index) {
        self.set_halfedge(f, h)
    }
    /// Surface_mesh.h:1763-1766 `halfedge(Edge_index e)`
    pub fn halfedge_e(&self, e: SM_Edge_index) -> SM_Halfedge_index {
        self.halfedge(e)
    }
    /// Surface_mesh.h:1748-1762 `halfedge(Vertex_index source, Vertex_index target)`: the
    /// halfedge between the two, or the null halfedge
    pub fn halfedge_vv(&self, source: SM_Vertex_index, target: SM_Vertex_index) -> SM_Halfedge_index {
        self.halfedge_between(source, target)
    }
    /// Surface_mesh.h:1832-1835 `is_border(Halfedge_index h)`: its face is the null face
    pub fn is_border_h(&self, h: SM_Halfedge_index) -> bool {
        self.is_border(h)
    }
    /// Surface_mesh.h:1840-1844 `is_border(Edge_index e)`: one of its two halfedges is a border
    /// halfedge
    pub fn is_border_e(&self, e: SM_Edge_index) -> bool {
        self.is_border_edge(e)
    }
    /// Surface_mesh.h:2442-2460 `degree(Vertex_index v)`: the number of halfedges around `v`
    /// (zero for an isolated vertex)
    pub fn degree_v(&self, v: SM_Vertex_index) -> size_type {
        let mut h = self.halfedge_v(v);

        if h == Self::null_halfedge() {
            return 0;
        }
        let mut count: size_type = 0;
        let done = h;
        loop {
            count += 1;
            h = self.opposite(self.next(h));
            if h == done {
                break;
            }
        }

        count
    }
}

impl std::fmt::Debug for Surface_mesh {
    /// The numbers of elements (Surface_mesh.h has no output operator but the OFF writer, which is
    /// not here)
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Surface_mesh")
            .field("vertices", &self.number_of_vertices())
            .field("halfedges", &self.number_of_halfedges())
            .field("faces", &self.number_of_faces())
            .finish()
    }
}
