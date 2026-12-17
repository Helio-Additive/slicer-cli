//! CGAL/Triangulation_data_structure_2.h (CGAL 5.4) with the face and vertex records Triangulation.cpp
//! instantiates: `Triangulation_vertex_base_with_info_2<uint32_t, Epick>` (a point, a face, the info;
//! Triangulation_vertex_base_with_info_2.h, Triangulation_vertex_base_2.h,
//! Triangulation_ds_vertex_base_2.h) and `Constrained_triangulation_face_base_2<Epick>` (three
//! vertices, three neighbours, three constraint flags; Constrained_triangulation_face_base_2.h,
//! Triangulation_ds_face_base_2.h). Faces and vertices live in two [`Compact_container`]s, so a
//! handle is a slot of its container and the containers' iteration order is CGAL's. Only the
//! members the constrained Delaunay triangulation of Triangulation.cpp reaches are here.

use crate::compact_container::Compact_container;
use crate::exact_predicates_inexact_constructions_kernel::Point_2;

/// A vertex handle: the vertex's slot in `vertices()`.
pub type Vertex_handle = usize;
/// A face handle: the face's slot in `faces()`.
pub type Face_handle = usize;
/// `Edge`: `std::pair<Face_handle, int>`.
pub type Edge = (Face_handle, i32);

/// The null handle (`Vertex_handle()` / `Face_handle()`).
pub const NULL_HANDLE: usize = usize::MAX;

/// Triangulation_utils_2.h:28-40, `Triangulation_cw_ccw_2::ccw`
#[inline]
pub fn ccw(i: i32) -> i32 {
    [1, 2, 0][i as usize]
}

/// Triangulation_utils_2.h:28-40, `Triangulation_cw_ccw_2::cw`
#[inline]
pub fn cw(i: i32) -> i32 {
    [2, 0, 1][i as usize]
}

/// `Triangulation_vertex_base_with_info_2<uint32_t, Epick>` on `Triangulation_ds_vertex_base_2`
#[derive(Debug, Clone)]
pub struct Vertex<P = Point_2> {
    /// Triangulation_vertex_base_2.h:47, `_p`. The infinite vertex's point is never read by a
    /// predicate; it holds +infinity here for Epick (CGAL leaves it default-constructed) and the
    /// traits' `default_point()` for other point types.
    pub point: P,
    /// Triangulation_ds_vertex_base_2.h:36, `_f`
    pub face: Face_handle,
    /// Triangulation_vertex_base_with_info_2.h:42, `_info`
    pub info: u32,
}

impl Default for Vertex {
    fn default() -> Self {
        Vertex { point: Point_2::new(f64::INFINITY, f64::INFINITY), face: NULL_HANDLE, info: 0 }
    }
}

impl<P> Vertex<P> {
    pub fn point(&self) -> &P {
        &self.point
    }
    pub fn set_point(&mut self, p: P) {
        self.point = p;
    }
    pub fn face(&self) -> Face_handle {
        self.face
    }
    pub fn set_face(&mut self, f: Face_handle) {
        self.face = f;
    }
    pub fn info(&self) -> u32 {
        self.info
    }
    pub fn set_info(&mut self, i: u32) {
        self.info = i;
    }
}

/// `Constrained_triangulation_face_base_2<Epick>` on `Triangulation_ds_face_base_2`
#[derive(Debug, Clone)]
pub struct Face {
    /// Triangulation_ds_face_base_2.h:39, `V[3]`
    pub v: [Vertex_handle; 3],
    /// Triangulation_ds_face_base_2.h:40, `N[3]`
    pub n: [Face_handle; 3],
    /// Constrained_triangulation_face_base_2.h:44, `C[3]`
    pub c: [bool; 3],
}

impl Default for Face {
    fn default() -> Self {
        Face { v: [NULL_HANDLE; 3], n: [NULL_HANDLE; 3], c: [false; 3] }
    }
}

impl Face {
    /// Triangulation_ds_face_base_2.h:105-118 and Constrained_triangulation_face_base_2.h:64-70:
    /// the constraints start false.
    pub fn new(v0: Vertex_handle, v1: Vertex_handle, v2: Vertex_handle, n0: Face_handle, n1: Face_handle, n2: Face_handle) -> Self {
        Face { v: [v0, v1, v2], n: [n0, n1, n2], c: [false; 3] }
    }
    pub fn vertex(&self, i: i32) -> Vertex_handle {
        self.v[i as usize]
    }
    pub fn neighbor(&self, i: i32) -> Face_handle {
        self.n[i as usize]
    }
    pub fn set_vertex(&mut self, i: i32, v: Vertex_handle) {
        self.v[i as usize] = v;
    }
    pub fn set_neighbor(&mut self, i: i32, n: Face_handle) {
        self.n[i as usize] = n;
    }
    /// Triangulation_ds_face_base_2.h:139-143, `has_vertex(v)`
    pub fn has_vertex(&self, v: Vertex_handle) -> bool {
        self.v[0] == v || self.v[1] == v || self.v[2] == v
    }
    /// Triangulation_ds_face_base_2.h:166-174, `index(Vertex_handle)`
    pub fn index(&self, v: Vertex_handle) -> i32 {
        if v == self.v[0] {
            return 0;
        }
        if v == self.v[1] {
            return 1;
        }
        debug_assert_eq!(v, self.v[2]);
        2
    }
    /// Triangulation_ds_face_base_2.h:218-226, `index(Face_handle)`
    pub fn index_of_neighbor(&self, n: Face_handle) -> i32 {
        if n == self.n[0] {
            return 0;
        }
        if n == self.n[1] {
            return 1;
        }
        debug_assert_eq!(n, self.n[2]);
        2
    }
    /// Triangulation_ds_face_base_2.h:316-323, `dimension()`
    pub fn dimension(&self) -> i32 {
        if self.v[2] != NULL_HANDLE {
            2
        } else if self.v[1] != NULL_HANDLE {
            1
        } else {
            0
        }
    }
    /// Constrained_triangulation_face_base_2.h:117-122, `is_constrained(i)`
    pub fn is_constrained(&self, i: i32) -> bool {
        self.c[i as usize]
    }
    /// Constrained_triangulation_face_base_2.h:108-114, `set_constraint(i, b)`
    pub fn set_constraint(&mut self, i: i32, b: bool) {
        self.c[i as usize] = b;
    }
    /// Constrained_triangulation_face_base_2.h:125-131 on Triangulation_ds_face_base_2.h:287-294,
    /// `reorient()`: vertices, neighbours and constraints 0 and 1 exchanged.
    pub fn reorient(&mut self) {
        self.v.swap(0, 1);
        self.n.swap(0, 1);
        self.c.swap(0, 1);
    }
}

/// Triangulation_data_structure_2.h:56-370, `class Triangulation_data_structure_2<Vb, Fb>`
#[derive(Debug, Clone)]
pub struct Triangulation_data_structure_2<P: Clone = Point_2> {
    /// Triangulation_data_structure_2.h:105, `_dimension`
    dimension: i32,
    /// `_faces`
    pub faces: Compact_container<Face>,
    /// `_vertices`
    pub vertices: Compact_container<Vertex<P>>,
    /// the point a new vertex holds before `set_point` (CGAL's default-constructed point)
    default_point: P,
    /// The rank of each face block's address among the blocks' (by allocation index), where a
    /// face handle compares by address (`Time_stamper::less` without time stamps, Time_stamper.h
    /// 92-94), as the edge iterator does; blocks past the list follow it in allocation order.
    /// `None`: the blocks lie at increasing addresses.
    pub face_block_address_ranks: Option<Vec<usize>>,
}

impl Default for Triangulation_data_structure_2 {
    fn default() -> Self {
        Self::new()
    }
}

impl Triangulation_data_structure_2 {
    /// Triangulation_data_structure_2.h:378-383, `Triangulation_data_structure_2()`: dimension -2.
    pub fn new() -> Self {
        Self::with_default_point(Point_2::new(f64::INFINITY, f64::INFINITY))
    }
}

impl<P: Clone> Triangulation_data_structure_2<P> {
    /// `Triangulation_data_structure_2()` for a point type whose default-constructed value is
    /// `default_point`
    pub fn with_default_point(default_point: P) -> Self {
        Triangulation_data_structure_2 { dimension: -2, faces: Compact_container::new(), vertices: Compact_container::new(), default_point, face_block_address_ranks: None }
    }

    /// `Face_handle a < Face_handle b`: their addresses compared (Compact_container.h 1050-1056),
    /// a block's slots at increasing addresses, the blocks ranked by `face_block_address_ranks`
    pub fn face_handle_less(&self, a: Face_handle, b: Face_handle) -> bool {
        match &self.face_block_address_ranks {
            None => a < b,
            Some(ranks) => {
                let rank = |blk: usize| ranks.get(blk).copied().unwrap_or(blk.max(ranks.len()));
                let (ra, rb) = (rank(self.faces.block_index(a)), rank(self.faces.block_index(b)));
                ra < rb || (ra == rb && a < b)
            }
        }
    }

    pub fn dimension(&self) -> i32 {
        self.dimension
    }
    pub fn set_dimension(&mut self, n: i32) {
        self.dimension = n;
    }
    /// Triangulation_data_structure_2.h:141, `number_of_vertices()`
    pub fn number_of_vertices(&self) -> usize {
        self.vertices.size()
    }

    pub fn f(&self, f: Face_handle) -> &Face {
        self.faces.get(f)
    }
    pub fn fm(&mut self, f: Face_handle) -> &mut Face {
        self.faces.get_mut(f)
    }
    pub fn v(&self, v: Vertex_handle) -> &Vertex<P> {
        self.vertices.get(v)
    }
    pub fn vm(&mut self, v: Vertex_handle) -> &mut Vertex<P> {
        self.vertices.get_mut(v)
    }

    /// Triangulation_data_structure_2.h:248-260, `mirror_index(f, i)`
    pub fn mirror_index(&self, f: Face_handle, i: i32) -> i32 {
        let face = self.f(f);
        let n = face.neighbor(i);
        if face.dimension() == 1 {
            let j = self.f(n).index(face.vertex(if i == 0 { 1 } else { 0 }));
            return if j == 0 { 1 } else { 0 };
        }
        ccw(self.f(n).index(face.vertex(ccw(i))))
    }

    /// Triangulation_data_structure_2.h:240-246, `mirror_vertex(f, i)`
    pub fn mirror_vertex(&self, f: Face_handle, i: i32) -> Vertex_handle {
        let n = self.f(f).neighbor(i);
        self.f(n).vertex(self.mirror_index(f, i))
    }

    /// Triangulation_data_structure_2.h:262-270, `mirror_edge(e)`
    pub fn mirror_edge(&self, e: Edge) -> Edge {
        (self.f(e.0).neighbor(e.1), self.mirror_index(e.0, e.1))
    }

    /// Triangulation_data_structure_2.h:1390-1396, `create_vertex()`: `vertices().emplace()`
    pub fn create_vertex(&mut self) -> Vertex_handle {
        self.vertices.insert(Vertex { point: self.default_point.clone(), face: NULL_HANDLE, info: 0 })
    }

    /// Triangulation_data_structure_2.h:1487-1494, `create_face(v1, v2, v3)`
    pub fn create_face_vvv(&mut self, v1: Vertex_handle, v2: Vertex_handle, v3: Vertex_handle) -> Face_handle {
        self.faces.insert(Face::new(v1, v2, v3, NULL_HANDLE, NULL_HANDLE, NULL_HANDLE))
    }

    /// Triangulation_data_structure_2.h:1496-1505, `create_face(v1, v2, v3, f1, f2, f3)`
    pub fn create_face(&mut self, v1: Vertex_handle, v2: Vertex_handle, v3: Vertex_handle, f1: Face_handle, f2: Face_handle, f3: Face_handle) -> Face_handle {
        self.faces.insert(Face::new(v1, v2, v3, f1, f2, f3))
    }

    /// Triangulation_data_structure_2.h:1507-1517, `set_adjacency(f0, i0, f1, i1)`
    pub fn set_adjacency(&mut self, f0: Face_handle, i0: i32, f1: Face_handle, i1: i32) {
        debug_assert!(f0 != f1);
        self.fm(f0).set_neighbor(i0, f1);
        self.fm(f1).set_neighbor(i1, f0);
    }

    /// Triangulation_data_structure_2.h:1519-1528, `delete_face(f)`
    pub fn delete_face(&mut self, f: Face_handle) {
        self.faces.erase(f);
    }

    /// Triangulation_data_structure_2.h:896-930, `flip(f, i)`
    pub fn flip(&mut self, f: Face_handle, i: i32) {
        debug_assert_eq!(self.dimension, 2);
        let n = self.f(f).neighbor(i);
        let ni = self.mirror_index(f, i);

        let v_cw = self.f(f).vertex(cw(i));
        let v_ccw = self.f(f).vertex(ccw(i));

        // bl == bottom left, tr == top right
        let tr = self.f(f).neighbor(ccw(i));
        let tri = self.mirror_index(f, ccw(i));
        let bl = self.f(n).neighbor(ccw(ni));
        let bli = self.mirror_index(n, ccw(ni));

        let nv = self.f(n).vertex(ni);
        self.fm(f).set_vertex(cw(i), nv);
        let fv = self.f(f).vertex(i);
        self.fm(n).set_vertex(cw(ni), fv);

        // update the neighborhood relations
        self.set_adjacency(f, i, bl, bli);
        self.set_adjacency(f, ccw(i), n, ccw(ni));
        self.set_adjacency(n, ni, tr, tri);

        if self.v(v_cw).face() == f {
            self.vm(v_cw).set_face(n);
        }
        if self.v(v_ccw).face() == n {
            self.vm(v_ccw).set_face(f);
        }
    }

    /// Triangulation_data_structure_2.h:932-940, `insert_first()`
    pub fn insert_first(&mut self) -> Vertex_handle {
        debug_assert!(self.number_of_vertices() == 0 && self.dimension == -2);
        self.insert_dim_up(NULL_HANDLE, true)
    }

    /// Triangulation_data_structure_2.h:942-950, `insert_second()`
    pub fn insert_second(&mut self) -> Vertex_handle {
        debug_assert!(self.number_of_vertices() == 1 && self.dimension == -1);
        self.insert_dim_up(NULL_HANDLE, true)
    }

    /// Triangulation_data_structure_2.h:953-990, `insert_in_face(f)`: the new vertex replaces
    /// `f->vertex(0)` in `f`.
    pub fn insert_in_face(&mut self, f: Face_handle) -> Vertex_handle {
        debug_assert!(f != NULL_HANDLE && self.dimension == 2);
        let v = self.create_vertex();

        let v0 = self.f(f).vertex(0);
        let v2 = self.f(f).vertex(2);
        let v1 = self.f(f).vertex(1);

        let n1 = self.f(f).neighbor(1);
        let n2 = self.f(f).neighbor(2);

        let f1 = self.create_face(v0, v, v2, f, n1, NULL_HANDLE);
        let f2 = self.create_face(v0, v1, v, f, NULL_HANDLE, n2);

        self.set_adjacency(f1, 2, f2, 1);
        if n1 != NULL_HANDLE {
            let i1 = self.mirror_index(f, 1);
            self.fm(n1).set_neighbor(i1, f1);
        }
        if n2 != NULL_HANDLE {
            let i2 = self.mirror_index(f, 2);
            self.fm(n2).set_neighbor(i2, f2);
        }

        self.fm(f).set_vertex(0, v);
        self.fm(f).set_neighbor(1, f1);
        self.fm(f).set_neighbor(2, f2);

        if self.v(v0).face() == f {
            self.vm(v0).set_face(f2);
        }
        self.vm(v).set_face(f);
        v
    }

    /// Triangulation_data_structure_2.h:993-1025, `insert_in_edge(f, i)`
    pub fn insert_in_edge(&mut self, f: Face_handle, i: i32) -> Vertex_handle {
        debug_assert!(f != NULL_HANDLE && self.dimension >= 1);
        let v;
        if self.dimension == 1 {
            v = self.create_vertex();
            let ff = self.f(f).neighbor(0);
            let vv = self.f(f).vertex(1);
            let g = self.create_face(v, vv, NULL_HANDLE, ff, f, NULL_HANDLE);
            self.fm(f).set_vertex(1, v);
            self.fm(f).set_neighbor(0, g);
            self.fm(ff).set_neighbor(1, g);
            self.vm(v).set_face(g);
            self.vm(vv).set_face(ff);
        } else {
            let n = self.f(f).neighbor(i);
            let in_ = self.mirror_index(f, i);
            v = self.insert_in_face(f);
            self.flip(n, in_);
        }
        v
    }

    /// Triangulation_data_structure_2.h:1028-1127, `insert_dim_up(w, orient)`
    pub fn insert_dim_up(&mut self, w: Vertex_handle, orient: bool) -> Vertex_handle {
        let v = self.create_vertex();
        let d = self.dimension + 1;
        self.set_dimension(d);
        let dim = self.dimension;
        match dim {
            -1 => {
                let f1 = self.create_face_vvv(v, NULL_HANDLE, NULL_HANDLE);
                self.vm(v).set_face(f1);
            }
            0 => {
                let f1 = self.faces.iter().next().expect("the face of dimension -1");
                let f2 = self.create_face_vvv(v, NULL_HANDLE, NULL_HANDLE);
                self.set_adjacency(f1, 0, f2, 0);
                self.vm(v).set_face(f2);
            }
            1 | 2 => {
                let faces_list: Vec<Face_handle> = self.faces.iter().collect();
                let mut to_delete: Vec<Face_handle> = Vec::new();
                for &f in &faces_list {
                    let fr = self.f(f).clone();
                    let g = self.create_face(fr.v[0], fr.v[1], fr.v[2], fr.n[0], fr.n[1], fr.n[2]);
                    self.fm(f).set_vertex(dim, v);
                    self.fm(g).set_vertex(dim, w);
                    self.set_adjacency(f, dim, g, dim);
                    if self.f(f).has_vertex(w) {
                        to_delete.push(g); // flat face to delete
                    }
                }
                for &f in &faces_list {
                    let g = self.f(f).neighbor(dim);
                    for j in 0..dim {
                        let fj = self.f(f).neighbor(j);
                        let nn = self.f(fj).neighbor(dim);
                        self.fm(g).set_neighbor(j, nn);
                    }
                }
                // couldn't unify the code for reorientation mater
                if dim == 1 {
                    if orient {
                        self.fm(faces_list[0]).reorient();
                        let n1 = self.f(faces_list[1]).neighbor(1);
                        self.fm(n1).reorient();
                    } else {
                        let n1 = self.f(faces_list[0]).neighbor(1);
                        self.fm(n1).reorient();
                        self.fm(faces_list[1]).reorient();
                    }
                } else {
                    for &f in &faces_list {
                        if orient {
                            let n2 = self.f(f).neighbor(2);
                            self.fm(n2).reorient();
                        } else {
                            self.fm(f).reorient();
                        }
                    }
                }
                for &f in &to_delete {
                    let j = if self.f(f).vertex(0) == w { 0 } else { 1 };
                    let f1 = self.f(f).neighbor(dim);
                    let i1 = self.mirror_index(f, dim);
                    let f2 = self.f(f).neighbor(j);
                    let i2 = self.mirror_index(f, j);
                    self.set_adjacency(f1, i1, f2, i2);
                    self.delete_face(f);
                }
                self.vm(v).set_face(faces_list[0]);
            }
            _ => panic!("insert_dim_up: dimension {dim}"),
        }
        v
    }

    /// Triangulation_data_structure_2.h:826-851, `is_edge(va, vb, fr, i)`: the edge with `fr` on
    /// the right of a->b.
    pub fn is_edge(&self, va: Vertex_handle, vb: Vertex_handle) -> Option<(Face_handle, i32)> {
        let mut fc = self.v(va).face();
        let start = fc;
        if fc == NULL_HANDLE {
            return None;
        }
        loop {
            let inda = self.f(fc).index(va);
            let indb = if self.dimension == 2 { cw(inda) } else { 1 - inda };
            if self.f(fc).vertex(indb) == vb {
                return Some((fc, 3 - inda - indb));
            }
            fc = self.f(fc).neighbor(indb); // turns ccw around va
            if fc == start {
                return None;
            }
        }
    }
}
