//! CGAL/Triangulation_data_structure_3.h (CGAL 5.4) with TDS_3/internal/Triangulation_ds_circulators_3.h,
//! TDS_3/internal/Triangulation_ds_iterators_3.h, Triangulation_utils_3.h and the cell / vertex
//! bases `Triangulation_ds_cell_base_3` and `Triangulation_vertex_base_with_info_3<int>`: the members
//! that `Delaunay_triangulation_3`'s insertion and `Triangulate_hole_polyline_DT` reach (insertion
//! of points, the conflict-zone star, the circulators around an edge, the edge iterator).
//!
//! Cells and vertices live in `Compact_container`s, so a new cell takes the slot CGAL's container
//! gives it and every iterator visits the cells in CGAL's order. A cell handle compares by address
//! (`Time_stamper::less` without time stamps: the bases have none), which the edge iterator uses to
//! report each edge once: within a block the slots lie at increasing addresses, the blocks are
//! ranked by `cell_block_address_ranks` (`None`: the blocks lie at increasing addresses, the default
//! a caller without the allocator's addresses takes).

use crate::compact_container::Compact_container;
use crate::exact_predicates_inexact_constructions_kernel::Point_3;

/// A vertex handle: the vertex's slot in its `Compact_container`
pub type Vertex_handle = usize;
/// A cell handle: the cell's slot in its `Compact_container`
pub type Cell_handle = usize;
/// `Vertex_handle()` / `Cell_handle()`
pub const NULL_HANDLE: usize = usize::MAX;

/// Triangulation_data_structure_3.h `typedef Triple<Cell_handle, int, int> Edge`
pub type Edge = (Cell_handle, i32, i32);
/// Triangulation_data_structure_3.h `typedef std::pair<Cell_handle, int> Facet`
pub type Facet = (Cell_handle, i32);

/// Triangulation_utils_3.h:37-41, `tab_next_around_edge`
const TAB_NEXT_AROUND_EDGE: [[i32; 4]; 4] = [[5, 2, 3, 1], [3, 5, 0, 2], [1, 3, 5, 0], [2, 0, 1, 5]];
/// Triangulation_utils_3.h:44-49, `tab_vertex_triple_index`
const TAB_VERTEX_TRIPLE_INDEX: [[i32; 3]; 4] = [[1, 3, 2], [0, 2, 3], [0, 3, 1], [0, 1, 2]];

/// Triangulation_utils_3.h:76-86, `next_around_edge(i, j)`: the index of the next cell when turning
/// around the oriented edge vertex(i) vertex(j)
pub fn next_around_edge(i: i32, j: i32) -> i32 {
    debug_assert!((0..4).contains(&i) && (0..4).contains(&j) && i != j);
    TAB_NEXT_AROUND_EDGE[i as usize][j as usize]
}

/// Triangulation_utils_3.h, `vertex_triple_index(i, j)`
pub fn vertex_triple_index(i: i32, j: i32) -> i32 {
    TAB_VERTEX_TRIPLE_INDEX[i as usize][j as usize]
}

/// Triangulation_utils_3.h (copied from Triangulation_utils_2.h), `ccw(i)`
pub fn ccw(i: i32) -> i32 {
    [1, 2, 0][i as usize]
}

/// Triangulation_utils_3.h, `cw(i)`
pub fn cw(i: i32) -> i32 {
    [2, 0, 1][i as usize]
}

/// Triangulation_ds_cell_base_3.h's `TDS_data` (Triangulation_data_structure_3.h:113-133): the
/// conflict flag of a cell
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tds_data {
    Clear,
    In_conflict,
    On_boundary,
}

/// Triangulation_ds_cell_base_3.h (with `Delaunay_triangulation_cell_base_3`, which adds nothing
/// stored): four vertices, four neighbors, the TDS data
#[derive(Debug, Clone)]
pub struct Tds3_cell {
    pub v: [Vertex_handle; 4],
    pub n: [Cell_handle; 4],
    pub tds_data: Tds_data,
}

/// Triangulation_ds_vertex_base_3.h + Triangulation_vertex_base_3.h +
/// Triangulation_vertex_base_with_info_3.h (`Info = int`): an incident cell, the point, the info
#[derive(Debug, Clone)]
pub struct Tds3_vertex {
    pub cell: Cell_handle,
    pub point: Point_3,
    pub info: i32,
}

/// Triangulation_data_structure_3.h:72-1680, `class Triangulation_data_structure_3<Vb, Cb, Sequential_tag>`
#[derive(Debug, Clone)]
pub struct Triangulation_data_structure_3 {
    /// `_dimension`
    pub dimension: i32,
    /// `_cells`
    pub cells: Compact_container<Tds3_cell>,
    /// `_vertices`
    pub vertices: Compact_container<Tds3_vertex>,
    /// The rank of each cell block's address among the blocks' (by allocation index); `None`: the
    /// blocks lie at increasing addresses.
    pub cell_block_address_ranks: Option<Vec<usize>>,
}

impl Default for Triangulation_data_structure_3 {
    fn default() -> Self {
        Self::new()
    }
}

impl Triangulation_data_structure_3 {
    /// Triangulation_data_structure_3.h:231-234, `Triangulation_data_structure_3()`: dimension -2
    pub fn new() -> Self {
        Triangulation_data_structure_3 { dimension: -2, cells: Compact_container::new(), vertices: Compact_container::new(), cell_block_address_ranks: None }
    }

    /// `dimension()`
    pub fn dimension(&self) -> i32 {
        self.dimension
    }

    /// `set_dimension(n)`
    pub fn set_dimension(&mut self, n: i32) {
        self.dimension = n;
    }

    /// `Cell_handle a < Cell_handle b`: the cells' addresses compared (Compact_container.h 1050-1056)
    pub fn cell_less(&self, a: Cell_handle, b: Cell_handle) -> bool {
        match &self.cell_block_address_ranks {
            None => a < b,
            Some(ranks) => {
                let (ba, bb) = (self.cells.block_index(a), self.cells.block_index(b));
                if ba == bb {
                    a < b
                } else {
                    ranks[ba] < ranks[bb]
                }
            }
        }
    }

    /// `c->vertex(i)`
    pub fn vertex(&self, c: Cell_handle, i: i32) -> Vertex_handle {
        self.cells[c].v[i as usize]
    }

    /// `c->neighbor(i)`
    pub fn neighbor(&self, c: Cell_handle, i: i32) -> Cell_handle {
        self.cells[c].n[i as usize]
    }

    /// `c->set_vertex(i, v)`
    pub fn set_vertex(&mut self, c: Cell_handle, i: i32, v: Vertex_handle) {
        self.cells[c].v[i as usize] = v;
    }

    /// `c->set_neighbor(i, n)`
    pub fn set_neighbor(&mut self, c: Cell_handle, i: i32, n: Cell_handle) {
        self.cells[c].n[i as usize] = n;
    }

    /// `v->cell()`
    pub fn v_cell(&self, v: Vertex_handle) -> Cell_handle {
        self.vertices[v].cell
    }

    /// `v->set_cell(c)`
    pub fn set_cell(&mut self, v: Vertex_handle, c: Cell_handle) {
        self.vertices[v].cell = c;
    }

    /// `v->point()`
    pub fn point(&self, v: Vertex_handle) -> &Point_3 {
        &self.vertices[v].point
    }

    /// Triangulation_ds_cell_base_3.h:105-117, `c->index(v)`
    pub fn index(&self, c: Cell_handle, v: Vertex_handle) -> i32 {
        let cv = &self.cells[c].v;
        if v == cv[0] {
            return 0;
        }
        if v == cv[1] {
            return 1;
        }
        if v == cv[2] {
            return 2;
        }
        debug_assert!(v == cv[3]);
        3
    }

    /// Triangulation_ds_cell_base_3.h:153-165, `c->index(n)` of a neighbor
    pub fn index_cell(&self, c: Cell_handle, n: Cell_handle) -> i32 {
        let cn = &self.cells[c].n;
        if n == cn[0] {
            return 0;
        }
        if n == cn[1] {
            return 1;
        }
        if n == cn[2] {
            return 2;
        }
        debug_assert!(n == cn[3]);
        3
    }

    /// Triangulation_ds_cell_base_3.h:119-151, `c->has_vertex(v, i)`
    pub fn has_vertex(&self, c: Cell_handle, v: Vertex_handle) -> Option<i32> {
        let cv = &self.cells[c].v;
        (0..4).find(|&i| cv[i] == v).map(|i| i as i32)
    }

    /// Triangulation_ds_cell_base_3.h, `c->has_neighbor(n)`
    pub fn has_neighbor(&self, c: Cell_handle, n: Cell_handle) -> bool {
        self.cells[c].n.contains(&n)
    }

    /// `mirror_index(c, i)`: `c->neighbor(i)->index(c)`
    pub fn mirror_index(&self, c: Cell_handle, i: i32) -> i32 {
        self.index_cell(self.neighbor(c, i), c)
    }

    /// `mirror_facet(f)`
    pub fn mirror_facet(&self, f: Facet) -> Facet {
        let n = self.neighbor(f.0, f.1);
        (n, self.index_cell(n, f.0))
    }

    /// `create_vertex()`: `vertices().emplace()`
    pub fn create_vertex(&mut self) -> Vertex_handle {
        self.vertices.insert(Tds3_vertex { cell: NULL_HANDLE, point: [0.0; 3], info: 0 })
    }

    /// `create_cell(v0, v1, v2, v3)`: `cells().emplace(v0, v1, v2, v3)`
    pub fn create_cell4(&mut self, v0: Vertex_handle, v1: Vertex_handle, v2: Vertex_handle, v3: Vertex_handle) -> Cell_handle {
        self.cells.insert(Tds3_cell { v: [v0, v1, v2, v3], n: [NULL_HANDLE; 4], tds_data: Tds_data::Clear })
    }

    /// `create_cell()`
    pub fn create_cell(&mut self) -> Cell_handle {
        self.create_cell4(NULL_HANDLE, NULL_HANDLE, NULL_HANDLE, NULL_HANDLE)
    }

    /// `create_face(v0, v1, v2)`: `create_cell(v0, v1, v2, Vertex_handle())`
    pub fn create_face(&mut self, v0: Vertex_handle, v1: Vertex_handle, v2: Vertex_handle) -> Cell_handle {
        self.create_cell4(v0, v1, v2, NULL_HANDLE)
    }

    /// `delete_cells(begin, end)`: each erased in turn
    pub fn delete_cells(&mut self, cells: &[Cell_handle]) {
        for &c in cells {
            self.cells.erase(c);
        }
    }

    /// `set_adjacency(c0, i0, c1, i1)`
    pub fn set_adjacency(&mut self, c0: Cell_handle, i0: i32, c1: Cell_handle, i1: i32) {
        self.set_neighbor(c0, i0, c1);
        self.set_neighbor(c1, i1, c0);
    }

    /// Triangulation_data_structure_3.h:1666-1674, `change_orientation(c)`
    pub fn change_orientation(&mut self, c: Cell_handle) {
        let cell = &mut self.cells[c];
        cell.v.swap(0, 1);
        cell.n.swap(0, 1);
    }

    /// Triangulation_data_structure_3.h:640-646, `reorient()`
    pub fn reorient(&mut self) {
        debug_assert!(self.dimension >= 1);
        let all: Vec<Cell_handle> = self.cells.iter().collect();
        for c in all {
            self.change_orientation(c);
        }
    }

    /// Triangulation_data_structure_3.h:1591-1594, `is_small_hole(s)`: at most
    /// `maximal_nb_of_facets_of_small_hole` (128) facets
    pub fn is_small_hole(&self, s: usize) -> bool {
        s <= 128
    }

    /// Triangulation_data_structure_3.h:502-520, `_insert_in_hole(cell_begin, cell_end, begin, i, newv)`
    pub fn insert_in_hole_marked(&mut self, cells: &[Cell_handle], begin: Cell_handle, i: i32, newv: Vertex_handle) -> Vertex_handle {
        let cnew = if self.dimension == 3 { self.create_star_3(newv, begin, i, -1) } else { self.create_star_2(newv, begin, i) };
        self.set_cell(newv, cnew);
        self.delete_cells(cells);
        newv
    }

    /// Triangulation_data_structure_3.h:551-608, `_insert_in_small_hole(cells, facets)`: one new cell
    /// per boundary facet in the facets' order, then the new cells glued along their common edges
    /// (the pairing order of the thread-local map changes no adjacency), the conflict cells deleted
    pub fn insert_in_small_hole(&mut self, cells: &[Cell_handle], facets: &[Facet]) -> Vertex_handle {
        let nv = self.create_vertex();
        let mut new_cells: Vec<Cell_handle> = Vec::with_capacity(facets.len());
        // (u, v) -> (local facet index, index in the new cell) of the vertex pair map
        let mut vertex_pair_facet_map: Vec<((Vertex_handle, Vertex_handle), (usize, i32))> = Vec::new();
        for &fct in facets {
            let f = self.mirror_facet(fct);
            self.cells[f.0].tds_data = Tds_data::Clear; // was on boundary
            let u = self.vertex(f.0, vertex_triple_index(f.1, 0));
            let v = self.vertex(f.0, vertex_triple_index(f.1, 1));
            let w = self.vertex(f.0, vertex_triple_index(f.1, 2));
            self.set_cell(u, f.0);
            self.set_cell(v, f.0);
            self.set_cell(w, f.0);
            let nc = self.create_cell4(v, u, w, nv);
            let local_facet_index = new_cells.len();
            new_cells.push(nc);
            self.set_cell(nv, nc);
            self.set_neighbor(nc, 3, f.0);
            self.set_neighbor(f.0, f.1, nc);

            vertex_pair_facet_map.push(((u, v), (local_facet_index, self.index(nc, w))));
            vertex_pair_facet_map.push(((v, w), (local_facet_index, self.index(nc, u))));
            vertex_pair_facet_map.push(((w, u), (local_facet_index, self.index(nc, v))));
        }

        for k in 0..vertex_pair_facet_map.len() {
            let ((a, b), (lf, li)) = vertex_pair_facet_map[k];
            if a < b {
                let p = vertex_pair_facet_map.iter().find(|e| e.0 == (b, a)).expect("the opposite half-edge").1;
                let f = (new_cells[lf], li);
                let n = (new_cells[p.0], p.1);
                self.set_neighbor(f.0, f.1, n.0);
                self.set_neighbor(n.0, n.1, f.0);
            }
        }
        for &c in cells {
            self.cells[c].tds_data = Tds_data::Clear; // was in conflict
        }
        self.delete_cells(cells);
        nv
    }

    /// Triangulation_data_structure_3.h:1755-1809, `recursive_create_star_3(v, c, li, prev_ind2, depth)`
    /// (`create_star_3(v, c, li, prev_ind2)` with depth 0)
    pub fn create_star_3(&mut self, v: Vertex_handle, c: Cell_handle, li: i32, prev_ind2: i32) -> Cell_handle {
        self.recursive_create_star_3(v, c, li, prev_ind2, 0)
    }

    fn recursive_create_star_3(&mut self, v: Vertex_handle, c: Cell_handle, li: i32, prev_ind2: i32, depth: i32) -> Cell_handle {
        if depth == 100 {
            return self.non_recursive_create_star_3(v, c, li, prev_ind2);
        }
        let cv = self.cells[c].v;
        let cnew = self.create_cell4(cv[0], cv[1], cv[2], cv[3]);
        self.set_vertex(cnew, li, v);
        let c_li = self.neighbor(c, li);
        let idx = self.index_cell(c_li, c);
        self.set_adjacency(cnew, li, c_li, idx);

        // Look for the other neighbors of cnew.
        for ii in 0..4 {
            if ii == prev_ind2 || self.neighbor(cnew, ii) != NULL_HANDLE {
                continue;
            }
            let vii = self.vertex(cnew, ii);
            self.set_cell(vii, cnew);

            // Indices of the vertices of cnew such that ii,vj1,vj2,li positive.
            let vj1 = self.vertex(c, next_around_edge(ii, li));
            let vj2 = self.vertex(c, next_around_edge(li, ii));
            let mut cur = c;
            let mut zz = ii;
            let mut n = self.neighbor(cur, zz);
            // turn around the oriented edge vj1 vj2
            while self.cells[n].tds_data == Tds_data::In_conflict {
                debug_assert!(n != c);
                cur = n;
                zz = next_around_edge(self.index(n, vj1), self.index(n, vj2));
                n = self.neighbor(cur, zz);
            }
            // Now n is outside region, cur is inside.
            self.cells[n].tds_data = Tds_data::Clear; // Reset the flag for boundary cells.

            let jj1 = self.index(n, vj1);
            let jj2 = self.index(n, vj2);
            let vvv = self.vertex(n, next_around_edge(jj1, jj2));
            let mut nnn = self.neighbor(n, next_around_edge(jj2, jj1));
            let zzz = self.index(nnn, vvv);
            if nnn == cur {
                // Neighbor relation is reciprocal, ie
                // the cell we are looking for is not yet created.
                nnn = self.recursive_create_star_3(v, nnn, zz, zzz, depth + 1);
            }

            self.set_adjacency(nnn, zzz, cnew, ii);
        }

        cnew
    }

    /// Triangulation_data_structure_3.h:1812-1888, `non_recursive_create_star_3(v, c, li, prev_ind2)`
    /// with the `iAdjacency_info` stack (204-226)
    fn non_recursive_create_star_3(&mut self, v: Vertex_handle, mut c: Cell_handle, mut li: i32, mut prev_ind2: i32) -> Cell_handle {
        let cv = self.cells[c].v;
        let mut cnew = self.create_cell4(cv[0], cv[1], cv[2], cv[3]);
        self.set_vertex(cnew, li, v);
        let mut c_li = self.neighbor(c, li);
        let idx = self.index_cell(c_li, c);
        self.set_adjacency(cnew, li, c_li, idx);

        // iAdjacency_info(v1, v2, v3, v4, v5, v6): (zzz, cnew, ii, c, li, prev_ind2)
        let mut adjacency_info_stack: Vec<(i32, Cell_handle, i32, Cell_handle, i32, i32)> = Vec::new();

        let mut ii = 0;
        loop {
            // Look for the other neighbors of cnew.
            if !(ii == prev_ind2 || self.neighbor(cnew, ii) != NULL_HANDLE) {
                let vii = self.vertex(cnew, ii);
                self.set_cell(vii, cnew);

                // Indices of the vertices of cnew such that ii,vj1,vj2,li positive.
                let vj1 = self.vertex(c, next_around_edge(ii, li));
                let vj2 = self.vertex(c, next_around_edge(li, ii));
                let mut cur = c;
                let mut zz = ii;
                let mut n = self.neighbor(cur, zz);
                // turn around the oriented edge vj1 vj2
                while self.cells[n].tds_data == Tds_data::In_conflict {
                    cur = n;
                    zz = next_around_edge(self.index(n, vj1), self.index(n, vj2));
                    n = self.neighbor(cur, zz);
                }
                // Now n is outside region, cur is inside.
                self.cells[n].tds_data = Tds_data::Clear; // Reset the flag for boundary cells.

                let jj1 = self.index(n, vj1);
                let jj2 = self.index(n, vj2);
                let vvv = self.vertex(n, next_around_edge(jj1, jj2));
                let nnn = self.neighbor(n, next_around_edge(jj2, jj1));
                let zzz = self.index(nnn, vvv);
                if nnn == cur {
                    // Neighbor relation is reciprocal, ie
                    // the cell we are looking for is not yet created.
                    //re-run the loop
                    adjacency_info_stack.push((zzz, cnew, ii, c, li, prev_ind2));
                    c = nnn;
                    li = zz;
                    prev_ind2 = zzz;
                    ii = 0;
                    //copy-pasted from beginning to avoid if ii==0
                    let cv = self.cells[c].v;
                    cnew = self.create_cell4(cv[0], cv[1], cv[2], cv[3]);
                    self.set_vertex(cnew, li, v);
                    c_li = self.neighbor(c, li);
                    let idx = self.index_cell(c_li, c);
                    self.set_adjacency(cnew, li, c_li, idx);
                    continue;
                }
                self.set_adjacency(nnn, zzz, cnew, ii);
            }
            loop {
                ii += 1;
                if ii != 4 {
                    break;
                }
                let Some(top) = adjacency_info_stack.pop() else {
                    return cnew;
                };
                let nnn = cnew;
                // update_variables(zzz, cnew, ii, c, li, prev_ind2)
                let zzz = top.0;
                cnew = top.1;
                ii = top.2;
                c = top.3;
                li = top.4;
                prev_ind2 = top.5;
                self.set_adjacency(nnn, zzz, cnew, ii);
            }
        }
    }

    /// Triangulation_data_structure_3.h:1889-1932, `create_star_2(v, c, li)`
    pub fn create_star_2(&mut self, v: Vertex_handle, c: Cell_handle, li: i32) -> Cell_handle {
        debug_assert!(self.dimension == 2);
        let mut cnew;

        // i1 i2 such that v,i1,i2 positive
        let mut i1 = ccw(li);
        // traversal of the boundary of region in ccw order to create all
        // the new facets
        let mut bound = c;
        let mut v1 = self.vertex(c, i1);
        let ind = self.index_cell(self.neighbor(c, li), c); // to be able to find the
        // first cell that will be created
        let mut pnew = NULL_HANDLE;
        loop {
            let mut cur = bound;
            // turn around v2 until we reach the boundary of region
            while self.cells[self.neighbor(cur, cw(i1))].tds_data == Tds_data::In_conflict {
                // neighbor in conflict
                cur = self.neighbor(cur, cw(i1));
                i1 = self.index(cur, v1);
            }
            let nb = self.neighbor(cur, cw(i1));
            self.cells[nb].tds_data = Tds_data::Clear;
            // here cur has an edge on the boundary of region
            let w = self.vertex(cur, ccw(i1));
            cnew = self.create_face(v, v1, w);
            let nbi = self.index_cell(nb, cur);
            self.set_adjacency(cnew, 0, nb, nbi);
            self.set_neighbor(cnew, 1, NULL_HANDLE);
            self.set_neighbor(cnew, 2, pnew);
            // pnew is null at the first iteration
            self.set_cell(v1, cnew);
            if pnew != NULL_HANDLE {
                self.set_neighbor(pnew, 1, cnew);
            }

            bound = cur;
            i1 = ccw(i1);
            v1 = self.vertex(bound, i1);
            pnew = cnew;
            if v1 == self.vertex(c, ccw(li)) {
                break;
            }
        }
        // missing neighbors between the first and the last created cells
        let cur = self.neighbor(self.neighbor(c, li), ind); // first created cell
        self.set_adjacency(cnew, 1, cur, 2);
        cnew
    }

    /// Triangulation_data_structure_3.h:2930-3010, `insert_in_edge(c, i, j)`
    pub fn insert_in_edge(&mut self, c: Cell_handle, i: i32, j: i32) -> Vertex_handle {
        debug_assert!(c != NULL_HANDLE && i != j && self.dimension >= 1);
        match self.dimension {
            3 => {
                let mut cells: Vec<Cell_handle> = Vec::with_capacity(32);
                let mut ccir = Cell_circulator::new(self, c, i, j);
                loop {
                    let cc = ccir.pos;
                    cells.push(cc);
                    self.cells[cc].tds_data = Tds_data::In_conflict;
                    ccir.increment(self);
                    if c == ccir.pos {
                        break;
                    }
                }
                let newv = self.create_vertex();
                self.insert_in_hole_marked(&cells, c, i, newv)
            }
            2 => {
                let v = self.create_vertex();
                let k = 3 - i - j; // index of the third vertex of the facet
                let d = self.neighbor(c, k);
                let kd = self.index_cell(d, c);
                let id = self.index(d, self.vertex(c, i));
                let jd = self.index(d, self.vertex(c, j));

                let cnew = self.create_cell();
                let ci = self.vertex(c, i);
                self.set_vertex(cnew, i, ci);
                self.set_cell(ci, cnew);
                self.set_vertex(cnew, j, v);
                let ck = self.vertex(c, k);
                self.set_vertex(cnew, k, ck);
                self.set_vertex(c, i, v);

                let dnew = self.create_cell();
                let did = self.vertex(d, id);
                self.set_vertex(dnew, id, did);
                // d->vertex(id)->cell() is cnew OK
                self.set_vertex(dnew, jd, v);
                let dkd = self.vertex(d, kd);
                self.set_vertex(dnew, kd, dkd);
                self.set_vertex(d, id, v);

                let nj = self.neighbor(c, j);
                self.set_adjacency(cnew, i, c, j);
                let njc = self.index_cell(nj, c);
                self.set_adjacency(cnew, j, nj, njc);

                let nj = self.neighbor(d, jd);
                self.set_adjacency(dnew, id, d, jd);
                let njd = self.index_cell(nj, d);
                self.set_adjacency(dnew, jd, nj, njd);

                self.set_adjacency(cnew, k, dnew, kd);

                self.set_cell(v, cnew);
                v
            }
            _ => {
                // case 1:
                let v = self.create_vertex();
                let c1 = self.vertex(c, 1);
                let cnew = self.create_face(v, c1, NULL_HANDLE);
                self.set_cell(c1, cnew);
                self.set_vertex(c, 1, v);
                let c0 = self.neighbor(c, 0);
                self.set_adjacency(cnew, 0, c0, 1);
                self.set_adjacency(cnew, 1, c, 0);

                self.set_cell(v, cnew);
                v
            }
        }
    }

    /// Triangulation_data_structure_3.h:3012-3180, `insert_increase_dimension(star)`
    pub fn insert_increase_dimension(&mut self, star: Vertex_handle) -> Vertex_handle {
        debug_assert!(self.dimension < 3);

        let v = self.create_vertex();

        let dim = self.dimension;
        // this is set now, so that it becomes allowed to reorient
        // new facets or cells by iterating on them (otherwise the
        // dimension is too small)
        self.set_dimension(dim + 1);

        match dim {
            -2 => {
                // insertion of the first vertex
                // ( geometrically : infinite vertex )
                let c = self.create_face(v, NULL_HANDLE, NULL_HANDLE);
                self.set_cell(v, c);
            }
            -1 => {
                // insertion of the second vertex
                // ( geometrically : first finite vertex )
                let d = self.create_face(v, NULL_HANDLE, NULL_HANDLE);
                self.set_cell(v, d);
                let sc = self.v_cell(star);
                self.set_adjacency(d, 0, sc, 0);
            }
            0 => {
                // insertion of the third vertex
                // ( geometrically : second finite vertex )
                let c = self.v_cell(star);
                let d = self.neighbor(c, 0);

                let d0 = self.vertex(d, 0);
                self.set_vertex(c, 1, d0);
                self.set_vertex(d, 1, v);
                self.set_neighbor(d, 1, c);
                let e = self.create_face(v, star, NULL_HANDLE);
                self.set_adjacency(e, 0, c, 1);
                self.set_adjacency(e, 1, d, 0);

                self.set_cell(v, d);
            }
            1 => {
                // general case : 4th vertex ( geometrically : 3rd finite vertex )
                // degenerate cases geometrically : 1st non collinear vertex
                let c = self.v_cell(star);
                let i = self.index(c, star); // i== 0 or 1
                debug_assert!(i == 0 || i == 1);
                let j = if i == 0 { 1 } else { 0 };
                let d = self.neighbor(c, j);

                self.set_vertex(c, 2, v);

                let mut e = self.neighbor(c, i);
                let mut cnew = c;
                let mut enew = NULL_HANDLE;

                while e != d {
                    enew = self.create_cell();
                    let ej = self.vertex(e, j);
                    let ei = self.vertex(e, i);
                    self.set_vertex(enew, i, ej);
                    self.set_vertex(enew, j, ei);
                    self.set_vertex(enew, 2, star);

                    self.set_adjacency(enew, i, cnew, j);
                    // false at the first iteration of the loop where it should
                    // be neighbor 2
                    // it is corrected after the loop
                    self.set_adjacency(enew, 2, e, 2);
                    // neighbor j will be set during next iteration of the loop

                    self.set_vertex(e, 2, v);

                    e = self.neighbor(e, i);
                    cnew = enew;
                }

                self.set_vertex(d, 2, v);
                self.set_adjacency(enew, j, d, 2);

                // corrections for star->cell() :
                let c = self.v_cell(star);
                let ci2 = self.neighbor(self.neighbor(c, i), 2);
                self.set_neighbor(c, 2, ci2);
                self.set_neighbor(c, j, d);

                self.set_cell(v, d);
            }
            2 => {
                // general case : 5th vertex ( geometrically : 4th finite vertex )
                // degenerate cases : geometrically 1st non coplanar vertex
                let mut new_cells: Vec<Cell_handle> = Vec::with_capacity(16);

                // Cell_iterator it = cells_begin(): the slots in the container's order, new
                // blocks included as the iterator reaches them
                let first = self.cells.iter().next().expect("at least one cell");
                self.set_cell(v, first); // ok since there is at least one ``cell''
                let mut it = 0;
                while it < self.cells.capacity() {
                    if !self.cells.is_used(it) {
                        it += 1;
                        continue;
                    }
                    // Here we must be careful since we create_cells in a loop controlled
                    // by an iterator.  So we first take care of the cells newly created
                    // by the following test :
                    if self.neighbor(it, 0) == NULL_HANDLE {
                        it += 1;
                        continue;
                    }
                    self.set_neighbor(it, 3, NULL_HANDLE);
                    self.set_vertex(it, 3, v);
                    if self.has_vertex(it, star).is_none() {
                        let iv = self.cells[it].v;
                        let cnew = self.create_cell4(iv[0], iv[2], iv[1], star);
                        self.set_adjacency(cnew, 3, it, 3);
                        self.set_neighbor(cnew, 0, NULL_HANDLE);
                        new_cells.push(cnew);
                    }
                    it += 1;
                }

                // traversal of the new cells only, to add missing neighbors
                for &ncit in &new_cells {
                    let n = self.neighbor(ncit, 3); // opposite to star
                    for i in 0..3 {
                        let j = if i == 0 { 0 } else { 3 - i }; // vertex 1 and vertex 2 are always switched when
                        // creating a new cell (see above)
                        let ni = self.neighbor(n, i);
                        let c = self.neighbor(ni, 3);
                        if c != NULL_HANDLE {
                            // i.e. star is not a vertex of n->neighbor(i)
                            self.set_neighbor(ncit, j, c);
                            // opposite relation will be set when ncit arrives on c
                            // this avoids to look for the correct index
                            // and to test whether *ncit already has neighbor i
                        } else {
                            // star is a vertex of n->neighbor(i)
                            self.set_adjacency(ncit, j, ni, 3); //neighbor opposite to v
                        }
                    }
                }
            }
            _ => unreachable!("insert_increase_dimension in dimension 3"),
        }

        v
    }

    /// Triangulation_ds_iterators_3.h:179-450, `Triangulation_ds_edge_iterator_3`: every edge once,
    /// at the cell with the smallest address around it (dimension 3) or the face whose neighbor
    /// across it does not lie at a smaller address (dimension 2), in the cells' order
    pub fn edges(&self) -> Vec<Edge> {
        let mut out = Vec::new();
        match self.dimension {
            1 => {
                for pos in self.cells.iter() {
                    out.push((pos, 0, 1));
                }
            }
            2 => {
                for pos in self.cells.iter() {
                    for (s, t) in [(0, 1), (1, 2), (2, 0)] {
                        if !self.cell_less(self.neighbor(pos, 3 - s - t), pos) {
                            out.push((pos, s, t));
                        }
                    }
                }
            }
            3 => {
                for pos in self.cells.iter() {
                    for (s, t) in [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)] {
                        let mut ccir = Cell_circulator::new(self, pos, s, t);
                        loop {
                            ccir.increment(self);
                            if !self.cell_less(pos, ccir.pos) {
                                break;
                            }
                        }
                        if ccir.pos == pos {
                            // pos is the cell with minimal pointer
                            out.push((pos, s, t));
                        }
                    }
                }
            }
            _ => {}
        }
        out
    }
}

/// TDS_3/internal/Triangulation_ds_circulators_3.h:28-180, `Triangulation_ds_cell_circulator_3`:
/// the cells around the oriented edge `_s _t`
#[derive(Debug, Clone, Copy)]
pub struct Cell_circulator {
    pub s: Vertex_handle,
    pub t: Vertex_handle,
    pub pos: Cell_handle,
}

impl Cell_circulator {
    /// `Triangulation_ds_cell_circulator_3(c, s, t)`
    pub fn new(tds: &Triangulation_data_structure_3, c: Cell_handle, s: i32, t: i32) -> Self {
        Cell_circulator { s: tds.vertex(c, s), t: tds.vertex(c, t), pos: c }
    }

    /// `operator++()`
    pub fn increment(&mut self, tds: &Triangulation_data_structure_3) {
        self.pos = tds.neighbor(self.pos, next_around_edge(tds.index(self.pos, self.s), tds.index(self.pos, self.t)));
    }
}

/// TDS_3/internal/Triangulation_ds_circulators_3.h:186-380, `Triangulation_ds_facet_circulator_3`:
/// the facets around the oriented edge `_s _t`
#[derive(Debug, Clone, Copy)]
pub struct Facet_circulator {
    pub s: Vertex_handle,
    pub t: Vertex_handle,
    pub pos: Cell_handle,
}

impl Facet_circulator {
    /// 215-222, `Triangulation_ds_facet_circulator_3(const Edge& e)`
    pub fn new(tds: &Triangulation_data_structure_3, e: Edge) -> Self {
        Facet_circulator { s: tds.vertex(e.0, e.1), t: tds.vertex(e.0, e.2), pos: e.0 }
    }

    /// `operator++()`
    pub fn increment(&mut self, tds: &Triangulation_data_structure_3) {
        self.pos = tds.neighbor(self.pos, next_around_edge(tds.index(self.pos, self.s), tds.index(self.pos, self.t)));
    }

    /// 336-339, `operator*()`
    pub fn get(&self, tds: &Triangulation_data_structure_3) -> Facet {
        (self.pos, next_around_edge(tds.index(self.pos, self.s), tds.index(self.pos, self.t)))
    }
}
