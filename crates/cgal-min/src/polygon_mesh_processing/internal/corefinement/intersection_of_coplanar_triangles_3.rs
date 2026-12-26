//! CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_of_coplanar_triangles_3.h (CGAL
//! 5.4): the intersection of two coplanar faces as the polygon left of the first triangle after
//! cutting it by the three oriented edges of the second (`Intersect_coplanar_faces_3`), its points
//! exact (Epeck) with the primitives of both faces they lie on.
//!
//! The `std::list<Inter_pt_info>` is a doubly linked list over an arena (`List`): `cutoff_face`
//! inserts before an iterator while it walks, and its orientations are keyed by the elements'
//! addresses (`std::map<Inter_pt_info*, Orientation>`), here their arena slots.

use super::intersection_type::Coplanar_intersection as Inter_pt_info;
use super::intersection_type::Intersection_type::{ON_EDGE, ON_FACE, ON_VERTEX};
use crate::exact_predicates_exact_constructions_kernel::lazy_3::{collinear_3, construct_line_line_intersection_point_3, coplanar_orientation_3_4, Point_3 as Exact_point_3};
use crate::r#enum::{Orientation, Sign::{NEGATIVE, POSITIVE, ZERO}};
use crate::surface_mesh::{Point_3, SM_Face_index, SM_Halfedge_index, Surface_mesh};

const END: usize = usize::MAX;

/// `std::list<Inter_pt_info>`: slots never move (as list nodes), `END` is `end()`
pub struct List {
    vals: Vec<Option<Inter_pt_info>>,
    prev: Vec<usize>,
    next: Vec<usize>,
    head: usize,
    tail: usize,
    len: usize,
}

impl Default for List {
    fn default() -> Self {
        List { vals: Vec::new(), prev: Vec::new(), next: Vec::new(), head: END, tail: END, len: 0 }
    }
}

impl List {
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    pub fn len(&self) -> usize {
        self.len
    }
    fn alloc(&mut self, v: Inter_pt_info) -> usize {
        self.vals.push(Some(v));
        self.prev.push(END);
        self.next.push(END);
        self.vals.len() - 1
    }
    /// `push_back`
    pub fn push_back(&mut self, v: Inter_pt_info) {
        let n = self.alloc(v);
        self.prev[n] = self.tail;
        if self.tail != END {
            self.next[self.tail] = n;
        } else {
            self.head = n;
        }
        self.tail = n;
        self.len += 1;
    }
    /// `insert(pos, v)`: before `pos` (`END`: at the back); the new element's slot
    fn insert(&mut self, pos: usize, v: Inter_pt_info) -> usize {
        if pos == END {
            self.push_back(v);
            return self.tail;
        }
        let n = self.alloc(v);
        let p = self.prev[pos];
        self.prev[n] = p;
        self.next[n] = pos;
        self.prev[pos] = n;
        if p != END {
            self.next[p] = n;
        } else {
            self.head = n;
        }
        self.len += 1;
        n
    }
    /// `erase(it)`
    fn erase(&mut self, n: usize) {
        let (p, q) = (self.prev[n], self.next[n]);
        if p != END {
            self.next[p] = q;
        } else {
            self.head = q;
        }
        if q != END {
            self.prev[q] = p;
        } else {
            self.tail = p;
        }
        self.vals[n] = None;
        self.len -= 1;
    }
    /// `reverse()`
    fn reverse(&mut self) {
        let mut n = self.head;
        while n != END {
            let q = self.next[n];
            self.next[n] = self.prev[n];
            self.prev[n] = q;
            n = q;
        }
        std::mem::swap(&mut self.head, &mut self.tail);
    }
    fn val(&self, n: usize) -> &Inter_pt_info {
        self.vals[n].as_ref().expect("a live element")
    }
    fn val_mut(&mut self, n: usize) -> &mut Inter_pt_info {
        self.vals[n].as_mut().expect("a live element")
    }
    /// the elements in list order
    pub fn to_vec(&self) -> Vec<Inter_pt_info> {
        let mut out = Vec::with_capacity(self.len);
        let mut n = self.head;
        while n != END {
            out.push(self.val(n).clone());
            n = self.next[n];
        }
        out
    }
}

/// intersection_of_coplanar_triangles_3.h:29-288 `struct Intersect_coplanar_faces_3`
pub struct Intersect_coplanar_faces_3<'a> {
    pub tm1: &'a Surface_mesh,
    pub tm2: &'a Surface_mesh,
}

impl<'a> Intersect_coplanar_faces_3<'a> {
    /// intersection_of_coplanar_triangles_3.h:49-55
    pub fn new(tm1: &'a Surface_mesh, tm2: &'a Surface_mesh) -> Self {
        Intersect_coplanar_faces_3 { tm1, tm2 }
    }

    /// intersection_of_coplanar_triangles_3.h:57-61 `to_exact(p)`
    fn to_exact(p: &Point_3) -> Exact_point_3 {
        Exact_point_3::new(p[0], p[1], p[2])
    }

    /// intersection_of_coplanar_triangles_3.h:63-74 `operator()(h1, h2)`: the target of `h1` as a
    /// vertex of the first face inside the second face
    pub fn vertex_in_face(&self, h1: SM_Halfedge_index, h2: SM_Halfedge_index) -> Inter_pt_info {
        let mut res = Inter_pt_info::new(Self::to_exact(&self.tm1.point(self.tm1.target(h1))));
        res.type_1 = ON_VERTEX;
        res.type_2 = ON_FACE;
        res.info_1 = h1;
        res.info_2 = h2;
        res
    }

    /// the vertex of the second face that `res.info_2` names (`target`), after moving to `prev`
    /// when the target is not on the line of `prev_pt`, `curr_pt` (intersection_of_coplanar_
    /// triangles_3.h 113-120 and its two copies)
    fn vertex_of_second_face(&self, res: &mut Inter_pt_info, prev_pt: &Exact_point_3, curr_pt: &Exact_point_3) {
        let tm2 = self.tm2;
        if !collinear_3(prev_pt, curr_pt, &Self::to_exact(&tm2.point(tm2.target(res.info_2)))) {
            res.info_2 = tm2.prev(res.info_2);
        }
        res.point = Self::to_exact(&tm2.point(tm2.target(res.info_2)));
    }

    /// intersection_of_coplanar_triangles_3.h:76-200 `operator()(ipt_prev, ipt_curr, h1, h2)`: the
    /// point where the edge `h2` of the second face crosses the boundary between `ipt_prev` and
    /// `ipt_curr`
    pub fn edge_crossing(&self, ipt_prev: &Inter_pt_info, ipt_curr: &Inter_pt_info, h1: SM_Halfedge_index, h2: SM_Halfedge_index) -> Inter_pt_info {
        let (tm1, tm2) = (self.tm1, self.tm2);
        let mut res = Inter_pt_info::new(ipt_curr.point.clone());
        res.type_2 = ON_EDGE;
        res.info_2 = h2;

        if ipt_prev.type_1 == ON_VERTEX && tm1.next(ipt_prev.info_1) == ipt_curr.info_1 {
            if ipt_curr.type_1 != ON_FACE {
                res.type_1 = ON_EDGE;
                res.info_1 = ipt_curr.info_1;
            } else {
                res.type_1 = ON_FACE;
                res.info_1 = h1;
                res.type_2 = ON_VERTEX;
                self.vertex_of_second_face(&mut res, &ipt_prev.point, &ipt_curr.point);
                return res;
            }
        } else if ipt_curr.type_1 == ON_VERTEX && ipt_prev.info_1 == ipt_curr.info_1 {
            if ipt_prev.type_1 != ON_FACE {
                res.type_1 = ON_EDGE;
                res.info_1 = ipt_curr.info_1;
            } else {
                res.type_1 = ON_FACE;
                res.info_1 = h1;
                res.type_2 = ON_VERTEX;
                self.vertex_of_second_face(&mut res, &ipt_prev.point, &ipt_curr.point);
                return res;
            }
        } else if ipt_curr.type_1 == ON_EDGE && ipt_prev.type_1 == ON_EDGE && ipt_curr.info_1 == ipt_prev.info_1 {
            res.type_1 = ON_EDGE;
            res.info_1 = ipt_curr.info_1;
        } else {
            //ipt_curr and ipt_prev are not on the same edge of the first facet.
            //The intersection point to be computed is a VERTEX of the second facet
            res.type_1 = ON_FACE;
            res.info_1 = h1;
            res.type_2 = ON_VERTEX;

            //this is used to select the correct endpoint of the edge of the second facet
            self.vertex_of_second_face(&mut res, &ipt_prev.point, &ipt_curr.point);
            return res;
        }
        //
        //handle degenerate case when two edges overlap
        //at least one of the two vertex has already been found as a vertex of a facet. Here we set it for the second point
        if ipt_prev.type_2 != ON_FACE && ipt_curr.type_2 != ON_FACE && (ipt_prev.type_1 == ON_VERTEX || ipt_prev.type_2 == ON_VERTEX) && (ipt_curr.type_1 == ON_VERTEX || ipt_curr.type_2 == ON_VERTEX) {
            if collinear_3(&ipt_prev.point, &ipt_curr.point, &Self::to_exact(&tm2.point(tm2.source(res.info_2)))) {
                res.info_2 = tm2.prev(res.info_2);
                res.type_2 = ON_VERTEX;
                res.point = Self::to_exact(&tm2.point(tm2.target(res.info_2)));
                return res;
            }
            if collinear_3(&ipt_prev.point, &ipt_curr.point, &Self::to_exact(&tm2.point(tm2.target(res.info_2)))) {
                res.type_2 = ON_VERTEX;
                res.point = Self::to_exact(&tm2.point(tm2.target(res.info_2)));
                return res;
            }
        }

        //handle regular intersection of two edges
        res.point = construct_line_line_intersection_point_3(&Self::to_exact(&tm2.point(tm2.target(res.info_2))), &Self::to_exact(&tm2.point(tm2.source(res.info_2))), &ipt_prev.point, &ipt_curr.point);
        res
    }

    /// intersection_of_coplanar_triangles_3.h:203-229 `get_orientation_and_update_info_2(h2, ipt)`
    pub fn get_orientation_and_update_info_2(&self, h2: SM_Halfedge_index, ipt: &mut Inter_pt_info) -> Orientation {
        let tm2 = self.tm2;
        let res = coplanar_orientation_3_4(&Self::to_exact(&tm2.point(tm2.source(h2))), &Self::to_exact(&tm2.point(tm2.target(h2))), &Self::to_exact(&tm2.point(tm2.target(tm2.next(h2)))), &ipt.point);

        if (ipt.type_1 == ON_VERTEX || ipt.type_1 == ON_EDGE) && res == ZERO {
            if ipt.type_2 == ON_FACE {
                //detect a case (VERTEX,EDGE)
                ipt.type_2 = ON_EDGE;
                ipt.info_2 = h2;
            } else {
                //detect a case (VERTEX,VERTEX) or (EDGE,VERTEX)
                ipt.type_2 = ON_VERTEX;
                if tm2.next(ipt.info_2) != h2 {
                    ipt.info_2 = h2;
                }
            }
        }
        res
    }

    /// intersection_of_coplanar_triangles_3.h:231-287 `cutoff_face(h2, inter_pts, h1)`
    pub fn cutoff_face(&self, h2: SM_Halfedge_index, inter_pts: &mut List, h1: SM_Halfedge_index) {
        if inter_pts.is_empty() {
            return;
        }

        // std::map<Inter_pt_info*, Orientation>, by slot
        let mut orientations: Vec<Orientation> = vec![ZERO; inter_pts.vals.len()];
        let mut n = inter_pts.head;
        while n != END {
            let mut ipt = inter_pts.val(n).clone();
            orientations[n] = self.get_orientation_and_update_info_2(h2, &mut ipt);
            *inter_pts.val_mut(n) = ipt;
            n = inter_pts.next[n];
        }

        let mut prev = inter_pts.tail;
        let inter_pts_size_g_2 = inter_pts.len() > 2;
        let stop = if inter_pts_size_g_2 { END } else { inter_pts.tail };
        let mut it = inter_pts.head;
        while it != stop {
            let mut curr = it;
            if !inter_pts_size_g_2 {
                std::mem::swap(&mut prev, &mut curr);
            }
            let (or_prev, or_curr) = (orientations[prev], orientations[curr]);
            if (or_prev == POSITIVE && or_curr == NEGATIVE) || (or_prev == NEGATIVE && or_curr == POSITIVE) {
                let it_curr = if inter_pts_size_g_2 { it } else { inter_pts.next[it] };
                let new_pt = self.edge_crossing(&inter_pts.val(prev).clone(), &inter_pts.val(curr).clone(), h1, h2);
                let slot = inter_pts.insert(it_curr, new_pt);
                if orientations.len() <= slot {
                    orientations.resize(slot + 1, ZERO);
                }
                orientations[slot] = ZERO;
            }
            prev = it;
            it = inter_pts.next[it];
        }

        let mut it = inter_pts.head;
        let mut nb_interpt = inter_pts.len();
        //this boolean allows to reverse order of intersection points in case there were 3 remaining intersection points
        //and the point in the middle was removed. In that case the order must be reversed to preserve the orientations
        //of the last edge:
        // A---X---B  --> AB  to be consistent with the other cases this should be BA!
        // X---B---A  --> BA
        // B---A---X  --> BA
        //

        let mut should_revert_list = false;

        while it != END {
            if orientations[it] == NEGATIVE {
                let nx = inter_pts.next[it];
                inter_pts.erase(it);
                it = nx;
                nb_interpt -= 1;
                if nb_interpt == 2 && it != END && inter_pts.next[it] == END {
                    should_revert_list = true;
                }
            } else {
                it = inter_pts.next[it];
            }
        }
        if should_revert_list && nb_interpt == 2 {
            inter_pts.reverse();
        }
    }
}

/// intersection_of_coplanar_triangles_3.h:290-321 `intersection_coplanar_faces(f1, f2, tm1, tm2,
/// vpm1, vpm2, inter_pts)`
pub fn intersection_coplanar_faces(f1: SM_Face_index, f2: SM_Face_index, tm1: &Surface_mesh, tm2: &Surface_mesh, inter_pts: &mut List) {
    let h1 = tm1.halfedge_f(f1);
    let h2 = tm2.halfedge_f(f2);

    let intersect_cpln = Intersect_coplanar_faces_3::new(tm1, tm2);

    // We will add in `inter_pts` the initial triangle of h1
    inter_pts.push_back(intersect_cpln.vertex_in_face(h1, h2));
    inter_pts.push_back(intersect_cpln.vertex_in_face(tm1.next(h1), h2));
    inter_pts.push_back(intersect_cpln.vertex_in_face(tm1.next(tm1.next(h1)), h2));

    // We now cut the initial triangle with the halfspaces defined by each
    // oriented edge of the second triangle face
    intersect_cpln.cutoff_face(h2, inter_pts, h1);
    intersect_cpln.cutoff_face(tm2.next(h2), inter_pts, h1);
    intersect_cpln.cutoff_face(tm2.next(tm2.next(h2)), inter_pts, h1);
}
