//! CGAL/Box_intersection_d/Box_d.h (CGAL 5.4): a box of `N` dimensions over `double`
//! (`Box_d<double, N, ID_NONE>`, 53-94, and its `Bbox_3` specialisation 141-188, which keeps the same
//! six numbers), and Box_with_info_d.h's box that carries a value.
//!
//! The ID policy libslic3r's boxes take is `ID_FROM_BOX_ADDRESS` (self_intersections.h:247,
//! Corefinement/intersection_impl.h:194): `id()` is the box's address (Box_d.h:222). For boxes kept
//! in one `std::vector` the addresses order as the indices do, so the port takes the id from the
//! caller: the index of the box in its vector (or any number that orders as the addresses would).

use super::box_limits::box_limits;

/// Box_d.h:53-94, `Box_d<double, N, ID_NONE>`: the low and high corner
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Box_d<const N: usize> {
    pub lo: [f64; N],
    pub hi: [f64; N],
}

impl<const N: usize> Box_d<N> {
    /// Box_d.h:63-66, `Box_d(NT l[N], NT h[N])`
    pub fn new(lo: [f64; N], hi: [f64; N]) -> Self {
        Box_d { lo, hi }
    }

    /// Box_d.h:67-74 / 158-165, `init(complete)`: the whole space when `complete`, else the empty
    /// box (`lo = sup`, `hi = inf`) that `extend` grows
    pub fn init(complete: bool) -> Self {
        let mut inf = box_limits::inf();
        let mut sup = box_limits::sup();
        if !complete {
            std::mem::swap(&mut inf, &mut sup);
        }
        Box_d { lo: [inf; N], hi: [sup; N] }
    }

    /// Box_d.h:75-80, `extend(NT p[N])`: `lo = std::min(lo, p)`, `hi = std::max(hi, p)` per
    /// dimension (`std::min(a, b)` is `b < a ? b : a`, `std::max(a, b)` is `a < b ? b : a`)
    pub fn extend(&mut self, p: [f64; N]) {
        for dim in 0..N {
            self.lo[dim] = if p[dim] < self.lo[dim] { p[dim] } else { self.lo[dim] };
            self.hi[dim] = if self.hi[dim] < p[dim] { p[dim] } else { self.hi[dim] };
        }
    }

    /// Box_d.h:89, `dimension()`
    pub fn dimension() -> i32 {
        N as i32
    }

    /// Box_d.h:90, `min_coord(dim)`
    pub fn min_coord(&self, dim: i32) -> f64 {
        self.lo[dim as usize]
    }

    /// Box_d.h:91, `max_coord(dim)`
    pub fn max_coord(&self, dim: i32) -> f64 {
        self.hi[dim as usize]
    }
}

/// Bbox_3.h:166-175, `Bbox_3::operator+`: the per-dimension `std::min` of the low and `std::max`
/// of the high corners (`p.bbox() + q.bbox() + r.bbox()` of self_intersections.h:300)
pub fn bbox_3_plus(a: &Box_d<3>, b: &Box_d<3>) -> Box_d<3> {
    let mut r = *a;
    for d in 0..3 {
        r.lo[d] = if b.lo[d] < a.lo[d] { b.lo[d] } else { a.lo[d] };
        r.hi[d] = if a.hi[d] < b.hi[d] { b.hi[d] } else { a.hi[d] };
    }
    r
}

/// `Point_3::bbox()` of a Cartesian double point (Cartesian/Point_3.h `bbox()`): the point's
/// coordinates as both corners
pub fn point_3_bbox(p: &[f64; 3]) -> Box_d<3> {
    Box_d { lo: *p, hi: *p }
}

/// Box_with_info_d.h:27-45, `Box_with_info_d<double, N, Info, ID_FROM_BOX_ADDRESS>`: a box, the value
/// it carries (`info()`), and the id standing for its address (see the module comment)
#[derive(Debug, Clone, Copy)]
pub struct Box_with_info_d<Info: Copy, const N: usize> {
    pub base: Box_d<N>,
    pub info: Info,
    pub id: usize,
}

impl<Info: Copy, const N: usize> Box_with_info_d<Info, N> {
    /// Box_with_info_d.h:38, `Box_with_info_d(const Bbox_3& b, Info info)`
    pub fn new(base: Box_d<N>, info: Info, id: usize) -> Self {
        Box_with_info_d { base, info, id }
    }

    /// Box_with_info_d.h:42, `info()`
    pub fn info(&self) -> Info {
        self.info
    }
}
