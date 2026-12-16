//! ClipperZUtils.{hpp,cpp}: boolean operations on paths whose points carry a third number through the operation.
//! OrcaSlicer does them with Clipper2's build with Z; the two other engines use ClipperLib 1.

use libslic3r::clipper2::clipper2_z::{ClipType, Clipper64, FillRule, Path64, Paths64, Point64, ZCallback64};
use libslic3r::geometry::{ExPolygon, Point};
use std::cell::RefCell;
use std::rc::Rc;

/// ClipperZUtils.hpp:21-24. A point of three coordinates is Clipper2's own here.
pub type ZPoint = Point64;
pub type ZPath = Path64;
pub type ZPaths = Paths64;

/// ClipperZUtils.hpp:27 `using ZFillCallback`: sets Z of an intersection point from the edges crossing there.
pub type ZFillCallback = Rc<dyn Fn(&ZPoint, &ZPoint, &ZPoint, &ZPoint, &mut ZPoint)>;

/// `ZPoint(x, y, z)`
pub fn zpoint(x: i64, y: i64, z: i64) -> ZPoint {
    Point64 { x, y, z }
}

/// ClipperZUtils.hpp:29-32 `bool zpoint_lower(const ZPoint &l, const ZPoint &r)`
pub fn zpoint_lower(l: &ZPoint, r: &ZPoint) -> bool {
    l.x < r.x || (l.x == r.x && (l.y < r.y || (l.y == r.y && l.z < r.z)))
}

/// ClipperZUtils.hpp:36-48 `template<bool Open> ZPath to_zpath(const Points &path, coord_t z)`: convert a single path
/// to path with a given Z coordinate. If `open`, then duplicate the first point at the end.
pub fn to_zpath(path: &[Point], z: i64, open: bool) -> ZPath {
    let mut out: ZPath = path.iter().map(|p| zpoint(p.x, p.y, z)).collect();
    if open && !out.is_empty() {
        out.push(out[0]);
    }
    out
}

/// ClipperZUtils.hpp:65-80 `template<bool Open> ZPaths expolygons_to_zpaths(const ExPolygons &src, coord_t &base_idx)`: the Z of
/// the paths is the index of their expolygon, offsetted by `base_idx`.
pub fn expolygons_to_zpaths(src: &[ExPolygon], base_idx: &mut i64, open: bool) -> ZPaths {
    let mut out = ZPaths::new();
    for expoly in src {
        out.push(to_zpath(&expoly.contour.points, *base_idx, open));
        out.extend(expoly.holes.iter().map(|hole| to_zpath(&hole.points, *base_idx, open)));
        *base_idx += 1;
    }
    out
}

/// ClipperZUtils.hpp:85-96 `template<bool Open = false> Points from_zpath(const ZPoints &path)`
pub fn from_zpath(path: &[ZPoint]) -> Vec<Point> {
    path.iter().map(|p| Point::new(p.x, p.y)).collect()
}

/// ClipperZUtils.cpp:37-46 `double area(const ZPath &path)`: signed area, positive for a CCW path.
pub fn area(path: &[ZPoint]) -> f64 {
    let size = path.len();
    if size < 3 {
        return 0.;
    }
    let mut a = 0.;
    let mut j = size - 1;
    for i in 0..size {
        a = (path[j].x as f64 + path[i].x as f64).mul_add(path[j].y as f64 - path[i].y as f64, a);
        j = i;
    }
    -a * 0.5
}

/// ClipperZUtils.cpp:48-82 `ZPaths clip_zpaths(ClipType clip_type, const ZPaths &subject, bool subject_open, const
/// ZPaths &clip, const ZFillCallback &zfill, bool preserve_collinear)`: non-zero rule boolean, the subject may be open.
/// `zfill` only sees intersections off the input vertices. The closed paths come first, then the open ones.
pub fn clip_zpaths(clip_type: ClipType, subject: &ZPaths, subject_open: bool, clip: &ZPaths, zfill: Option<ZFillCallback>, preserve_collinear: bool) -> ZPaths {
    let mut clipper = Clipper64::new();
    clipper.set_preserve_collinear(preserve_collinear);
    if let Some(zfill) = zfill {
        clipper.set_z_callback(ZCallback64::new(move |e1bot, e1top, e2bot, e2top, pt| {
            // Clipper2 already copied Z from a coincident input vertex.
            let coincident = |p: &Point64| p.x == pt.x && p.y == pt.y;
            if coincident(e1bot) || coincident(e1top) || coincident(e2bot) || coincident(e2top) {
                return;
            }
            zfill(e1bot, e1top, e2bot, e2top, pt);
        }));
    }
    if subject_open {
        clipper.add_open_subject(subject);
    } else {
        clipper.add_subject(subject);
    }
    clipper.add_clip(clip);
    let mut closed = Paths64::new();
    let mut open = Paths64::new();
    clipper.execute_open(clip_type, FillRule::NonZero, &mut closed, &mut open);
    closed.append(&mut open);
    closed
}

/// ClipperZUtils.hpp:132-172 `class ClipperZIntersectionVisitor`: numbers the pairs of sources that cross.
#[derive(Default)]
pub struct ClipperZIntersectionVisitor {
    intersections: Rc<RefCell<Vec<(i64, i64)>>>,
}

impl ClipperZIntersectionVisitor {
    pub fn new() -> Self {
        Self::default()
    }

    /// `void reset()`
    pub fn reset(&self) {
        self.intersections.borrow_mut().clear();
    }

    /// `ZFillCallback clipper_callback()`
    pub fn clipper_callback(&self) -> ZFillCallback {
        let intersections = Rc::clone(&self.intersections);
        Rc::new(move |e1bot, e1top, e2bot, e2top, pt| {
            let mut srcs = [e1bot.z, e1top.z, e2bot.z, e2top.z];
            srcs.sort_unstable();
            if srcs[0] == srcs[3] {
                // Self intersection may happen on source contour. Just copy the Z value.
                pt.z = srcs[0];
            } else {
                // store a -1 based negative index into the "intersections" vector here.
                let second = *srcs.iter().find(|z| **z != srcs[0]).expect("two different sources");
                let mut intersections = intersections.borrow_mut();
                intersections.push((srcs[0], second));
                pt.z = -(intersections.len() as i64);
            }
        })
    }

    /// `const std::vector<std::pair<coord_t, coord_t>>& intersections() const`
    pub fn intersections(&self) -> Vec<(i64, i64)> {
        self.intersections.borrow().clone()
    }
}
