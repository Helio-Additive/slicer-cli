//! The free functions of ClipperUtils.hpp with their default arguments, over the overloads of [`crate::clipper_utils::cpp`].

//! The calls of ClipperUtils.hpp with their default arguments. ClipperUtils.cpp itself is shared
//! (`crate::clipper_utils::cpp`); the ClipperLib below it is the engine's.

use crate::clipper::PolyFillType;
use crate::clipper_utils::cpp::{
    Closing, ClosingEx, Diff, DiffEx, DiffPl, Expand, Intersection, IntersectionEx, IntersectionPl, Offset, Offset2Ex, OffsetEx, Opening,
    OpeningEx, ShrinkEx, UnionEx, UnionSafetyOffset, UnionSafetyOffsetEx, Union_, XorEx,
};
pub use crate::clipper_utils::cpp::{CLIPPER_SAFETY_OFFSET, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT};
pub use crate::clipper_utils::ApplySafetyOffset;
use crate::geometry::{ExPolygon, ExPolygons, Polygon, Polygons};

pub fn offset<S: Offset + ?Sized>(subject: &S, delta: f32) -> Polygons {
    subject.offset(delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}
pub fn offset_ex<S: OffsetEx + ?Sized>(subject: &S, delta: f32) -> ExPolygons {
    subject.offset_ex(delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}
pub fn offset2_ex<S: Offset2Ex + ?Sized>(subject: &S, delta1: f32, delta2: f32) -> ExPolygons {
    subject.offset2_ex(delta1, delta2, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}
pub fn expand<S: Expand + ?Sized>(subject: &S, delta: f32) -> Polygons {
    subject.expand(delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}
/// `shrink(const Polygons &, const float delta)`
pub fn shrink(subject: &[Polygon], delta: f32) -> Polygons {
    subject.offset(-delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}
pub fn shrink_ex<S: ShrinkEx + ?Sized>(subject: &S, delta: f32) -> ExPolygons {
    subject.shrink_ex(delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}
pub fn closing<D, S: Closing<D> + ?Sized>(subject: &S, delta: D) -> Polygons {
    subject.closing(delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}
pub fn closing_ex<D, S: ClosingEx<D> + ?Sized>(subject: &S, delta: D) -> ExPolygons {
    subject.closing_ex(delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}
pub fn opening<D, S: Opening<D> + ?Sized>(subject: &S, delta: D) -> Polygons {
    subject.opening(delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}
pub fn opening_ex<S: OpeningEx + ?Sized>(subject: &S, delta: f32) -> ExPolygons {
    subject.opening_ex(delta, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}
pub fn diff<C: ?Sized, S: Diff<C> + ?Sized>(subject: &S, clip: &C) -> Polygons {
    subject.diff(clip, ApplySafetyOffset::No)
}
pub fn diff_ex<C: ?Sized, S: DiffEx<C> + ?Sized>(subject: &S, clip: &C) -> ExPolygons {
    subject.diff_ex(clip, ApplySafetyOffset::No)
}
pub fn diff_ex_safety<C: ?Sized, S: DiffEx<C> + ?Sized>(subject: &S, clip: &C) -> ExPolygons {
    subject.diff_ex(clip, ApplySafetyOffset::Yes)
}
pub fn intersection<C: ?Sized, S: Intersection<C> + ?Sized>(subject: &S, clip: &C) -> Polygons {
    subject.intersection(clip, ApplySafetyOffset::No)
}
pub fn intersection_ex<C: ?Sized, S: IntersectionEx<C> + ?Sized>(subject: &S, clip: &C) -> ExPolygons {
    subject.intersection_ex(clip, ApplySafetyOffset::No)
}
pub fn intersection_ex_safety<C: ?Sized, S: IntersectionEx<C> + ?Sized>(subject: &S, clip: &C) -> ExPolygons {
    subject.intersection_ex(clip, ApplySafetyOffset::Yes)
}
pub fn xor_ex<C: ?Sized, S: XorEx<C> + ?Sized>(subject: &S, clip: &C) -> ExPolygons {
    subject.xor_ex(clip, ApplySafetyOffset::No)
}
pub fn diff_pl<C: ?Sized, S: DiffPl<C> + ?Sized>(subject: &S, clip: &C) -> crate::geometry::Polylines {
    subject.diff_pl(clip)
}
pub fn intersection_pl<C: ?Sized, S: IntersectionPl<C> + ?Sized>(subject: &S, clip: &C) -> crate::geometry::Polylines {
    subject.intersection_pl(clip)
}
/// `union_(const Polygons &)`, `union_(const ExPolygons &)`.
pub fn union_<S: Union_<()> + ?Sized>(subject: &S) -> Polygons {
    subject.union_(())
}
/// `union_(const Polygons &, const Polygons &)`.
pub fn union_2(subject: &[Polygon], subject2: &[Polygon]) -> Polygons {
    subject.union_(subject2)
}
/// `union_ex(const ExPolygons &)`, `union_ex(const Surfaces &)`.
pub fn union_ex<S: UnionEx<()> + ?Sized>(subject: &S) -> ExPolygons {
    subject.union_ex(())
}
/// `union_ex(const Polygons &, fill_type = pftNonZero)`.
pub fn union_ex_polygons(subject: &[Polygon]) -> ExPolygons {
    subject.union_ex(PolyFillType::pftNonZero)
}
/// `union_safety_offset_ex`.
pub fn union_safety_offset_ex<S: UnionSafetyOffsetEx + ?Sized>(subject: &S) -> ExPolygons {
    subject.union_safety_offset_ex()
}

/// `union_safety_offset(const Polygons &)`.
pub fn union_safety_offset(subject: &[Polygon]) -> Polygons {
    UnionSafetyOffset::union_safety_offset(subject)
}

/// `to_polygons(const ExPolygons &)` (ExPolygon.hpp): each contour followed by its holes.
pub fn to_polygons(expolygons: &[ExPolygon]) -> Polygons {
    crate::geometry::to_polygons(expolygons)
}
