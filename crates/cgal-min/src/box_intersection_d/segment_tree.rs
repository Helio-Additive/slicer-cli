//! CGAL/Box_intersection_d/segment_tree.h (CGAL 5.4): the streamed segment tree of Zomorodian and
//! Edelsbrunner, with the scans it falls back to below the cutoff, the approximate median of the
//! points (`iterative_radon`, on boost's `rand48` with its default seed, a new generator per call)
//! and libc++'s `std::partition` / `std::sort`, whose element orders decide the order in which the
//! pairs are reported.
//!
//! The ranges are slices of box handles (`Box_parameter`, a `const Box*` in libslic3r's calls);
//! sorting and partitioning permute them in place as the C++ permutes the caller's vectors. The
//! callback answers `ControlFlow::Break` where CGAL's callers throw to stop the enumeration
//! (`Throw_at_output_exception`, self_intersections.h:287, 315).

use std::ops::ControlFlow;

use super::box_limits::box_limits;
use super::box_traits_d::{Box_traits_d, Predicate_traits_d};
use crate::libcxx_partition::libcxx_partition;
use crate::spatial_sort::Rand48;
use libcxx_sort::libcxx_sort;

type Flow = ControlFlow<()>;

/// segment_tree.h:41-62, `all_pairs(p_begin, p_end, i_begin, i_end, callback, traits, complete_case)`
pub fn all_pairs<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
    p: &[BT::Box_parameter],
    i: &[BT::Box_parameter],
    callback: &mut C,
    traits: Predicate_traits_d<BT>,
    complete_case: bool,
) -> Flow {
    let last_dim = traits.dimension() - 1;
    for &pp in p {
        'next: for &ii in i {
            if (complete_case && traits.id(pp) >= traits.id(ii)) || traits.id(pp) == traits.id(ii) {
                continue;
            }
            for dim in 0..=last_dim {
                if !traits.does_intersect(pp, ii, dim) {
                    continue 'next;
                }
            }
            callback(pp, ii)?;
        }
    }
    ControlFlow::Continue(())
}

/// segment_tree.h:64-83, `all_pairs(p_begin, p_end, callback, traits)`: every pair of one range
pub fn all_pairs_self<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
    p: &[BT::Box_parameter],
    callback: &mut C,
    traits: Predicate_traits_d<BT>,
) -> Flow {
    let last_dim = traits.dimension() - 1;
    for k in 0..p.len() {
        'next: for l in k + 1..p.len() {
            for dim in 0..=last_dim {
                if !traits.does_intersect(p[k], p[l], dim) {
                    continue 'next;
                }
            }
            callback(p[k], p[l])?;
        }
    }
    ControlFlow::Continue(())
}

/// `std::sort(begin, end, Compare(0))` of the scans (segment_tree.h:96-97, 136-137): libc++'s sort
/// with `is_lo_less_lo(a, b, 0)`
fn sort_by_lo<BT: Box_traits_d>(v: &mut [BT::Box_parameter], traits: Predicate_traits_d<BT>) {
    libcxx_sort(v, |a, b| traits.compare(*a, *b, 0));
}

/// segment_tree.h:86-124, `one_way_scan(p_begin, p_end, i_begin, i_end, callback, traits,
/// last_dim, in_order)`
pub fn one_way_scan<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
    p: &mut [BT::Box_parameter],
    i: &mut [BT::Box_parameter],
    callback: &mut C,
    traits: Predicate_traits_d<BT>,
    last_dim: i32,
    in_order: bool,
) -> Flow {
    sort_by_lo(p, traits);
    sort_by_lo(i, traits);

    let mut p_begin = 0usize;
    let p_end = p.len();
    for &ii in i.iter() {
        while p_begin != p_end && traits.is_lo_less_lo(p[p_begin], ii, 0) {
            p_begin += 1;
        }

        let mut k = p_begin;
        'next: while k != p_end && traits.is_lo_less_hi(p[k], ii, 0) {
            let pp = p[k];
            k += 1;
            if traits.id(pp) == traits.id(ii) {
                continue;
            }
            for dim in 1..=last_dim {
                if !traits.does_intersect(pp, ii, dim) {
                    continue 'next;
                }
            }
            if in_order {
                callback(pp, ii)?;
            } else {
                callback(ii, pp)?;
            }
        }
    }
    ControlFlow::Continue(())
}

/// segment_tree.h:126-185, `modified_two_way_scan(p_begin, p_end, i_begin, i_end, callback,
/// traits, last_dim, in_order)`
pub fn modified_two_way_scan<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
    p: &mut [BT::Box_parameter],
    i: &mut [BT::Box_parameter],
    callback: &mut C,
    traits: Predicate_traits_d<BT>,
    last_dim: i32,
    in_order: bool,
) -> Flow {
    sort_by_lo(p, traits);
    sort_by_lo(i, traits);

    let (mut p_begin, p_end) = (0usize, p.len());
    let (mut i_begin, i_end) = (0usize, i.len());
    while i_begin != i_end && p_begin != p_end {
        if traits.is_lo_less_lo(i[i_begin], p[p_begin], 0) {
            let ib = i[i_begin];
            let mut k = p_begin;
            'next1: while k != p_end && traits.is_lo_less_hi(p[k], ib, 0) {
                let pp = p[k];
                k += 1;
                if traits.id(pp) == traits.id(ib) {
                    continue;
                }

                for dim in 1..=last_dim {
                    if !traits.does_intersect(pp, ib, dim) {
                        continue 'next1;
                    }
                }
                if traits.contains_lo_point(ib, pp, last_dim) {
                    if in_order {
                        callback(pp, ib)?;
                    } else {
                        callback(ib, pp)?;
                    }
                }
            }
            i_begin += 1;
        } else {
            let pb = p[p_begin];
            let mut k = i_begin;
            'next2: while k != i_end && traits.is_lo_less_hi(i[k], pb, 0) {
                let ii = i[k];
                k += 1;
                if traits.id(pb) == traits.id(ii) {
                    continue;
                }
                for dim in 1..=last_dim {
                    if !traits.does_intersect(pb, ii, dim) {
                        continue 'next2;
                    }
                }
                if traits.contains_lo_point(ii, pb, last_dim) {
                    if in_order {
                        callback(pb, ii)?;
                    } else {
                        callback(ii, pb)?;
                    }
                }
            }
            p_begin += 1;
        }
    }
    ControlFlow::Continue(())
}

/// segment_tree.h:188-207, `median_of_three(a, b, c, traits, dim)` on indices into `v`
pub fn median_of_three<BT: Box_traits_d>(v: &[BT::Box_parameter], a: usize, b: usize, c: usize, traits: Predicate_traits_d<BT>, dim: i32) -> usize {
    if traits.is_lo_less_lo(v[a], v[b], dim) {
        if traits.is_lo_less_lo(v[b], v[c], dim) {
            b
        } else if traits.is_lo_less_lo(v[a], v[c], dim) {
            c
        } else {
            a
        }
    } else if traits.is_lo_less_lo(v[a], v[c], dim) {
        a
    } else if traits.is_lo_less_lo(v[b], v[c], dim) {
        c
    } else {
        b
    }
}

/// segment_tree.h:210-243, `class Iterative_radon`: a fresh `boost::rand48` (default seed) and
/// `uniform_int<ptrdiff_t>(0, size - 1)` per object
pub struct Iterative_radon<'a, 'b, BT: Box_traits_d> {
    v: &'b [BT::Box_parameter],
    size: usize,
    traits: Predicate_traits_d<'a, BT>,
    dim: i32,
    rng: Rand48,
}

impl<'a, 'b, BT: Box_traits_d> Iterative_radon<'a, 'b, BT> {
    /// segment_tree.h:224-228
    pub fn new(v: &'b [BT::Box_parameter], traits: Predicate_traits_d<'a, BT>, dim: i32) -> Self {
        Iterative_radon { v, size: v.len(), traits, dim, rng: Rand48::new() }
    }

    /// segment_tree.h:230-242, `operator()(num_levels)`: a random element below level 0, else the
    /// median of three of the level below; the three arguments are evaluated left to right (clang)
    pub fn call(&mut self, num_levels: i32) -> usize {
        if num_levels < 0 {
            // variate_generator<rand48&, uniform_int<ptrdiff_t>>()(): generate_uniform_int on the
            // engine, as spatial_sort's random_number_generator draws
            let d = self.rng.random_number(self.size);
            return d;
        }

        let a = self.call(num_levels - 1);
        let b = self.call(num_levels - 1);
        let c = self.call(num_levels - 1);
        median_of_three(self.v, a, b, c, self.traits, self.dim)
    }
}

/// segment_tree.h:245-252, `iterative_radon(begin, end, traits, dim, num_levels)`
pub fn iterative_radon<BT: Box_traits_d>(v: &[BT::Box_parameter], traits: Predicate_traits_d<BT>, dim: i32, num_levels: i32) -> usize {
    let mut ir = Iterative_radon::new(v, traits, dim);
    ir.call(num_levels)
}

/// segment_tree.h:257-269, `split_points(begin, end, traits, dim, mi)`: the approximate median's
/// low end `mi` and the partition of the points into those whose low end is below it and the rest;
/// returns `(index of the second group, mi)`
pub fn split_points<BT: Box_traits_d>(v: &mut [BT::Box_parameter], traits: Predicate_traits_d<BT>, dim: i32) -> (usize, f64) {
    // `(int)(.91*std::log(n/137.0)+1)`: clang contracts the product and the sum into one fma
    let mut levels = 0.91f64.mul_add(((v.len() as f64) / 137.0).ln(), 1.0) as i32;
    levels = if levels <= 0 { 1 } else { levels };
    let it = iterative_radon(v, traits, dim, levels);
    let mi = traits.min_coord(v[it], dim);
    let mid = libcxx_partition(v, |b| traits.lo_less(mi, dim, *b));
    (mid, mi)
}

/// segment_tree.h:320-419, `segment_tree(p_begin, p_end, i_begin, i_end, lo, hi, callback, traits,
/// cutoff, dim, in_order)`
#[allow(clippy::too_many_arguments)]
pub fn segment_tree<BT: Box_traits_d, C: FnMut(BT::Box_parameter, BT::Box_parameter) -> Flow>(
    p: &mut [BT::Box_parameter],
    i: &mut [BT::Box_parameter],
    lo: f64,
    hi: f64,
    callback: &mut C,
    traits: Predicate_traits_d<BT>,
    cutoff: isize,
    dim: i32,
    in_order: bool,
) -> Flow {
    let inf = box_limits::inf();
    let sup = box_limits::sup();

    if p.is_empty() || i.is_empty() || lo >= hi {
        return ControlFlow::Continue(());
    }

    if dim == 0 {
        return one_way_scan(p, i, callback, traits, dim, in_order);
    }

    if (p.len() as isize) < cutoff || (i.len() as isize) < cutoff {
        return modified_two_way_scan(p, i, callback, traits, dim, in_order);
    }

    let i_span_end = if lo == inf || hi == sup { 0 } else { libcxx_partition(i, |b| traits.spanning(lo, hi, dim, *b)) };

    if i_span_end != 0 {
        segment_tree(p, &mut i[..i_span_end], inf, sup, callback, traits, cutoff, dim - 1, in_order)?;
        segment_tree(&mut i[..i_span_end], p, inf, sup, callback, traits, cutoff, dim - 1, !in_order)?;
    }

    let (p_mid, mi) = split_points(p, traits, dim);

    if p_mid == 0 || p_mid == p.len() {
        return modified_two_way_scan(p, &mut i[i_span_end..], callback, traits, dim, in_order);
    }

    let (p_left, p_right) = p.split_at_mut(p_mid);
    let rest = &mut i[i_span_end..];
    let i_mid = libcxx_partition(rest, |b| traits.lo_less(mi, dim, *b));
    segment_tree(p_left, &mut rest[..i_mid], lo, mi, callback, traits, cutoff, dim, in_order)?;
    let i_mid = libcxx_partition(rest, |b| traits.hi_greater_box(mi, dim, *b));
    segment_tree(p_right, &mut rest[..i_mid], mi, hi, callback, traits, cutoff, dim, in_order)
}
