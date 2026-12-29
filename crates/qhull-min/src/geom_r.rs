//! geom_r.c / geom_r.h (qhull 2020.2), geometric routines, as the engine's libqhullstatic_r computes them (clang,
//! arm64, -ffp-contract=on: `det2_(a1,a2,b1,b2)` is `fma(a1, b2, -(a2 * b1))`; the elimination's
//! `*ai -= n * *ak` one rounding). qhull's statistics (`zzinc_`, `wmin_`) and trace output (`qh.IStracing`) do not
//! change a result and are not kept.
use crate::libqhull_r::{qh_joggle_restart, QhRestart, QhT, RealT};

/// `fabs_(a)` (geom_r.h 27): `((a) < 0) ? -(a) : (a)`.
#[inline]
pub fn fabs_(a: RealT) -> RealT {
    if a < 0.0 {
        -a
    } else {
        a
    }
}

/// `det2_(a1, a2, b1, b2)` (geom_r.h 69): `a1 * b2 - a2 * b1`, contracted.
#[inline]
pub fn det2_(a1: RealT, a2: RealT, b1: RealT, b2: RealT) -> RealT {
    a1.mul_add(b2, -(a2 * b1))
}

/// `det3_(a1, ..., c3)` (geom_r.h 80-81): `a1 * det2_(b2,b3,c2,c3) - b1 * det2_(a2,a3,c2,c3) + c1 *
/// det2_(a2,a3,b2,b3)`, contracted: `fma(c1, D3, fma(a1, D1, -(b1 * D2)))`.
///
/// Not inlined, and neither is [`neg_det3_`] (R1050). `qh_sethyperplane_det`'s four 4-d determinants share their
/// `det2_` values; inlined into it at opt-level 3, LLVM rewrites `-(b1 * D2)` as `b1 * (-D2)` to share `-D2`
/// between two of them, and arm64 instruction selection then makes that negated fused multiply-add one FNMADD,
/// `fma(-a, b, -c)`: an exact zero comes out `+0`, not the `-0` of `-(fma(a, b, c))`, and the normal's zero
/// coordinate changes sign (22 to 40 of the 1,500 point sets of the prepare_output, qhull_qt and triangulate
/// tests, all 4-d with a constant coordinate). Out of line, each call negates its own product.
#[inline(never)]
#[allow(clippy::too_many_arguments)]
pub fn det3_(a1: RealT, a2: RealT, a3: RealT, b1: RealT, b2: RealT, b3: RealT, c1: RealT, c2: RealT, c3: RealT) -> RealT {
    let d1 = det2_(b2, b3, c2, c3);
    let d2 = det2_(a2, a3, c2, c3);
    let d3 = det2_(a2, a3, b2, b3);
    c1.mul_add(d3, a1.mul_add(d1, -(b1 * d2)))
}

/// `-det3_(...)` as clang compiles it: the negation folded into the outer fused multiply-add only (fnmadd), the
/// inner one negated, `fma(-c1, D3, -fma(a1, D1, -(b1 * D2)))`; it differs from `-det3_` in the sign of a zero.
/// (R1048: the earlier `fma(-c1, D3, fma(-a1, D1, b1 * D2))` gave the other sign of an exact zero in 36,784 of
/// 200,000 zero-rich inputs; this form agrees with clang's in all of them.) Not inlined: see [`det3_`].
#[inline(never)]
#[allow(clippy::too_many_arguments)]
pub fn neg_det3_(a1: RealT, a2: RealT, a3: RealT, b1: RealT, b2: RealT, b3: RealT, c1: RealT, c2: RealT, c3: RealT) -> RealT {
    let d1 = det2_(b2, b3, c2, c3);
    let d2 = det2_(a2, a3, c2, c3);
    let d3 = det2_(a2, a3, b2, b3);
    (-c1).mul_add(d3, -a1.mul_add(d1, -(b1 * d2)))
}

/// `qh_gausselim(qh, rows, numrow, numcol, sign, nearzero)` (geom_r.c 620-669): Gaussian elimination with partial
/// pivoting of the numrow x numcol matrix whose rows are `rows` (rows are swapped as pointers are); flips `sign`
/// per swap; `nearzero` if a pivot is at most qh.NEARzero. A zero pivot column restarts qhull when joggle allows
/// it (`qh_joggle_restart`).
pub fn qh_gausselim(qh: &QhT, rows: &mut [&mut [RealT]], numrow: usize, numcol: usize, sign: &mut bool, nearzero: &mut bool) -> Result<(), QhRestart> {
    *nearzero = false;
    for k in 0..numrow {
        let mut pivot_abs = fabs_(rows[k][k]);
        let mut pivoti = k;
        for i in (k + 1)..numrow {
            let temp = fabs_(rows[i][k]);
            if temp > pivot_abs {
                pivot_abs = temp;
                pivoti = i;
            }
        }
        if pivoti != k {
            rows.swap(pivoti, k);
            *sign ^= true;
        }
        if pivot_abs <= qh.NEARzero[k] {
            *nearzero = true;
            if pivot_abs == 0.0 {
                // remainder of column == 0; zzinc_(Zgauss0)
                qh_joggle_restart(qh, "zero pivot for Gaussian elimination")?;
                continue; // goto LABELnextcol
            }
        }
        let pivot = rows[k][k]; // signed value of pivot, and remainder of row
        for i in (k + 1)..numrow {
            let n = rows[i][k] / pivot; // divzero() not needed since |pivot| >= |*ai|
            for j in (k + 1)..numcol {
                let ak = rows[k][j];
                let ai = rows[i][j];
                rows[i][j] = (-n).mul_add(ak, ai);
            }
        }
    }
    // wmin_(Wmindenom, pivot_abs); /* last pivot element */
    Ok(())
}

/// `qh_normalize2(qh, normal, dim, toporient, minnorm, ismin)` (geom_r.c 845-916): normalizes `normal` (its
/// first dim coordinates), negated if !toporient; a norm at most qh.MINdenom divides with `qh_divzero` and, when
/// that fails, makes the normal the unit vector of its largest coordinate. `minnorm` / `ismin`: whether the norm is
/// below *minnorm. The squared norms are contracted as clang does (`fma(n1, n1, n0 * n0)`, then each further
/// square fused onto the sum).
pub fn qh_normalize2(qh: &QhT, normal: &mut [RealT], dim: usize, toporient: bool, minnorm: Option<RealT>, ismin: &mut bool) {
    use crate::geom2_r::{qh_divzero, qh_maxabsval};
    let mut norm: RealT = 0.0;
    if dim == 2 {
        norm = normal[0].mul_add(normal[0], normal[1] * normal[1]).sqrt();
    } else if dim == 3 {
        norm = normal[2].mul_add(normal[2], normal[0].mul_add(normal[0], normal[1] * normal[1])).sqrt();
    } else if dim == 4 {
        norm = normal[3]
            .mul_add(normal[3], normal[2].mul_add(normal[2], normal[0].mul_add(normal[0], normal[1] * normal[1])))
            .sqrt();
    } else if dim > 4 {
        norm = normal[3].mul_add(normal[3], normal[2].mul_add(normal[2], normal[0].mul_add(normal[0], normal[1] * normal[1])));
        for k in 4..dim {
            norm = normal[k].mul_add(normal[k], norm);
        }
        norm = norm.sqrt();
    }
    if let Some(minnorm) = minnorm {
        *ismin = norm < minnorm;
    }
    // wmin_(Wmindenom, norm);
    if norm > qh.MINdenom {
        if !toporient {
            norm = -norm;
        }
        for x in normal.iter_mut().take(dim) {
            *x /= norm;
        }
    } else if norm == 0.0 {
        let temp = (1.0 / dim as RealT).sqrt();
        for x in normal.iter_mut().take(dim) {
            *x = temp;
        }
    } else {
        if !toporient {
            norm = -norm;
        }
        for k in 0..dim {
            let mut zerodiv = false;
            let temp = qh_divzero(normal[k], norm, qh.MINdenom_1, &mut zerodiv);
            if !zerodiv {
                normal[k] = temp;
            } else {
                let maxp = qh_maxabsval(normal, dim).expect("a coordinate");
                let temp = if normal[maxp] * norm >= 0.0 { 1.0 } else { -1.0 };
                for x in normal.iter_mut().take(dim) {
                    *x = 0.0;
                }
                normal[maxp] = temp;
                // zzinc_(Znearlysingular); trace0 "qh_normalize: norm=%2.2g too small during p%d"
                return;
            }
        }
    }
}

/// `fmax_(a, b)` (geom_r.h 35): `(a) < (b) ? (b) : (a)`.
#[inline]
pub fn fmax_(a: RealT, b: RealT) -> RealT {
    if a < b {
        b
    } else {
        a
    }
}

/// `fmin_(a, b)` (geom_r.h 43): `(a) > (b) ? (b) : (a)`.
#[inline]
pub fn fmin_(a: RealT, b: RealT) -> RealT {
    if a > b {
        b
    } else {
        a
    }
}

/// `maximize_(maxval, val)` (geom_r.h 51).
#[inline]
pub fn maximize_(maxval: &mut RealT, val: RealT) {
    if *maxval < val {
        *maxval = val;
    }
}

/// `minimize_(minval, val)` (geom_r.h 59).
#[inline]
pub fn minimize_(minval: &mut RealT, val: RealT) {
    if *minval > val {
        *minval = val;
    }
}

/// `qh_backnormal(qh, rows, numrow, numcol, sign, normal, nearzero)` (geom_r.c 560-600): back substitution of the
/// upper triangular rows into `normal` (the last coordinate +-1); a zero diagonal makes that coordinate +-1 and the
/// rest 0, sets `nearzero` and may restart qhull (`qh_joggle_restart`).
pub fn qh_backnormal(qh: &QhT, rows: &[&mut [RealT]], numrow: usize, numcol: usize, sign: bool, normal: &mut [RealT], nearzero: &mut bool) -> Result<(), QhRestart> {
    use crate::geom2_r::qh_divzero;
    let mut zerocol: i64 = -1;
    let mut normalp = numcol as i64 - 1;
    normal[normalp as usize] = if sign { -1.0 } else { 1.0 };
    normalp -= 1;
    for i in (0..numrow).rev() {
        let np = normalp as usize;
        normal[np] = 0.0;
        for j in (i + 1)..numcol {
            // *normalp -= *ai++ * *ak++;
            normal[np] = (-rows[i][j]).mul_add(normal[j - i - 1 + np + 1], normal[np]);
        }
        let diagonal = rows[i][i];
        if fabs_(diagonal) > qh.MINdenom_2 {
            normal[np] /= diagonal;
            normalp -= 1;
        } else {
            let mut waszero = false;
            normal[np] = qh_divzero(normal[np], diagonal, qh.MINdenom_1_2, &mut waszero);
            if waszero {
                zerocol = i as i64;
                normal[np] = if sign { -1.0 } else { 1.0 };
                normalp -= 1;
                for t in (np + 1)..numcol {
                    normal[t] = 0.0;
                }
            } else {
                normalp -= 1;
            }
        }
    }
    if zerocol != -1 {
        *nearzero = true;
        // zzinc_(Zback0);
        qh_joggle_restart(qh, "zero diagonal on back substitution")?;
    }
    Ok(())
}

/// `qh_sethyperplane_det(qh, dim, rows, point0, toporient, normal, offset, nearzero)` (geom_r.c 1152-1238): the
/// hyperplane through the dim points `rows` by determinants, for dimension 2, 3 or 4; `nearzero` if a point is farther
/// than qh.DISTround from it. `point0` gives the offset; a row is skipped in the check when it is point0 itself (the
/// same coordinates in memory, as C compares the pointers).
#[allow(clippy::too_many_arguments)]
pub fn qh_sethyperplane_det(
    qh: &QhT,
    dim: usize,
    rows: &[&[RealT]],
    point0: &[RealT],
    toporient: bool,
    normal: &mut [RealT],
    offset: &mut RealT,
    nearzero: &mut bool,
) {
    let c = |r: usize, k: usize| rows[r][k];
    let dx = |p1: usize, p2: usize| c(p1, 0) - c(p2, 0);
    let dy = |p1: usize, p2: usize| c(p1, 1) - c(p2, 1);
    let dz = |p1: usize, p2: usize| c(p1, 2) - c(p2, 2);
    let dw = |p1: usize, p2: usize| c(p1, 3) - c(p2, 3);
    let p0 = |k: usize| point0[k];
    let mut ismin = false;
    if dim == 2 {
        normal[0] = dy(1, 0);
        normal[1] = dx(0, 1);
        qh_normalize2(qh, normal, dim, toporient, None, &mut ismin);
        // -(a*b + c*d): clang folds the negation into the fused multiply-add (fnmadd), fma(-a, b, -(c*d))
        *offset = (-p0(0)).mul_add(normal[0], -(p0(1) * normal[1]));
        *nearzero = false; // since nearzero norm => incident points
    } else if dim == 3 {
        normal[0] = det2_(dy(2, 0), dz(2, 0), dy(1, 0), dz(1, 0));
        normal[1] = det2_(dx(1, 0), dz(1, 0), dx(2, 0), dz(2, 0));
        normal[2] = det2_(dx(2, 0), dy(2, 0), dx(1, 0), dy(1, 0));
        qh_normalize2(qh, normal, dim, toporient, None, &mut ismin);
        let dot = |q: &dyn Fn(usize) -> RealT| q(2).mul_add(normal[2], q(0).mul_add(normal[0], q(1) * normal[1]));
        // the negation folded into the last fused multiply-add only (fnmadd; measured: one level, not two)
        *offset = (-p0(2)).mul_add(normal[2], -p0(0).mul_add(normal[0], p0(1) * normal[1]));
        let maxround = qh.DISTround;
        for i in (0..dim).rev() {
            let point = rows[i];
            if !std::ptr::eq(point.as_ptr(), point0.as_ptr()) {
                let pk = |k: usize| point[k];
                let dist = *offset + dot(&pk);
                if dist > maxround || dist < -maxround {
                    *nearzero = true;
                    break;
                }
            }
        }
    } else if dim == 4 {
        normal[0] = neg_det3_(dy(2, 0), dz(2, 0), dw(2, 0), dy(1, 0), dz(1, 0), dw(1, 0), dy(3, 0), dz(3, 0), dw(3, 0));
        normal[1] = det3_(dx(2, 0), dz(2, 0), dw(2, 0), dx(1, 0), dz(1, 0), dw(1, 0), dx(3, 0), dz(3, 0), dw(3, 0));
        normal[2] = neg_det3_(dx(2, 0), dy(2, 0), dw(2, 0), dx(1, 0), dy(1, 0), dw(1, 0), dx(3, 0), dy(3, 0), dw(3, 0));
        normal[3] = det3_(dx(2, 0), dy(2, 0), dz(2, 0), dx(1, 0), dy(1, 0), dz(1, 0), dx(3, 0), dy(3, 0), dz(3, 0));
        qh_normalize2(qh, normal, dim, toporient, None, &mut ismin);
        let dot = |q: &dyn Fn(usize) -> RealT| {
            q(3).mul_add(normal[3], q(2).mul_add(normal[2], q(0).mul_add(normal[0], q(1) * normal[1])))
        };
        // the negation folded into the last fused multiply-add only (fnmadd; measured: one level, not two)
        *offset = (-p0(3)).mul_add(normal[3], -p0(2).mul_add(normal[2], p0(0).mul_add(normal[0], p0(1) * normal[1])));
        let maxround = qh.DISTround;
        for i in (0..dim).rev() {
            let point = rows[i];
            if !std::ptr::eq(point.as_ptr(), point0.as_ptr()) {
                let pk = |k: usize| point[k];
                let dist = *offset + dot(&pk);
                if dist > maxround || dist < -maxround {
                    *nearzero = true;
                    break;
                }
            }
        }
    }
    // if (*nearzero) zzinc_(Zminnorm);
}

/// `qh_sethyperplane_gauss(qh, dim, rows, point0, toporient, normal, offset, nearzero)` (geom_r.c 1250-1283): the
/// hyperplane through point0 whose directions are the dim-1 `rows` (point - point0), by Gaussian elimination and
/// back substitution.
#[allow(clippy::too_many_arguments)]
pub fn qh_sethyperplane_gauss(
    qh: &QhT,
    dim: usize,
    rows: &mut [&mut [RealT]],
    point0: &[RealT],
    toporient: bool,
    normal: &mut [RealT],
    offset: &mut RealT,
    nearzero: &mut bool,
) -> Result<(), QhRestart> {
    let mut sign = toporient;
    let mut nearzero2 = false;
    qh_gausselim(qh, rows, dim - 1, dim, &mut sign, nearzero)?;
    for k in (0..dim - 1).rev() {
        if rows[k][k] < 0.0 {
            sign ^= true;
        }
    }
    // either way (nearzero or not) the normal is the back substitution; zzinc_(Znearlysingular)
    qh_backnormal(qh, rows, dim - 1, dim, sign, normal, &mut nearzero2)?;
    if nearzero2 {
        *nearzero = true;
    }
    let mut ismin = false;
    qh_normalize2(qh, normal, dim, true, None, &mut ismin);
    *offset = -(point0[0] * normal[0]);
    for k in 1..dim {
        // *offset -= *pointcoord++ * *normalcoef++;
        *offset = (-point0[k]).mul_add(normal[k], *offset);
    }
    Ok(())
}

/// `qh_distplane(qh, point, facet, dist)` (geom_r.c 36-101): the signed distance of `point` (the offset of its first
/// coordinate in `coords`) to facet's hyperplane, `offset + p0*n0 + p1*n1 + ...` left to right (each term fused onto
/// the sum), plus the random perturbation with 'Rn'. Trace output (qh.IStracing >= 4) is not kept.
pub fn qh_distplane(qh: &mut QhT, coords: &[RealT], point: usize, facet: crate::libqhull_r::FacetId) -> RealT {
    let dim = qh.hull_dim as usize;
    let f = &qh.facets[facet];
    let mut dist = f.offset;
    // switch (qh->hull_dim): the unrolled cases 2-8 and the default loop sum in the same order
    for k in 0..dim {
        dist = coords[point + k].mul_add(f.normal[k], dist);
    }
    // zzinc_(Zdistplane);
    if !qh.RANDOMdist && qh.IStracing < 4 {
        return dist;
    }
    if qh.RANDOMdist {
        let randr = crate::random_r::qh_rand(qh) as RealT;
        dist = ((2.0 * randr / crate::random_r::QH_RANDOMMAX - 1.0) * qh.RANDOMfactor).mul_add(qh.MAXabs_coord, dist);
    }
    dist
}

/// `qh_getangle(qh, vect1, vect2)` (geom_r.c 644-656): the inner product of two hull_dim vectors (each term fused onto
/// the sum, from 0), plus the random perturbation with 'Rn'.
pub fn qh_getangle(qh: &mut QhT, vect1: &[RealT], vect2: &[RealT]) -> RealT {
    let mut angle: RealT = 0.0;
    for k in 0..qh.hull_dim as usize {
        angle = vect1[k].mul_add(vect2[k], angle);
    }
    if qh.RANDOMdist {
        let randr = crate::random_r::qh_rand(qh) as RealT;
        angle = (2.0 * randr / crate::random_r::QH_RANDOMMAX - 1.0).mul_add(qh.RANDOMfactor, angle);
    }
    angle
}

/// `qh_getcenter(qh, vertices)` (geom_r.c): the average of the vertices' points (a new point; at least 2 vertices).
pub fn qh_getcenter(qh: &QhT, coords: &[RealT], vertices: &crate::qset_r::SetT) -> Vec<RealT> {
    let count = crate::qset_r::qh_setsize(Some(vertices));
    if count < 2 {
        panic!("qhull internal error (qh_getcenter): not defined for {count} points");
    }
    let dim = qh.hull_dim as usize;
    let mut center = vec![0.0; dim]; // qh_memalloc(qh, qh->normal_size)
    for (k, coord) in center.iter_mut().enumerate() {
        *coord = 0.0;
        for v in vertices.elements() {
            *coord += coords[qh.vertices[v].point.expect("point") + k];
        }
        *coord /= count as RealT; // count>=2 by QH6003
    }
    center
}

/// `qh_projectpoint(qh, point, facet, dist)` (geom_r.c): `point - dist * normal` (a new point), each coordinate one
/// fused multiply-add.
pub fn qh_projectpoint(qh: &QhT, point: &[RealT], facet: crate::libqhull_r::FacetId, dist: RealT) -> Vec<RealT> {
    let normal = &qh.facets[facet].normal;
    (0..qh.hull_dim as usize).map(|k| (-dist).mul_add(normal[k], point[k])).collect()
}

/// `qh_getcentrum(qh, facet)` (geom_r.c): the facet's center projected onto its hyperplane.
pub fn qh_getcentrum(qh: &mut QhT, coords: &[RealT], facet: crate::libqhull_r::FacetId) -> Vec<RealT> {
    let vertices = qh.facets[facet].vertices.clone().expect("vertices");
    let point = qh_getcenter(qh, coords, &vertices);
    // zzinc_(Zcentrumtests);
    let dist = qh_distplane(qh, &point, 0, facet);
    qh_projectpoint(qh, &point, facet, dist) // qh_memfree(point)
}

/// `qh_ZEROdelaunay` (user_r.h 1029)
pub const QH_ZERODELAUNAY: RealT = 2.0;

/// `qh_setfacetplane(qh, facet)` (geom_r.c 929-1040): facet's hyperplane through its vertices (by determinants up to
/// dimension 4, else, or when nearly singular, by Gaussian elimination, oriented away from qh.interior_point),
/// upperdelaunay for 'd', the vertices' distances for statistics, tracing or joggle (raising qh.max_outside), then
/// `qh_checkflipped`. The trace output of qh.tracefacet (qh_printsummary, qh_printfacet) is not kept; its
/// qh.IStracing = 5 while the call runs is.
pub fn qh_setfacetplane(qh: &mut QhT, coords: &[RealT], facet: crate::libqhull_r::FacetId) -> Result<(), QhRestart> {
    use crate::libqhull_r::REAL_MAX;
    let dim = qh.hull_dim as usize;
    let mut oldtrace = 0;
    let vertices = qh.facets[facet].vertices.clone().expect("vertices");
    let vpoints: Vec<usize> = vertices.elements().iter().map(|&v| qh.vertices[v].point.expect("point")).collect();
    let point0 = vpoints[0];
    let mut nearzero = false;
    qh.zsetplane += 1; // zzinc_(Zsetplane)
    if qh.facets[facet].normal.is_empty() {
        qh.facets[facet].normal = vec![0.0; dim]; // qh_memalloc_(qh, normsize, ...)
    }
    if facet == qh.tracefacet {
        oldtrace = qh.IStracing;
        qh.IStracing = 5;
        // if (zzval_(Ztotmerge)) qh_printsummary(qh, qh->ferr);
    }
    let toporient = qh.facets[facet].toporient;
    let mut normal = std::mem::take(&mut qh.facets[facet].normal);
    let mut offset = qh.facets[facet].offset;
    if dim <= 4 {
        if qh.RANDOMdist {
            // gm_matrix rows: each vertex point scaled by qh_randomfactor per coordinate
            let mut gm: Vec<RealT> = Vec::with_capacity(vpoints.len() * dim);
            for &p in &vpoints {
                for k in 0..dim {
                    let (a, b) = (qh.RANDOMa, qh.RANDOMb);
                    let f = crate::random_r::qh_randomfactor(qh, a, b);
                    gm.push(coords[p + k] * f);
                }
            }
            let rows: Vec<&[RealT]> = gm.chunks(dim).collect();
            qh_sethyperplane_det(qh, dim, &rows, &coords[point0..point0 + dim], toporient, &mut normal, &mut offset, &mut nearzero);
        } else {
            let rows: Vec<&[RealT]> = vpoints.iter().map(|&p| &coords[p..p + dim]).collect();
            qh_sethyperplane_det(qh, dim, &rows, &coords[point0..point0 + dim], toporient, &mut normal, &mut offset, &mut nearzero);
        }
    }
    if dim > 4 || nearzero {
        let mut m: Vec<Vec<RealT>> = Vec::new();
        for &p in &vpoints {
            if p != point0 {
                m.push((0..dim).map(|k| coords[p + k] - coords[point0 + k]).collect());
            }
        }
        // qh->gm_row[i]= gmcoord;  /* for areasimplex */ (a scratch row past the matrix)
        if qh.RANDOMdist {
            for row in m.iter_mut().take(dim - 1) {
                for x in row.iter_mut() {
                    let (a, b) = (qh.RANDOMa, qh.RANDOMb);
                    *x *= crate::random_r::qh_randomfactor(qh, a, b);
                }
            }
        }
        let p0: Vec<RealT> = (0..dim).map(|k| coords[point0 + k]).collect();
        let mut rows: Vec<&mut [RealT]> = m.iter_mut().map(|r| r.as_mut_slice()).collect();
        qh_sethyperplane_gauss(qh, dim, &mut rows, &p0, toporient, &mut normal, &mut offset, &mut nearzero)?;
        qh.facets[facet].normal = normal;
        qh.facets[facet].offset = offset;
        if nearzero && crate::geom2_r::qh_orientoutside(qh, facet) {
            // trace0 "qh_setfacetplane: flipped orientation due to nearzero gauss and interior_point test"
        }
    } else {
        qh.facets[facet].normal = normal;
        qh.facets[facet].offset = offset;
    }
    qh.facets[facet].upperdelaunay = false;
    if qh.DELAUNAY {
        let last = qh.facets[facet].normal[dim - 1];
        if qh.UPPERdelaunay {
            // matches qh_triangulate_facet and qh.lower_threshold in qh_initbuild
            if last >= qh.ANGLEround * QH_ZERODELAUNAY {
                qh.facets[facet].upperdelaunay = true;
            }
        } else if last > -qh.ANGLEround * QH_ZERODELAUNAY {
            qh.facets[facet].upperdelaunay = true;
        }
    }
    if qh.PRINTstatistics || qh.IStracing != 0 || qh.TRACElevel != 0 || qh.JOGGLEmax < REAL_MAX {
        qh.old_randomdist = qh.RANDOMdist;
        qh.RANDOMdist = false;
        for &p in &vpoints {
            if p != point0 {
                // zinc_(Zdiststat);
                let dist = fabs_(qh_distplane(qh, coords, p, facet));
                // zinc_(Znewvertex); wadd_(Wnewvertex, dist);
                if dist > qh.wnewvertexmax {
                    qh.wnewvertexmax = dist;
                    if dist > qh.max_outside {
                        qh.max_outside = dist; // used by qh_maxouter(qh)
                        // dist > qh.TRACEdist: trace message and qh_errprint "DISTANT" (output only)
                    }
                }
                // else if (-dist > qh->TRACEdist): the same trace (output only)
            }
        }
        qh.RANDOMdist = qh.old_randomdist;
    }
    // qh.IStracing >= 4: the facet's offset and normal written to qh.ferr (output only)
    crate::poly_r::qh_checkflipped(qh, facet, None, true)?; // qh_ALL
    if facet == qh.tracefacet {
        qh.IStracing = oldtrace;
        // qh_printfacet(qh, qh->ferr, facet);
    }
    Ok(())
}

/// `qh_USEfindbestnew` (user_r.h 903): `zzval_(Ztotmerge) > 50`.
#[inline]
pub fn qh_usefindbestnew(qh: &QhT) -> bool {
    qh.ztotmerge > 50
}

/// `qh_DISToutside` (user_r.h 730): `(qh_USEfindbestnew ? 2 : 1) * fmax_((qh->MERGING ? 2 : 1) * qh->MINoutside,
/// qh->max_outside)`.
#[inline]
pub fn qh_distoutside(qh: &QhT) -> RealT {
    (if qh_usefindbestnew(qh) { 2.0 } else { 1.0 }) * fmax_((if qh.MERGING { 2.0 } else { 1.0 }) * qh.MINoutside, qh.max_outside)
}

/// `qh_SEARCHdist` (user_r.h 888): `(qh_USEfindbestnew ? 2 : 1) * (qh->max_outside + 2 * qh->DISTround +
/// fmax_(qh->MINvisible, qh->MAXcoplanar))`, the `2 * DISTround` fused onto max_outside.
#[inline]
pub fn qh_searchdist(qh: &QhT) -> RealT {
    (if qh_usefindbestnew(qh) { 2.0 } else { 1.0 }) * (2.0f64.mul_add(qh.DISTround, qh.max_outside) + fmax_(qh.MINvisible, qh.MAXcoplanar))
}

/// `qh_findbesthorizon(qh, ischeckmax, point, startfacet, noupper, bestdist, numpart)` (geom_r.c 281-410): searches
/// the horizon of startfacet (and the coplanar facets reached, within qh_SEARCHdist) for the facet farthest below the
/// point; with ischeckmax, raises f.maxoutside on the way.
pub fn qh_findbesthorizon(qh: &mut QhT, ischeckmax: bool, coords: &[RealT], point: usize, startfacet: crate::libqhull_r::FacetId, noupper: bool, bestdist: &mut RealT, numpart: &mut i32) -> crate::libqhull_r::FacetId {
    use crate::qset_r::{qh_setappend, qh_setdellast, qh_setsize, qh_settruncate};
    let mut bestfacet = startfacet;
    let mut nextfacet = 0;
    let mut coplanarfacetset_size = 0;
    qh.visit_id = qh.visit_id.wrapping_add(1);
    let visitid = qh.visit_id;
    if ischeckmax {
        // #if qh_MAXoutside
        if (!qh.ONLYgood || qh.facets[startfacet].good) && *bestdist > qh.facets[startfacet].maxoutside {
            qh.facets[startfacet].maxoutside = *bestdist;
        }
    } // else zinc_(Zfindhorizon)
    let searchdist = qh_searchdist(qh); // a multiple of qh.max_outside and precision constants
    let mut minsearch = *bestdist - searchdist;
    if ischeckmax {
        // Always check coplanar facets.
        minimize_(&mut minsearch, -searchdist);
    }
    qh.facets[startfacet].visitid = visitid;
    let mut facet = startfacet;
    loop {
        let is_5x_minsearch = ischeckmax && qh.facets[facet].nummerge > 10 && qh_setsize(qh.facets[facet].neighbors.as_ref()) > 100;
        for neighbor in qh.facets[facet].neighbors.clone().map(|s| s.elements()).unwrap_or_default() {
            if qh.facets[neighbor].visitid == visitid {
                continue;
            }
            qh.facets[neighbor].visitid = visitid;
            if !qh.facets[neighbor].flipped {
                // neighbors of flipped facets always searched via nextfacet
                let dist = qh_distplane(qh, coords, point, neighbor);
                *numpart += 1;
                if dist > *bestdist {
                    if !qh.facets[neighbor].upperdelaunay || ischeckmax || (!noupper && dist >= qh.MINoutside) {
                        if !ischeckmax {
                            minsearch = dist - searchdist;
                            if dist > *bestdist + searchdist {
                                // zinc_(Zfindjump); everything in qh.coplanarfacetset at least searchdist below
                                coplanarfacetset_size = 0;
                            }
                        }
                        bestfacet = neighbor;
                        *bestdist = dist;
                    }
                } else if is_5x_minsearch {
                    if dist < 5.0 * minsearch {
                        continue; // skip this neighbor, do not set nextfacet.  dist is negative
                    }
                } else if dist < minsearch {
                    continue; // skip this neighbor, do not set nextfacet.  If ischeckmax, dist can't be positive
                }
                // #if qh_MAXoutside
                if ischeckmax && dist > qh.facets[neighbor].maxoutside {
                    qh.facets[neighbor].maxoutside = dist;
                }
            }
            if nextfacet != 0 {
                let was = coplanarfacetset_size;
                coplanarfacetset_size += 1;
                if was == 0 {
                    let set = qh.coplanarfacetset.as_mut().expect("coplanarfacetset");
                    set.e[0] = nextfacet; // SETfirst_(qh->coplanarfacetset)= nextfacet
                    qh_settruncate(set, 1); // SETtruncate_
                } else {
                    let mut set = qh.coplanarfacetset.take();
                    qh_setappend(&mut qh.qhmem, &mut set, nextfacet);
                    qh.coplanarfacetset = set;
                }
            }
            nextfacet = neighbor;
        }
        facet = nextfacet;
        if facet != 0 {
            nextfacet = 0;
        } else if coplanarfacetset_size == 0 {
            break;
        } else {
            coplanarfacetset_size -= 1;
            if coplanarfacetset_size == 0 {
                let set = qh.coplanarfacetset.as_mut().expect("coplanarfacetset");
                facet = set.e[0];
                qh_settruncate(set, 0);
            } else {
                facet = qh_setdellast(qh.coplanarfacetset.as_mut());
            }
        }
    }
    // !ischeckmax: zadd_(Zfindhorizontot ...), zmax_, zinc_(Znewbesthorizon)
    bestfacet
}

/// `qh_findbestnew(qh, point, startfacet, dist, bestoutside, isoutside, numpart)` (geom_r.c 412-519): the new facet
/// (from startfacet to the end of the list, then qh.newfacet_list up to startfacet) farthest below the point, stopping
/// at one qh_DISToutside above, then its horizon (qh_findbesthorizon); returns (facet, dist).
pub fn qh_findbestnew(qh: &mut QhT, coords: &[RealT], point: usize, startfacet: crate::libqhull_r::FacetId, bestoutside: bool, isoutside: Option<&mut bool>, numpart: &mut i32) -> (crate::libqhull_r::FacetId, RealT) {
    use crate::libqhull_r::REAL_MAX;
    let mut bestdist = -REAL_MAX / 2.0;
    let mut bestfacet = 0;
    let oldtrace = qh.IStracing;
    qh.visit_id = qh.visit_id.wrapping_add(1);
    let visitid = qh.visit_id;
    let mut distoutside = 0.0;
    let testhorizon = true; // needed if precise, e.g., rbox c D6 | qhull Q0 Tv
    if startfacet == 0 || qh.facets[startfacet].next == 0 {
        if qh.MERGING {
            panic!("qhull topology error (qh_findbestnew): merging has formed and deleted a cone of new facets.  Can not continue.");
        } else {
            panic!("qhull internal error (qh_findbestnew): no new facets for point p{}", qh.furthest_id);
        }
    }
    // zinc_(Zfindnew);
    let isdistoutside = if qh.BESToutside || bestoutside {
        false
    } else {
        distoutside = qh_distoutside(qh); // multiple of qh.MINoutside & qh.max_outside, see user_r.h
        true
    };
    let mut isoutside = isoutside;
    if let Some(o) = isoutside.as_deref_mut() {
        *o = true;
    }
    *numpart = 0;
    if qh.IStracing >= 4 || (qh.TRACElevel != 0 && qh.TRACEpoint >= 0 && qh.TRACEpoint == point_id_of(qh, point)) {
        if qh.TRACElevel > qh.IStracing {
            qh.IStracing = qh.TRACElevel;
        }
        // qh_fprintf 8008-8010 (trace output)
    }
    let mut dist = 0.0;
    // visit all new facets starting with startfacet, maybe qh->facet_list
    let mut start = startfacet;
    let mut done = false;
    for i in 0..2 {
        let mut facet = start;
        while facet != 0 && qh.facets[facet].next != 0 {
            if facet == startfacet && i != 0 {
                break;
            }
            qh.facets[facet].visitid = visitid;
            if !qh.facets[facet].flipped {
                dist = qh_distplane(qh, coords, point, facet);
                *numpart += 1;
                if dist > bestdist && (!qh.facets[facet].upperdelaunay || dist >= qh.MINoutside) {
                    bestfacet = facet;
                    if isdistoutside && dist >= distoutside {
                        done = true; // goto LABELreturn_bestnew
                        break;
                    }
                    bestdist = dist;
                }
            }
            facet = qh.facets[facet].next;
        }
        if done {
            break;
        }
        start = qh.newfacet_list;
    }
    if !done {
        if testhorizon || bestfacet == 0 {
            // testhorizon is always True.  Keep the same code as qh_findbest
            let s = if bestfacet != 0 { bestfacet } else { startfacet };
            bestfacet = qh_findbesthorizon(qh, false, coords, point, s, false, &mut bestdist, numpart);
        }
        dist = bestdist;
        if let Some(o) = isoutside.as_deref_mut() {
            if dist < qh.MINoutside {
                *o = false;
            }
        }
    }
    // LABELreturn_bestnew: zadd_(Zfindnewtot), zmax_(Zfindnewmax)
    qh.IStracing = oldtrace;
    (bestfacet, dist)
}

/// `qh_pointid(qh, point)` of a point given by its offset (the trace conditions of qh_findbest*).
fn point_id_of(qh: &QhT, point: usize) -> i32 {
    crate::poly2_r::qh_pointid(qh, Some(point))
}

/// `qh_findbest(qh, point, startfacet, bestoutside, isnewfacets, noupper, dist, isoutside, numpart)` (geom_r.c
/// 140-279): a directed search from startfacet for the facet farthest below the point (stopping at one it is outside of
/// unless bestoutside), then qh_findbestnew, qh_findbestlower or qh_findbesthorizon; returns (facet, dist).
#[allow(clippy::too_many_arguments)]
pub fn qh_findbest(
    qh: &mut QhT,
    coords: &[RealT],
    point: usize,
    startfacet: crate::libqhull_r::FacetId,
    bestoutside: bool,
    isnewfacets: bool,
    noupper: bool,
    isoutside: Option<&mut bool>,
    numpart: &mut i32,
) -> (crate::libqhull_r::FacetId, RealT) {
    use crate::libqhull_r::REAL_MAX;
    let mut bestdist = -REAL_MAX / 2.0; // avoid underflow
    let mut bestfacet = 0;
    let mut lastfacet = 0;
    let oldtrace = qh.IStracing;
    qh.visit_id = qh.visit_id.wrapping_add(1);
    let visitid = qh.visit_id;
    let mut numpartnew = 0;
    let mut testhorizon = true;
    let mut dist;
    // zinc_(Zfindbest);
    if qh.IStracing >= 4 || (qh.TRACElevel != 0 && qh.TRACEpoint >= 0 && qh.TRACEpoint == point_id_of(qh, point)) {
        if qh.TRACElevel > qh.IStracing {
            qh.IStracing = qh.TRACElevel;
        }
    }
    let mut isoutside = isoutside;
    if let Some(o) = isoutside.as_deref_mut() {
        *o = true;
    }
    let finish = |qh: &mut QhT, numpart: &mut i32, numpartnew: i32| {
        // LABELreturn_best: zadd_(Zfindbesttot), zmax_(Zfindbestmax)
        *numpart += numpartnew;
        qh.IStracing = oldtrace;
    };
    if !qh.facets[startfacet].flipped {
        // test startfacet before testing its neighbors
        *numpart = 1;
        dist = qh_distplane(qh, coords, point, startfacet); // this code is duplicated below
        if !bestoutside && dist >= qh.MINoutside && (!qh.facets[startfacet].upperdelaunay || !noupper) {
            finish(qh, numpart, numpartnew);
            return (startfacet, dist);
        }
        bestdist = dist;
        if !qh.facets[startfacet].upperdelaunay {
            bestfacet = startfacet;
        }
    } else {
        *numpart = 0;
    }
    qh.facets[startfacet].visitid = visitid;
    let mut facet = startfacet;
    while facet != 0 {
        lastfacet = facet;
        let mut switch_to = 0;
        for neighbor in qh.facets[facet].neighbors.clone().map(|s| s.elements()).unwrap_or_default() {
            if !qh.facets[neighbor].newfacet && isnewfacets {
                continue;
            }
            if qh.facets[neighbor].visitid == visitid {
                continue;
            }
            qh.facets[neighbor].visitid = visitid;
            if !qh.facets[neighbor].flipped {
                // code duplicated above
                *numpart += 1;
                dist = qh_distplane(qh, coords, point, neighbor);
                if dist > bestdist {
                    if !bestoutside && dist >= qh.MINoutside && (!qh.facets[neighbor].upperdelaunay || !noupper) {
                        finish(qh, numpart, numpartnew);
                        return (neighbor, dist);
                    }
                    if !qh.facets[neighbor].upperdelaunay {
                        bestfacet = neighbor;
                        bestdist = dist;
                        switch_to = neighbor;
                        break; // switch to neighbor
                    } else if bestfacet == 0 {
                        bestdist = dist;
                        switch_to = neighbor;
                        break; // switch to neighbor
                    }
                }
            }
        }
        facet = switch_to; // non-NULL only if *dist>bestdist
    }
    if isnewfacets {
        if bestfacet == 0 {
            // startfacet is upperdelaunay (or flipped) w/o !flipped newfacet neighbors
            let nl = qh.newfacet_list;
            let (f, d) = qh_findbestnew(qh, coords, point, nl, bestoutside, isoutside.as_deref_mut(), &mut numpartnew);
            bestfacet = f;
            bestdist = d;
            testhorizon = false; // qh_findbestnew calls qh_findbesthorizon
        } else if !qh.findbest_notsharp && bestdist < -qh.DISTround {
            if crate::poly2_r::qh_sharpnewfacets(qh) {
                // seldom used, qh_findbestnew will retest all facets; zinc_(Zfindnewsharp)
                let (f, d) = qh_findbestnew(qh, coords, point, bestfacet, bestoutside, isoutside.as_deref_mut(), &mut numpartnew);
                bestfacet = f;
                bestdist = d;
                testhorizon = false;
                qh.findbestnew = true;
            } else {
                qh.findbest_notsharp = true;
            }
        }
    }
    if bestfacet == 0 {
        let (f, d) = crate::poly2_r::qh_findbestlower(qh, coords, lastfacet, point, numpart); // lastfacet is non-NULL
        bestfacet = f;
        bestdist = d;
    }
    if testhorizon {
        // qh_findbestnew not called
        bestfacet = qh_findbesthorizon(qh, false, coords, point, bestfacet, noupper, &mut bestdist, &mut numpartnew);
    }
    dist = bestdist;
    if let Some(o) = isoutside.as_deref_mut() {
        if bestdist < qh.MINoutside {
            *o = false;
        }
    }
    finish(qh, numpart, numpartnew);
    (bestfacet, dist)
}

/// `qh_getdistance(qh, facet, neighbor, mindist, maxdist)` (geom_r.c 728-766): the largest distance (in absolute
/// value) of facet's vertices not in neighbor to neighbor's hyperplane; (distance, mindist, maxdist). Leaves v.seen of
/// both facets' vertices as C.
pub fn qh_getdistance(qh: &mut QhT, coords: &[RealT], facet: crate::libqhull_r::FacetId, neighbor: crate::libqhull_r::FacetId) -> (RealT, RealT, RealT) {
    let fv = qh.facets[facet].vertices.clone().expect("vertices").elements();
    for &v in &fv {
        qh.vertices[v].seen = false;
    }
    for v in qh.facets[neighbor].vertices.clone().expect("vertices").elements() {
        qh.vertices[v].seen = true;
    }
    let (mut mind, mut maxd): (RealT, RealT) = (0.0, 0.0);
    for &v in &fv {
        if !qh.vertices[v].seen {
            // zzinc_(Zbestdist)
            let point = qh.vertices[v].point.expect("point");
            let dist = qh_distplane(qh, coords, point, neighbor);
            if dist < mind {
                mind = dist;
            } else if dist > maxd {
                maxd = dist;
            }
        }
    }
    let (mindist, maxdist) = (mind, maxd);
    let mind = -mind;
    (if maxd > mind { maxd } else { mind }, mindist, maxdist)
}
