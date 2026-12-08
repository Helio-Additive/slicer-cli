//! geom2_r.c (qhull 2020.2), infrequently used geometric routines, as the engine's libqhullstatic_r computes them.
use crate::geom_r::{det2_, det3_, fabs_, qh_gausselim};
use crate::libqhull_r::{QhRestart, QhT, RealT};

/// `qh_determinant(qh, rows, dim, nearzero)` (geom2_r.c 84-112): the determinant of the dim x dim matrix `rows`
/// (det2_ / det3_, else Gaussian elimination, which reorders `rows`); `nearzero` if it is near zero.
pub fn qh_determinant(qh: &QhT, rows: &mut [&mut [RealT]], dim: usize, nearzero: &mut bool) -> Result<RealT, QhRestart> {
    let mut det: RealT;
    let mut sign = false;
    *nearzero = false;
    if dim < 2 {
        panic!("qhull internal error (qh_determinate): only implemented for dimension >= 2");
    } else if dim == 2 {
        det = det2_(rows[0][0], rows[0][1], rows[1][0], rows[1][1]);
        if fabs_(det) < 10.0 * qh.NEARzero[1] {
            *nearzero = true;
        }
    } else if dim == 3 {
        det = det3_(rows[0][0], rows[0][1], rows[0][2], rows[1][0], rows[1][1], rows[1][2], rows[2][0], rows[2][1], rows[2][2]);
        if fabs_(det) < 10.0 * qh.NEARzero[2] {
            *nearzero = true;
        }
    } else {
        qh_gausselim(qh, rows, dim, dim, &mut sign, nearzero)?; // if nearzero, diagonal still ok
        det = 1.0;
        for i in (0..dim).rev() {
            det *= rows[i][i];
        }
        if sign {
            det = -det;
        }
    }
    Ok(det)
}

/// `qh_divzero(numer, denom, mindenom1, zerodiv)` (geom2_r.c 446-468): numer / denom, or 0 with `zerodiv` when
/// the quotient would overflow 1 / mindenom1.
pub fn qh_divzero(numer: RealT, denom: RealT, mindenom1: RealT, zerodiv: &mut bool) -> RealT {
    if numer < mindenom1 && numer > -mindenom1 {
        let numerx = fabs_(numer);
        let denomx = fabs_(denom);
        if numerx < denomx {
            *zerodiv = false;
            return numer / denom;
        } else {
            *zerodiv = true;
            return 0.0;
        }
    }
    let temp = denom / numer;
    if temp > mindenom1 || temp < -mindenom1 {
        *zerodiv = false;
        numer / denom
    } else {
        *zerodiv = true;
        0.0
    }
}

/// `qh_maxabsval(normal, dim)` (geom2_r.c 1058-1071): the index of the coordinate of largest absolute value (the
/// first of equal ones), None if every one is NaN.
pub fn qh_maxabsval(normal: &[RealT], dim: usize) -> Option<usize> {
    let mut maxval = -crate::libqhull_r::REAL_MAX;
    let mut maxp = None;
    for (k, &x) in normal.iter().enumerate().take(dim) {
        let absval = fabs_(x);
        if absval > maxval {
            maxval = absval;
            maxp = Some(k);
        }
    }
    maxp
}

/// `qh_distround(qh, dimension, maxabs, maxsumabs)` (geom2_r.c 408-424): the maximum round off error for a
/// distance computation, `REALepsilon * (dimension * maxdistsum * 1.01 + maxabs)` (contracted), plus the random
/// factor with 'Rn'.
pub fn qh_distround(qh: &QhT, dimension: i32, maxabs: RealT, maxsumabs: RealT) -> RealT {
    use crate::geom_r::minimize_;
    use crate::libqhull_r::REAL_EPSILON;
    let mut maxdistsum = (dimension as RealT).sqrt() * maxabs;
    minimize_(&mut maxdistsum, maxsumabs);
    let mut maxround = REAL_EPSILON * (dimension as RealT * maxdistsum).mul_add(1.01, maxabs); // adds maxabs for offset
    if qh.RANDOMdist {
        let delta = qh.RANDOMfactor * maxabs;
        maxround += delta;
    }
    maxround
}

/// `qh_maxmin(qh, points, numpoints, dimension)` (geom2_r.c 1100-1170): the points of minimum and maximum
/// coordinate in each dimension (a temporary set: min then max per dimension, as offsets + 1 of the points'
/// first coordinates in `coords`), and qh.MAXabs_coord, qh.MAXwidth, qh.MAXsumcoord, qh.MINlastcoord,
/// qh.MAXlastcoord, qh.NEARzero. `points` is the offset of the first point in `coords`; points are qh.hull_dim
/// coordinates apart (FORALLpoint_).
pub fn qh_maxmin(qh: &mut QhT, coords: &[RealT], points: usize, numpoints: usize, dimension: usize) -> crate::qset_r::SetT {
    use crate::geom_r::{fmax_, maximize_};
    use crate::libqhull_r::{REAL_EPSILON, REAL_MAX, REAL_MIN};
    qh.max_outside = 0.0;
    qh.MAXabs_coord = 0.0;
    qh.MAXwidth = -REAL_MAX;
    qh.MAXsumcoord = 0.0;
    qh.min_vertex = 0.0;
    qh.WAScoplanar = false;
    if qh.ZEROcentrum {
        qh.ZEROall_ok = true;
    }
    if !(REAL_MIN < REAL_EPSILON && REAL_MIN < REAL_MAX && REAL_MIN > -REAL_MAX && REAL_MAX > 0.0 && -REAL_MAX < 0.0) {
        panic!("qhull error: one or more floating point constants in user_r.h are inconsistent.");
    }
    let mut set = Some(crate::qset_r::qh_settemp(&mut qh.qhmem, 2 * dimension as i32));
    let stride = qh.hull_dim as usize;
    if qh.NEARzero.len() < dimension {
        qh.NEARzero.resize(dimension, 0.0);
    }
    for k in 0..dimension {
        let (mut minimum, mut maximum) = if Some(points) == qh.GOODpointp { (points + dimension, points + dimension) } else { (points, points) };
        // FORALLpoint_(qh, points, numpoints)
        let mut point = points;
        let end = points + stride * numpoints;
        while point < end {
            if Some(point) == qh.GOODpointp {
                point += stride;
                continue;
            }
            if coords[maximum + k] < coords[point + k] {
                maximum = point;
            } else if coords[minimum + k] > coords[point + k] {
                minimum = point;
            }
            point += stride;
        }
        if k == dimension - 1 {
            qh.MINlastcoord = coords[minimum + k];
            qh.MAXlastcoord = coords[maximum + k];
        }
        let mut maxcoord;
        if qh.SCALElast && k == dimension - 1 {
            maxcoord = qh.MAXabs_coord;
        } else {
            maxcoord = fmax_(coords[maximum + k], -coords[minimum + k]);
            if let Some(good) = qh.GOODpointp {
                let temp = fmax_(coords[good + k], -coords[good + k]);
                maximize_(&mut maxcoord, temp);
            }
            let temp = coords[maximum + k] - coords[minimum + k];
            maximize_(&mut qh.MAXwidth, temp);
        }
        maximize_(&mut qh.MAXabs_coord, maxcoord);
        qh.MAXsumcoord += maxcoord;
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut set, minimum + 1);
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut set, maximum + 1);
        // Golub & van Loan, 1983, Eq. 4.4-13
        qh.NEARzero[k] = 80.0 * qh.MAXsumcoord * REAL_EPSILON;
    }
    set.expect("set")
}

/// `qh_detmaxoutside(qh)` (geom2_r.c 181-190): qh.MAXoutside, the target for qh.max_outside.
pub fn qh_detmaxoutside(qh: &mut QhT) {
    use crate::geom_r::{fmax_, maximize_};
    let mut maxoutside = fmax_(qh.max_outside, qh.ONEmerge + qh.DISTround);
    maximize_(&mut maxoutside, qh.MINoutside);
    qh.MAXoutside = maxoutside;
}

/// `qh_RATIOnearinside` (user_r.h 847)
pub const QH_RATIONEARINSIDE: RealT = 5.0;
/// `qh_COPLANARratio` (user_r.h 684)
pub const QH_COPLANARRATIO: RealT = 3.0;
/// `qh_WIDEcoplanar` (user_r.h 947)
pub const QH_WIDECOPLANAR: RealT = 6.0;

/// `qh_detroundoff(qh)` (geom2_r.c 221-314): the round off errors and the merging thresholds from qh.MAXabs_coord,
/// qh.MAXsumcoord, qh.MAXwidth and the options, recorded in qh.qhull_options; then `qh_detmaxoutside`.
pub fn qh_detroundoff(qh: &mut QhT) {
    use crate::geom_r::{maximize_, minimize_};
    use crate::global_r::qh_option;
    use crate::libqhull_r::{REAL_EPSILON, REAL_MAX};
    let w = qh.MAXwidth;
    qh_option(qh, "_max-width", None, Some(w));
    if !qh.SETroundoff {
        qh.DISTround = qh_distround(qh, qh.hull_dim, qh.MAXabs_coord, qh.MAXsumcoord);
        let d = qh.DISTround;
        qh_option(qh, "Error-roundoff", None, Some(d));
    }
    qh.MINdenom = qh.MINdenom_1 * qh.MAXabs_coord;
    qh.MINdenom_1_2 = (qh.MINdenom_1 * qh.hull_dim as RealT).sqrt(); // if will be normalized
    qh.MINdenom_2 = qh.MINdenom_1_2 * qh.MAXabs_coord;
    // for inner product
    qh.ANGLEround = 1.01 * qh.hull_dim as RealT * REAL_EPSILON;
    if qh.RANDOMdist {
        qh.ANGLEround += qh.RANDOMfactor;
    }
    if qh.premerge_cos < REAL_MAX / 2.0 {
        qh.premerge_cos -= qh.ANGLEround;
        if qh.RANDOMdist {
            let v = qh.premerge_cos;
            qh_option(qh, "Angle-premerge-with-random", None, Some(v));
        }
    }
    if qh.postmerge_cos < REAL_MAX / 2.0 {
        qh.postmerge_cos -= qh.ANGLEround;
        if qh.RANDOMdist {
            let v = qh.postmerge_cos;
            qh_option(qh, "Angle-postmerge-with-random", None, Some(v));
        }
    }
    qh.premerge_centrum += 2.0 * qh.DISTround; // 2 for centrum and distplane()
    qh.postmerge_centrum += 2.0 * qh.DISTround;
    if qh.RANDOMdist && (qh.MERGEexact || qh.PREmerge) {
        let v = qh.premerge_centrum;
        qh_option(qh, "Centrum-premerge-with-random", None, Some(v));
    }
    if qh.RANDOMdist && qh.POSTmerge {
        let v = qh.postmerge_centrum;
        qh_option(qh, "Centrum-postmerge-with-random", None, Some(v));
    }
    {
        // compute ONEmerge, max vertex offset for merging simplicial facets
        let mut maxangle: RealT = 1.0;
        minimize_(&mut maxangle, qh.premerge_cos);
        minimize_(&mut maxangle, qh.postmerge_cos);
        // max diameter * sin theta + DISTround for vertex to its hyperplane
        qh.ONEmerge = ((qh.hull_dim as RealT).sqrt() * qh.MAXwidth).mul_add((-maxangle).mul_add(maxangle, 1.0).sqrt(), qh.DISTround);
        let maxrho = (qh.hull_dim as RealT).mul_add(qh.premerge_centrum, qh.DISTround);
        maximize_(&mut qh.ONEmerge, maxrho);
        let maxrho = (qh.hull_dim as RealT).mul_add(qh.postmerge_centrum, qh.DISTround);
        maximize_(&mut qh.ONEmerge, maxrho);
        if qh.MERGING {
            let v = qh.ONEmerge;
            qh_option(qh, "_one-merge", None, Some(v));
        }
    }
    qh.NEARinside = qh.ONEmerge * QH_RATIONEARINSIDE; // only used if qh->KEEPnearinside
    if qh.JOGGLEmax < REAL_MAX / 2.0 && (qh.KEEPcoplanar || qh.KEEPinside) {
        // adjust qh.NEARinside for joggle
        qh.KEEPnearinside = true;
        let mut maxdist = (qh.hull_dim as RealT).sqrt().mul_add(qh.JOGGLEmax, qh.DISTround);
        maxdist *= 2.0; // vertex and coplanar point can joggle in opposite directions
        maximize_(&mut qh.NEARinside, maxdist); // must agree with qh_nearcoplanar()
    }
    if qh.KEEPnearinside {
        let v = qh.NEARinside;
        qh_option(qh, "_near-inside", None, Some(v));
    }
    if qh.JOGGLEmax < qh.DISTround {
        panic!(
            "qhull option error: the joggle for 'QJn', {}, is below roundoff for distance computations, {}",
            crate::global_r::c_format_g(qh.JOGGLEmax, 0, 2),
            crate::global_r::c_format_g(qh.DISTround, 0, 2)
        );
    }
    if qh.MINvisible > REAL_MAX / 2.0 {
        if !qh.MERGING {
            qh.MINvisible = qh.DISTround;
        } else if qh.hull_dim <= 3 {
            qh.MINvisible = qh.premerge_centrum;
        } else {
            qh.MINvisible = QH_COPLANARRATIO * qh.premerge_centrum;
        }
        if qh.APPROXhull && qh.MINvisible > qh.MINoutside {
            qh.MINvisible = qh.MINoutside;
        }
        let v = qh.MINvisible;
        qh_option(qh, "Visible-distance", None, Some(v));
    }
    if qh.MAXcoplanar > REAL_MAX / 2.0 {
        qh.MAXcoplanar = qh.MINvisible;
        let v = qh.MAXcoplanar;
        qh_option(qh, "U-max-coplanar", None, Some(v));
    }
    if !qh.APPROXhull {
        // user may specify qh->MINoutside
        qh.MINoutside = 2.0 * qh.MINvisible;
        if qh.premerge_cos < REAL_MAX / 2.0 {
            maximize_(&mut qh.MINoutside, (1.0 - qh.premerge_cos) * qh.MAXabs_coord);
        }
        let v = qh.MINoutside;
        qh_option(qh, "Width-outside", None, Some(v));
    }
    qh.WIDEfacet = qh.MINoutside;
    maximize_(&mut qh.WIDEfacet, QH_WIDECOPLANAR * qh.MAXcoplanar);
    maximize_(&mut qh.WIDEfacet, QH_WIDECOPLANAR * qh.MINvisible);
    let v = qh.WIDEfacet;
    qh_option(qh, "_wide-facet", None, Some(v));
    if qh.MINvisible > qh.MINoutside + 3.0 * REAL_EPSILON && !qh.BESToutside && !qh.FORCEoutput {
        eprintln!(
            "qhull input warning: minimum visibility V{} is greater than \nminimum outside W{}.  Flipped facets are likely.",
            crate::global_r::c_format_g(qh.MINvisible, 0, 2),
            crate::global_r::c_format_g(qh.MINoutside, 0, 2)
        );
    }
    qh.max_vertex = qh.DISTround;
    qh.min_vertex = -qh.DISTround;
    // numeric constants reported in printsummary
    qh_detmaxoutside(qh);
}

/// `qh_RATIOmaxsimplex` (user_r.h): the ratio of a simplex's determinant to its target below which qh_maxsimplex
/// searches all points.
pub const QH_RATIOMAXSIMPLEX: RealT = 1.0e-3;

/// `qh_detsimplex(qh, apex, points, dim, nearzero)` (geom2_r.c 335-361): the determinant of the simplex of `apex` and
/// the first dim points of `points` (point handles: coordinate offset + 1), as rows `point - apex`.
pub fn qh_detsimplex(qh: &QhT, coords: &[RealT], apex: usize, points: &crate::qset_r::SetT, dim: usize, nearzero: &mut bool) -> Result<RealT, QhRestart> {
    // zinc_(Zdetsimplex); gm_matrix / gm_row are qh's scratch rows
    let mut m: Vec<Vec<RealT>> = Vec::with_capacity(dim);
    for p in points.elements() {
        if m.len() == dim {
            break;
        }
        let point = p - 1;
        m.push((0..dim).map(|k| coords[point + k] - coords[apex + k]).collect());
    }
    if m.len() < dim {
        panic!("qhull internal error (qh_detsimplex): #points {} < dimension {dim}", m.len());
    }
    let mut rows: Vec<&mut [RealT]> = m.iter_mut().map(|r| r.as_mut_slice()).collect();
    qh_determinant(qh, &mut rows, dim, nearzero)
}

/// `qh_maxsimplex(qh, dim, maxpoints, points, numpoints, simplex)` (geom2_r.c 1232-1349): extends *simplex (point
/// handles: coordinate offset + 1) to dim+1 points of maximum determinant, first among `maxpoints` (may be NULL), then, for a
/// missing, nearly-zero or falsely narrow simplex, among all points (`points` is the offset of the first of
/// `numpoints` points in `coords`, qh.hull_dim coordinates apart).
pub fn qh_maxsimplex(
    qh: &mut QhT,
    coords: &[RealT],
    dim: usize,
    maxpoints: Option<&crate::qset_r::SetT>,
    points: usize,
    numpoints: usize,
    simplex: &mut Option<crate::qset_r::SetT>,
) -> Result<(), QhRestart> {
    use crate::libqhull_r::{qh_joggle_restart, REAL_MAX};
    use crate::qset_r::{qh_setappend, qh_setin, qh_setsize, qh_setunique};
    let (mut minx, mut maxx): (usize, usize) = (0, 0); // NULL
    let mut maxnearzero = false;
    let mut maxdet: RealT;
    let mut prevdet: RealT;
    let (mut mincoord, mut maxcoord) = (REAL_MAX, -REAL_MAX);
    if qh.MAXwidth <= 0.0 {
        panic!("qhull internal error (qh_maxsimplex): qh.MAXwidth required for qh_maxsimplex.  Used to estimate determinate");
    }
    let stride = qh.hull_dim as usize;
    let mut sizinit = qh_setsize(simplex.as_ref());
    if sizinit >= 2 {
        maxdet = qh.MAXwidth.powf((sizinit - 1) as RealT); // pow(qh->MAXwidth, sizinit - 1)
    } else {
        if qh_setsize(maxpoints) >= 2 {
            for p in maxpoints.expect("maxpoints").elements() {
                let point = p - 1;
                if maxcoord < coords[point] {
                    maxcoord = coords[point];
                    maxx = p;
                }
                if mincoord > coords[point] {
                    mincoord = coords[point];
                    minx = p;
                }
            }
        } else {
            let mut point = points;
            while point < points + stride * numpoints {
                if Some(point) != qh.GOODpointp {
                    if maxcoord < coords[point] {
                        maxcoord = coords[point];
                        maxx = point + 1;
                    }
                    if mincoord > coords[point] {
                        mincoord = coords[point];
                        minx = point + 1;
                    }
                }
                point += stride;
            }
        }
        maxdet = maxcoord - mincoord;
        qh_setunique(&mut qh.qhmem, simplex, minx);
        if qh_setsize(simplex.as_ref()) < 2 {
            qh_setunique(&mut qh.qhmem, simplex, maxx);
        }
        sizinit = qh_setsize(simplex.as_ref());
        if sizinit < 2 {
            qh_joggle_restart(qh, "input has same x coordinate")?;
            if qh.zsetplane > qh.hull_dim + 1 {
                panic!(
                    "qhull precision error (qh_maxsimplex for voronoi_center): {} points with the same x coordinate {}",
                    qh_setsize(maxpoints) + numpoints as i32,
                    mincoord
                );
            } else {
                panic!(
                    "qhull input error: input is less than {}-dimensional since all points have the same x coordinate {}",
                    qh.hull_dim, mincoord
                );
            }
        }
    }
    for i in (sizinit as usize)..(dim + 1) {
        prevdet = maxdet;
        let mut maxpoint: usize = 0;
        maxdet = -1.0;
        for p in maxpoints.map(|m| m.elements()).unwrap_or_default() {
            if qh_setin(simplex.as_ref(), p) == 0 && p != maxpoint {
                let mut nearzero = false;
                let det = fabs_(qh_detsimplex(qh, coords, p - 1, simplex.as_ref().expect("simplex"), i, &mut nearzero)?);
                if det > maxdet {
                    maxdet = det;
                    maxpoint = p;
                    maxnearzero = nearzero;
                }
            }
        }
        let mut maybe_falsenarrow = false;
        let targetdet = prevdet * qh.MAXwidth;
        let mindet = 10.0 * QH_RATIOMAXSIMPLEX * targetdet;
        if maxdet > 0.0 {
            let ratio = maxdet / targetdet;
            if ratio < QH_RATIOMAXSIMPLEX {
                maybe_falsenarrow = true;
            }
        }
        if maxpoint == 0 || maxnearzero || maybe_falsenarrow {
            // zinc_(Zsearchpoints); trace0 messages
            let mut point = points;
            while point < points + stride * numpoints {
                let p = point + 1;
                if Some(point) != qh.GOODpointp && qh_setin(maxpoints, p) == 0 && qh_setin(simplex.as_ref(), p) == 0 {
                    let mut nearzero = false;
                    let det = fabs_(qh_detsimplex(qh, coords, point, simplex.as_ref().expect("simplex"), i, &mut nearzero)?);
                    if det > maxdet {
                        maxdet = det;
                        maxpoint = p;
                        maxnearzero = nearzero;
                        if !maxnearzero && !qh.ALLpoints && maxdet > mindet {
                            break;
                        }
                    }
                }
                point += stride;
            }
        }
        if maxpoint == 0 {
            panic!("qhull internal error (qh_maxsimplex): not enough points available");
        }
        qh_setappend(&mut qh.qhmem, simplex, maxpoint);
    }
    Ok(())
}

/// `qh_crossproduct(dim, vecA, vecB, vecC)` (geom2_r.c): the cross product of two 3-d vectors (only dim 3), the middle
/// coordinate's negation folded into its fused multiply-add as clang compiles `- det2_(...)`.
pub fn qh_crossproduct(dim: i32, vec_a: &[RealT; 3], vec_b: &[RealT; 3], vec_c: &mut [RealT; 3]) {
    if dim == 3 {
        vec_c[0] = det2_(vec_a[1], vec_a[2], vec_b[1], vec_b[2]);
        // - det2_(vecA[0], vecA[2], vecB[0], vecB[2]) = -(fma(a0, b2, -(a2 * b0))) -> fma(-a0, b2, a2 * b0)
        vec_c[1] = (-vec_a[0]).mul_add(vec_b[2], vec_a[2] * vec_b[0]);
        vec_c[2] = det2_(vec_a[0], vec_a[1], vec_b[0], vec_b[1]);
    }
}

/// `qh_orientoutside(qh, facet)` (geom2_r.c): flips facet's hyperplane when qh.interior_point is above it.
pub fn qh_orientoutside(qh: &mut QhT, facet: crate::libqhull_r::FacetId) -> bool {
    let interior = qh.interior_point.clone();
    let dist = crate::geom_r::qh_distplane(qh, &interior, 0, facet);
    if dist > 0.0 {
        let dim = qh.hull_dim as usize;
        let f = &mut qh.facets[facet];
        for k in (0..dim).rev() {
            f.normal[k] = -f.normal[k];
        }
        f.offset = -f.offset;
        return true;
    }
    false
}

/// `qh_pointdist(point1, point2, dim)` (geom2_r.c): the distance between two points, squared for a negative dim (the
/// squares summed unfused: `dist += diff * diff` is fused).
pub fn qh_pointdist(point1: &[RealT], point2: &[RealT], dim: i32) -> RealT {
    let mut dist: RealT = 0.0;
    for k in 0..dim.unsigned_abs() as usize {
        let diff = point1[k] - point2[k];
        dist = diff.mul_add(diff, dist);
    }
    if dim > 0 {
        return dist.sqrt();
    }
    dist
}

/// `qh_vertex_bestdist2(qh, vertices, vertexp, vertexp2)` (geom2_r.c 2174-2194): the smallest distance between two
/// of the vertices, and the two vertices.
pub fn qh_vertex_bestdist2(qh: &QhT, coords: &[RealT], vertices: &crate::qset_r::SetT) -> (RealT, crate::libqhull_r::VertexId, crate::libqhull_r::VertexId) {
    let mut bestdist = crate::libqhull_r::REAL_MAX;
    let (mut bestvertex, mut bestvertex2) = (0, 0);
    let n = crate::qset_r::qh_setsize(Some(vertices)) as usize;
    let dim = qh.hull_dim as usize;
    for vertex_i in 0..n {
        let vertex = vertices.e[vertex_i];
        for k in (vertex_i + 1)..n {
            let vertex_a = vertices.e[k];
            let (p, q) = (qh.vertices[vertex].point.expect("point"), qh.vertices[vertex_a].point.expect("point"));
            let dist = qh_pointdist(&coords[p..p + dim], &coords[q..q + dim], -(dim as i32));
            if dist < bestdist {
                bestdist = dist;
                bestvertex = vertex;
                bestvertex2 = vertex_a;
            }
        }
    }
    (bestdist.sqrt(), bestvertex, bestvertex2)
}

/// `qh_vertex_bestdist(qh, vertices)` (geom2_r.c 2168-2172).
pub fn qh_vertex_bestdist(qh: &QhT, coords: &[RealT], vertices: &crate::qset_r::SetT) -> RealT {
    qh_vertex_bestdist2(qh, coords, vertices).0
}

/// `qh_MAXoutside` (user_r.h 589): 1, f.maxoutside is kept.
pub const QH_MAXOUTSIDE: bool = true;
/// `qh_WIDEmaxoutside` (user_r.h 983): precision error if qh.max_outside grows more than this ratio in post-processing.
pub const QH_WIDEMAXOUTSIDE: RealT = 100.0;
/// `qh_WIDEmaxoutside2` (user_r.h 993): `10*qh_WIDEmaxoutside`.
pub const QH_WIDEMAXOUTSIDE2: RealT = 10.0 * QH_WIDEMAXOUTSIDE;

/// `qh_maxouter(qh)` (geom2_r.c 1193-1200): the maximum distance from a facet to its outer plane,
/// `fmax_(qh.max_outside, qh.DISTround) + qh.DISTround`.
pub fn qh_maxouter(qh: &QhT) -> RealT {
    let mut dist = crate::geom_r::fmax_(qh.max_outside, qh.DISTround);
    dist += qh.DISTround;
    dist
}

/// `qh_outerinner(qh, facet, outerplane, innerplane)` (geom2_r.c 1440-1472): the offsets of a facet's outer and inner
/// planes (facet 0: the hull's), with joggle added.
pub fn qh_outerinner(qh: &mut QhT, coords: &[RealT], facet: crate::libqhull_r::FacetId, outerplane: Option<&mut RealT>, innerplane: Option<&mut RealT>) {
    if let Some(outerplane) = outerplane {
        if !QH_MAXOUTSIDE || facet == 0 || !qh.maxoutdone {
            *outerplane = qh_maxouter(qh); // includes qh.DISTround
        } else {
            *outerplane = qh.facets[facet].maxoutside + qh.DISTround;
        }
        if qh.JOGGLEmax < crate::libqhull_r::REAL_MAX / 2.0 {
            *outerplane = qh.JOGGLEmax.mul_add((qh.hull_dim as RealT).sqrt(), *outerplane); // contracted +=
        }
    }
    if let Some(innerplane) = innerplane {
        if facet != 0 {
            let mut mindist = crate::libqhull_r::REAL_MAX;
            for vertex in qh.facets[facet].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                let point = qh.vertices[vertex].point.expect("vertex point");
                let dist = crate::geom_r::qh_distplane(qh, coords, point, facet);
                crate::geom_r::minimize_(&mut mindist, dist);
            }
            *innerplane = mindist - qh.DISTround;
        } else {
            *innerplane = qh.min_vertex - qh.DISTround;
        }
        if qh.JOGGLEmax < crate::libqhull_r::REAL_MAX / 2.0 {
            *innerplane = (-qh.JOGGLEmax).mul_add((qh.hull_dim as RealT).sqrt(), *innerplane); // contracted -=
        }
    }
}

/// `qh_findgooddist(qh, point, facetA, distp, facetlist)` (geom2_r.c 667-713): the good facet furthest above point,
/// searching from facetA through neighbors above point (moved to the end of qh.facet_list, from *facetlist); 0 if none.
pub fn qh_findgooddist(qh: &mut QhT, coords: &[RealT], point: usize, facet_a: crate::libqhull_r::FacetId, distp: &mut RealT, facetlist: &mut crate::libqhull_r::FacetId) -> crate::libqhull_r::FacetId {
    let mut bestdist = -crate::libqhull_r::REAL_MAX;
    let mut bestfacet = 0;
    let mut goodseen = false;
    if qh.facets[facet_a].good {
        bestdist = crate::geom_r::qh_distplane(qh, coords, point, facet_a);
        bestfacet = facet_a;
        goodseen = true;
    }
    crate::poly_r::qh_removefacet(qh, facet_a);
    crate::poly_r::qh_appendfacet(qh, facet_a);
    *facetlist = facet_a;
    qh.visit_id += 1;
    qh.facets[facet_a].visitid = qh.visit_id;
    let mut facet = *facetlist;
    while facet != 0 && qh.facets[facet].next != 0 {
        for neighbor in qh.facets[facet].neighbors.as_ref().map(|s| s.elements()).unwrap_or_default() {
            if qh.facets[neighbor].visitid == qh.visit_id {
                continue;
            }
            qh.facets[neighbor].visitid = qh.visit_id;
            if goodseen && !qh.facets[neighbor].good {
                continue;
            }
            let dist = crate::geom_r::qh_distplane(qh, coords, point, neighbor);
            if dist > 0.0 {
                crate::poly_r::qh_removefacet(qh, neighbor);
                crate::poly_r::qh_appendfacet(qh, neighbor);
                if qh.facets[neighbor].good {
                    goodseen = true;
                    if dist > bestdist {
                        bestdist = dist;
                        bestfacet = neighbor;
                    }
                }
            }
        }
        facet = qh.facets[facet].next;
    }
    if bestfacet != 0 {
        *distp = bestdist;
        return bestfacet;
    }
    0
}

/// `qh_furthestvertex(qh, facetA, facetB, maxdist, mindist)` (geom2_r.c 764-798): the vertex of facetA not in facetB
/// furthest above facetB (0 if none, distances 0.0), with the max and min distances; bumps qh.vertex_visit.
pub fn qh_furthestvertex(qh: &mut QhT, coords: &[RealT], facet_a: crate::libqhull_r::FacetId, facet_b: crate::libqhull_r::FacetId, maxdistp: &mut RealT, mindistp: &mut RealT) -> crate::libqhull_r::VertexId {
    let mut maxvertex = 0;
    let (mut maxdist, mut mindist) = (-crate::libqhull_r::REAL_MAX, crate::libqhull_r::REAL_MAX);
    qh.vertex_visit += 1;
    for vertex in qh.facets[facet_b].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
        qh.vertices[vertex].visitid = qh.vertex_visit;
    }
    for vertex in qh.facets[facet_a].vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
        if qh.vertices[vertex].visitid != qh.vertex_visit {
            qh.vertices[vertex].visitid = qh.vertex_visit;
            let point = qh.vertices[vertex].point.expect("vertex point");
            let dist = crate::geom_r::qh_distplane(qh, coords, point, facet_b);
            if maxvertex == 0 {
                maxdist = dist;
                mindist = dist;
                maxvertex = vertex;
            } else if dist > maxdist {
                maxdist = dist;
                maxvertex = vertex;
            } else if dist < mindist {
                mindist = dist;
            }
        }
    }
    if maxvertex == 0 {
        maxdist = 0.0;
        mindist = 0.0;
    }
    *maxdistp = maxdist;
    *mindistp = mindist;
    maxvertex
}
