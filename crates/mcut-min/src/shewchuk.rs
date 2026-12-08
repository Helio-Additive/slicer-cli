//! mcut's source/shewchuk.c (Jonathan Richard Shewchuk's "Routines for Arbitrary Precision
//! Floating-point Arithmetic and Fast Robust Geometric Predicates", with mcut's edits: the error
//! bounds and the splitter are constants, lines 420-433, in place of `exactinit()`): the adaptive
//! `orient2d` and `orient3d` mcut's math.cpp calls, with the expansion arithmetic they stand on.
//!
//! The library is C compiled by clang at -O3 with `-ffp-contract=on`: inside one expression a
//! product added to or subtracted from something is fused (the left product of `a*b + c*d`, see
//! the brief's floating-point notes); the error-free transformations (`Two_Product` & co.) multiply
//! halves whose products are exact, so fusing them changes nothing, and they are written plainly.

/// shewchuk.c:420, `resulterrbound`
pub const RESULTERRBOUND: f64 = 3.3306690738754706e-16;
/// shewchuk.c:421, `ccwerrboundA`
pub const CCWERRBOUND_A: f64 = 3.3306690738754716e-16;
/// shewchuk.c:422, `ccwerrboundB`
pub const CCWERRBOUND_B: f64 = 2.2204460492503146e-16;
/// shewchuk.c:423, `ccwerrboundC`
pub const CCWERRBOUND_C: f64 = 1.1093356479670487e-31;
/// shewchuk.c:424, `o3derrboundA`
pub const O3DERRBOUND_A: f64 = 7.7715611723761027e-16;
/// shewchuk.c:425, `o3derrboundB`
pub const O3DERRBOUND_B: f64 = 3.3306690738754731e-16;
/// shewchuk.c:426, `o3derrboundC`
pub const O3DERRBOUND_C: f64 = 3.2047474274603644e-31;
/// shewchuk.c:433, `splitter`
pub const SPLITTER: f64 = 1.34217729e+08;

/// shewchuk.c `Absolute(a)`
fn absolute(a: f64) -> f64 {
    if a >= 0.0 {
        a
    } else {
        -a
    }
}

/// shewchuk.c `Fast_Two_Sum(a, b, x, y)`
fn fast_two_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let bvirt = x - a;
    let y = b - bvirt;
    (x, y)
}

/// shewchuk.c `Two_Sum(a, b, x, y)`
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let bvirt = x - a;
    let avirt = x - bvirt;
    let bround = b - bvirt;
    let around = a - avirt;
    (x, around + bround)
}

/// shewchuk.c `Two_Diff_Tail(a, b, x, y)`
pub fn two_diff_tail(a: f64, b: f64, x: f64) -> f64 {
    let bvirt = a - x;
    let avirt = x + bvirt;
    let bround = bvirt - b;
    let around = a - avirt;
    around + bround
}

/// shewchuk.c `Two_Diff(a, b, x, y)`
fn two_diff(a: f64, b: f64) -> (f64, f64) {
    let x = a - b;
    (x, two_diff_tail(a, b, x))
}

/// shewchuk.c `Split(a, ahi, alo)`
fn split(a: f64) -> (f64, f64) {
    let c = SPLITTER * a;
    let abig = c - a;
    let ahi = c - abig;
    let alo = a - ahi;
    (ahi, alo)
}

/// shewchuk.c `Two_Product_Tail(a, b, x, y)`
fn two_product_tail(a: f64, b: f64, x: f64) -> f64 {
    let (ahi, alo) = split(a);
    let (bhi, blo) = split(b);
    let err1 = x - (ahi * bhi);
    let err2 = err1 - (alo * bhi);
    let err3 = err2 - (ahi * blo);
    (alo * blo) - err3
}

/// shewchuk.c `Two_Product(a, b, x, y)`
fn two_product(a: f64, b: f64) -> (f64, f64) {
    let x = a * b;
    (x, two_product_tail(a, b, x))
}

/// shewchuk.c `Two_Product_Presplit(a, b, bhi, blo, x, y)`
fn two_product_presplit(a: f64, b: f64, bhi: f64, blo: f64) -> (f64, f64) {
    let x = a * b;
    let (ahi, alo) = split(a);
    let err1 = x - (ahi * bhi);
    let err2 = err1 - (alo * bhi);
    let err3 = err2 - (ahi * blo);
    (x, (alo * blo) - err3)
}

/// shewchuk.c `Two_One_Diff(a1, a0, b, x2, x1, x0)`
fn two_one_diff(a1: f64, a0: f64, b: f64) -> (f64, f64, f64) {
    let (i, x0) = two_diff(a0, b);
    let (x2, x1) = two_sum(a1, i);
    (x2, x1, x0)
}

/// shewchuk.c `Two_Two_Diff(a1, a0, b1, b0, x3, x2, x1, x0)`
fn two_two_diff(a1: f64, a0: f64, b1: f64, b0: f64) -> (f64, f64, f64, f64) {
    let (j, z0, x0) = two_one_diff(a1, a0, b0);
    let (x3, x2, x1) = two_one_diff(j, z0, b1);
    (x3, x2, x1, x0)
}

/// shewchuk.c `Two_One_Product(a1, a0, b, x3, x2, x1, x0)`
fn two_one_product(a1: f64, a0: f64, b: f64) -> (f64, f64, f64, f64) {
    let (bhi, blo) = split(b);
    let (i, x0) = two_product_presplit(a0, b, bhi, blo);
    let (j, z0) = two_product_presplit(a1, b, bhi, blo);
    let (k, x1) = two_sum(i, z0);
    let (x3, x2) = fast_two_sum(j, k);
    (x3, x2, x1, x0)
}

/// shewchuk.c:1096-1162, `fast_expansion_sum_zeroelim(elen, e, flen, f, h)`: `h` = `e` + `f`,
/// zero components dropped; returns the length of `h`. (The C reads one element past the end of
/// `e` or `f` when it exhausts one; that value is never used.)
pub fn fast_expansion_sum_zeroelim(e: &[f64], f: &[f64], h: &mut [f64]) -> usize {
    let (elen, flen) = (e.len(), f.len());
    let at = |v: &[f64], i: usize| if i < v.len() { v[i] } else { 0.0 };
    let mut enow = e[0];
    let mut fnow = f[0];
    let mut eindex = 0usize;
    let mut findex = 0usize;
    let mut q;
    if (fnow > enow) == (fnow > -enow) {
        q = enow;
        eindex += 1;
        enow = at(e, eindex);
    } else {
        q = fnow;
        findex += 1;
        fnow = at(f, findex);
    }
    let mut hindex = 0usize;
    if eindex < elen && findex < flen {
        let (qnew, hh);
        if (fnow > enow) == (fnow > -enow) {
            (qnew, hh) = fast_two_sum(enow, q);
            eindex += 1;
            enow = at(e, eindex);
        } else {
            (qnew, hh) = fast_two_sum(fnow, q);
            findex += 1;
            fnow = at(f, findex);
        }
        q = qnew;
        if hh != 0.0 {
            h[hindex] = hh;
            hindex += 1;
        }
        while eindex < elen && findex < flen {
            let (qnew, hh);
            if (fnow > enow) == (fnow > -enow) {
                (qnew, hh) = two_sum(q, enow);
                eindex += 1;
                enow = at(e, eindex);
            } else {
                (qnew, hh) = two_sum(q, fnow);
                findex += 1;
                fnow = at(f, findex);
            }
            q = qnew;
            if hh != 0.0 {
                h[hindex] = hh;
                hindex += 1;
            }
        }
    }
    while eindex < elen {
        let (qnew, hh) = two_sum(q, enow);
        eindex += 1;
        enow = at(e, eindex);
        q = qnew;
        if hh != 0.0 {
            h[hindex] = hh;
            hindex += 1;
        }
    }
    while findex < flen {
        let (qnew, hh) = two_sum(q, fnow);
        findex += 1;
        fnow = at(f, findex);
        q = qnew;
        if hh != 0.0 {
            h[hindex] = hh;
            hindex += 1;
        }
    }
    if q != 0.0 || hindex == 0 {
        h[hindex] = q;
        hindex += 1;
    }
    hindex
}

/// shewchuk.c:1368-1415, `scale_expansion_zeroelim(elen, e, b, h)`: `h` = `b` * `e`, zero
/// components dropped; returns the length of `h`
pub fn scale_expansion_zeroelim(e: &[f64], b: f64, h: &mut [f64]) -> usize {
    let (bhi, blo) = split(b);
    let (mut q, hh) = two_product_presplit(e[0], b, bhi, blo);
    let mut hindex = 0usize;
    if hh != 0.0 {
        h[hindex] = hh;
        hindex += 1;
    }
    for &enow in &e[1..] {
        let (product1, product0) = two_product_presplit(enow, b, bhi, blo);
        let (sum, hh) = two_sum(q, product0);
        if hh != 0.0 {
            h[hindex] = hh;
            hindex += 1;
        }
        let (qn, hh) = fast_two_sum(product1, sum);
        q = qn;
        if hh != 0.0 {
            h[hindex] = hh;
            hindex += 1;
        }
    }
    if q != 0.0 || hindex == 0 {
        h[hindex] = q;
        hindex += 1;
    }
    hindex
}

/// shewchuk.c:1468-1479, `estimate(elen, e)`
pub fn estimate(e: &[f64]) -> f64 {
    let mut q = e[0];
    for &x in &e[1..] {
        q += x;
    }
    q
}

/// shewchuk.c:1611-1693, `orient2dadapt(pa, pb, pc, detsum)`
pub fn orient2dadapt(pa: &[f64; 2], pb: &[f64; 2], pc: &[f64; 2], detsum: f64) -> f64 {
    let acx = pa[0] - pc[0];
    let bcx = pb[0] - pc[0];
    let acy = pa[1] - pc[1];
    let bcy = pb[1] - pc[1];

    let (detleft, detlefttail) = two_product(acx, bcy);
    let (detright, detrighttail) = two_product(acy, bcx);

    let (b3, b2, b1, b0) = two_two_diff(detleft, detlefttail, detright, detrighttail);
    let b = [b0, b1, b2, b3];

    let mut det = estimate(&b);
    let mut errbound = CCWERRBOUND_B * detsum;
    if det >= errbound || -det >= errbound {
        return det;
    }

    let acxtail = two_diff_tail(pa[0], pc[0], acx);
    let bcxtail = two_diff_tail(pb[0], pc[0], bcx);
    let acytail = two_diff_tail(pa[1], pc[1], acy);
    let bcytail = two_diff_tail(pb[1], pc[1], bcy);

    if acxtail == 0.0 && acytail == 0.0 && bcxtail == 0.0 && bcytail == 0.0 {
        return det;
    }

    // ccwerrboundC * detsum + resulterrbound * Absolute(det), the left product fused
    errbound = CCWERRBOUND_C.mul_add(detsum, RESULTERRBOUND * absolute(det));
    // det += (acx * bcytail + bcy * acxtail) - (acy * bcxtail + bcx * acytail)
    det += acx.mul_add(bcytail, bcy * acxtail) - acy.mul_add(bcxtail, bcx * acytail);
    if det >= errbound || -det >= errbound {
        return det;
    }

    let mut c1 = [0.0f64; 8];
    let mut c2 = [0.0f64; 12];
    let mut d = [0.0f64; 16];

    let (s1, s0) = two_product(acxtail, bcy);
    let (t1, t0) = two_product(acytail, bcx);
    let (u3, u2, u1, u0) = two_two_diff(s1, s0, t1, t0);
    let u = [u0, u1, u2, u3];
    let c1length = fast_expansion_sum_zeroelim(&b, &u, &mut c1);

    let (s1, s0) = two_product(acx, bcytail);
    let (t1, t0) = two_product(acy, bcxtail);
    let (u3, u2, u1, u0) = two_two_diff(s1, s0, t1, t0);
    let u = [u0, u1, u2, u3];
    let c2length = fast_expansion_sum_zeroelim(&c1[..c1length], &u, &mut c2);

    let (s1, s0) = two_product(acxtail, bcytail);
    let (t1, t0) = two_product(acytail, bcxtail);
    let (u3, u2, u1, u0) = two_two_diff(s1, s0, t1, t0);
    let u = [u0, u1, u2, u3];
    let dlength = fast_expansion_sum_zeroelim(&c2[..c2length], &u, &mut d);

    d[dlength - 1]
}

/// shewchuk.c:1695-1730, `orient2d(pa, pb, pc)`: positive if pa, pb, pc are in counterclockwise
/// order, negative if clockwise, zero if collinear; an approximation of twice the signed area
/// whose sign is exact
pub fn orient2d(pa: &[f64; 2], pb: &[f64; 2], pc: &[f64; 2]) -> f64 {
    let detleft = (pa[0] - pc[0]) * (pb[1] - pc[1]);
    let detright = (pa[1] - pc[1]) * (pb[0] - pc[0]);
    let det = detleft - detright;
    let detsum;

    if detleft > 0.0 {
        if detright <= 0.0 {
            return det;
        } else {
            detsum = detleft + detright;
        }
    } else if detleft < 0.0 {
        if detright >= 0.0 {
            return det;
        } else {
            detsum = -detleft - detright;
        }
    } else {
        return det;
    }

    let errbound = CCWERRBOUND_A * detsum;
    if det >= errbound || -det >= errbound {
        return det;
    }

    orient2dadapt(pa, pb, pc, detsum)
}

/// One step of orient3dadapt's accumulation: `finlength = fast_expansion_sum_zeroelim(finlength,
/// finnow, len, src, finother); finswap = finnow; finnow = finother; finother = finswap;`
fn fin_add(fin: &mut [Vec<f64>; 2], now: &mut usize, finlength: &mut usize, src: &[f64]) {
    let (a, b) = fin.split_at_mut(1);
    let (finnow, finother) = if *now == 0 { (&a[0], &mut b[0]) } else { (&b[0], &mut a[0]) };
    *finlength = fast_expansion_sum_zeroelim(&finnow[..*finlength], src, finother);
    *now = 1 - *now;
}

/// shewchuk.c:1962-2365, `orient3dadapt(pa, pb, pc, pd, permanent)`
pub fn orient3dadapt(pa: &[f64; 3], pb: &[f64; 3], pc: &[f64; 3], pd: &[f64; 3], permanent: f64) -> f64 {
    let adx = pa[0] - pd[0];
    let bdx = pb[0] - pd[0];
    let cdx = pc[0] - pd[0];
    let ady = pa[1] - pd[1];
    let bdy = pb[1] - pd[1];
    let cdy = pc[1] - pd[1];
    let adz = pa[2] - pd[2];
    let bdz = pb[2] - pd[2];
    let cdz = pc[2] - pd[2];

    let mut adet = [0.0f64; 8];
    let mut bdet = [0.0f64; 8];
    let mut cdet = [0.0f64; 8];
    let mut abdet = [0.0f64; 16];
    let mut fin: [Vec<f64>; 2] = [vec![0.0; 192], vec![0.0; 192]];

    let (bdxcdy1, bdxcdy0) = two_product(bdx, cdy);
    let (cdxbdy1, cdxbdy0) = two_product(cdx, bdy);
    let (bc3, bc2, bc1, bc0) = two_two_diff(bdxcdy1, bdxcdy0, cdxbdy1, cdxbdy0);
    let bc = [bc0, bc1, bc2, bc3];
    let alen = scale_expansion_zeroelim(&bc, adz, &mut adet);

    let (cdxady1, cdxady0) = two_product(cdx, ady);
    let (adxcdy1, adxcdy0) = two_product(adx, cdy);
    let (ca3, ca2, ca1, ca0) = two_two_diff(cdxady1, cdxady0, adxcdy1, adxcdy0);
    let ca = [ca0, ca1, ca2, ca3];
    let blen = scale_expansion_zeroelim(&ca, bdz, &mut bdet);

    let (adxbdy1, adxbdy0) = two_product(adx, bdy);
    let (bdxady1, bdxady0) = two_product(bdx, ady);
    let (ab3, ab2, ab1, ab0) = two_two_diff(adxbdy1, adxbdy0, bdxady1, bdxady0);
    let ab = [ab0, ab1, ab2, ab3];
    let clen = scale_expansion_zeroelim(&ab, cdz, &mut cdet);

    let ablen = fast_expansion_sum_zeroelim(&adet[..alen], &bdet[..blen], &mut abdet);
    let mut finlength = fast_expansion_sum_zeroelim(&abdet[..ablen], &cdet[..clen], &mut fin[0]);
    let mut now = 0usize;

    let mut det = estimate(&fin[0][..finlength]);
    let mut errbound = O3DERRBOUND_B * permanent;
    if det >= errbound || -det >= errbound {
        return det;
    }

    let adxtail = two_diff_tail(pa[0], pd[0], adx);
    let bdxtail = two_diff_tail(pb[0], pd[0], bdx);
    let cdxtail = two_diff_tail(pc[0], pd[0], cdx);
    let adytail = two_diff_tail(pa[1], pd[1], ady);
    let bdytail = two_diff_tail(pb[1], pd[1], bdy);
    let cdytail = two_diff_tail(pc[1], pd[1], cdy);
    let adztail = two_diff_tail(pa[2], pd[2], adz);
    let bdztail = two_diff_tail(pb[2], pd[2], bdz);
    let cdztail = two_diff_tail(pc[2], pd[2], cdz);

    if adxtail == 0.0 && bdxtail == 0.0 && cdxtail == 0.0 && adytail == 0.0 && bdytail == 0.0 && cdytail == 0.0 && adztail == 0.0 && bdztail == 0.0 && cdztail == 0.0 {
        return det;
    }

    // o3derrboundC * permanent + resulterrbound * Absolute(det), the left product fused
    errbound = O3DERRBOUND_C.mul_add(permanent, RESULTERRBOUND * absolute(det));
    // each `x * (..) + xtail * (a*b - c*d)` with its left product fused, the inner sums likewise
    let ta = adz.mul_add(bdx.mul_add(cdytail, cdy * bdxtail) - bdy.mul_add(cdxtail, cdx * bdytail), adztail * bdx.mul_add(cdy, -(bdy * cdx)));
    let tb = bdz.mul_add(cdx.mul_add(adytail, ady * cdxtail) - cdy.mul_add(adxtail, adx * cdytail), bdztail * cdx.mul_add(ady, -(cdy * adx)));
    let tc = cdz.mul_add(adx.mul_add(bdytail, bdy * adxtail) - ady.mul_add(bdxtail, bdx * adytail), cdztail * adx.mul_add(bdy, -(ady * bdx)));
    det += (ta + tb) + tc;
    if det >= errbound || -det >= errbound {
        return det;
    }

    let (mut at_b, mut at_c) = ([0.0f64; 4], [0.0f64; 4]);
    let (at_blen, at_clen): (usize, usize);
    if adxtail == 0.0 {
        if adytail == 0.0 {
            at_b[0] = 0.0;
            at_blen = 1;
            at_c[0] = 0.0;
            at_clen = 1;
        } else {
            let negate = -adytail;
            let (l, s) = two_product(negate, bdx);
            at_b[0] = s;
            at_b[1] = l;
            at_blen = 2;
            let (l, s) = two_product(adytail, cdx);
            at_c[0] = s;
            at_c[1] = l;
            at_clen = 2;
        }
    } else if adytail == 0.0 {
        let (l, s) = two_product(adxtail, bdy);
        at_b[0] = s;
        at_b[1] = l;
        at_blen = 2;
        let negate = -adxtail;
        let (l, s) = two_product(negate, cdy);
        at_c[0] = s;
        at_c[1] = l;
        at_clen = 2;
    } else {
        let (x1, x0) = two_product(adxtail, bdy);
        let (y1, y0) = two_product(adytail, bdx);
        let (l, z2, z1, z0) = two_two_diff(x1, x0, y1, y0);
        at_b = [z0, z1, z2, l];
        at_blen = 4;
        let (x1, x0) = two_product(adytail, cdx);
        let (y1, y0) = two_product(adxtail, cdy);
        let (l, z2, z1, z0) = two_two_diff(x1, x0, y1, y0);
        at_c = [z0, z1, z2, l];
        at_clen = 4;
    }

    let (mut bt_c, mut bt_a) = ([0.0f64; 4], [0.0f64; 4]);
    let (bt_clen, bt_alen): (usize, usize);
    if bdxtail == 0.0 {
        if bdytail == 0.0 {
            bt_c[0] = 0.0;
            bt_clen = 1;
            bt_a[0] = 0.0;
            bt_alen = 1;
        } else {
            let negate = -bdytail;
            let (l, s) = two_product(negate, cdx);
            bt_c[0] = s;
            bt_c[1] = l;
            bt_clen = 2;
            let (l, s) = two_product(bdytail, adx);
            bt_a[0] = s;
            bt_a[1] = l;
            bt_alen = 2;
        }
    } else if bdytail == 0.0 {
        let (l, s) = two_product(bdxtail, cdy);
        bt_c[0] = s;
        bt_c[1] = l;
        bt_clen = 2;
        let negate = -bdxtail;
        let (l, s) = two_product(negate, ady);
        bt_a[0] = s;
        bt_a[1] = l;
        bt_alen = 2;
    } else {
        let (x1, x0) = two_product(bdxtail, cdy);
        let (y1, y0) = two_product(bdytail, cdx);
        let (l, z2, z1, z0) = two_two_diff(x1, x0, y1, y0);
        bt_c = [z0, z1, z2, l];
        bt_clen = 4;
        let (x1, x0) = two_product(bdytail, adx);
        let (y1, y0) = two_product(bdxtail, ady);
        let (l, z2, z1, z0) = two_two_diff(x1, x0, y1, y0);
        bt_a = [z0, z1, z2, l];
        bt_alen = 4;
    }

    let (mut ct_a, mut ct_b) = ([0.0f64; 4], [0.0f64; 4]);
    let (ct_alen, ct_blen): (usize, usize);
    if cdxtail == 0.0 {
        if cdytail == 0.0 {
            ct_a[0] = 0.0;
            ct_alen = 1;
            ct_b[0] = 0.0;
            ct_blen = 1;
        } else {
            let negate = -cdytail;
            let (l, s) = two_product(negate, adx);
            ct_a[0] = s;
            ct_a[1] = l;
            ct_alen = 2;
            let (l, s) = two_product(cdytail, bdx);
            ct_b[0] = s;
            ct_b[1] = l;
            ct_blen = 2;
        }
    } else if cdytail == 0.0 {
        let (l, s) = two_product(cdxtail, ady);
        ct_a[0] = s;
        ct_a[1] = l;
        ct_alen = 2;
        let negate = -cdxtail;
        let (l, s) = two_product(negate, bdy);
        ct_b[0] = s;
        ct_b[1] = l;
        ct_blen = 2;
    } else {
        let (x1, x0) = two_product(cdxtail, ady);
        let (y1, y0) = two_product(cdytail, adx);
        let (l, z2, z1, z0) = two_two_diff(x1, x0, y1, y0);
        ct_a = [z0, z1, z2, l];
        ct_alen = 4;
        let (x1, x0) = two_product(cdytail, bdx);
        let (y1, y0) = two_product(cdxtail, bdy);
        let (l, z2, z1, z0) = two_two_diff(x1, x0, y1, y0);
        ct_b = [z0, z1, z2, l];
        ct_blen = 4;
    }

    let mut bct = [0.0f64; 8];
    let mut cat = [0.0f64; 8];
    let mut abt = [0.0f64; 8];
    let mut w = [0.0f64; 16];
    let mut v = [0.0f64; 12];

    let bctlen = fast_expansion_sum_zeroelim(&bt_c[..bt_clen], &ct_b[..ct_blen], &mut bct);
    let wlength = scale_expansion_zeroelim(&bct[..bctlen], adz, &mut w);
    fin_add(&mut fin, &mut now, &mut finlength, &w[..wlength]);

    let catlen = fast_expansion_sum_zeroelim(&ct_a[..ct_alen], &at_c[..at_clen], &mut cat);
    let wlength = scale_expansion_zeroelim(&cat[..catlen], bdz, &mut w);
    fin_add(&mut fin, &mut now, &mut finlength, &w[..wlength]);

    let abtlen = fast_expansion_sum_zeroelim(&at_b[..at_blen], &bt_a[..bt_alen], &mut abt);
    let wlength = scale_expansion_zeroelim(&abt[..abtlen], cdz, &mut w);
    fin_add(&mut fin, &mut now, &mut finlength, &w[..wlength]);

    if adztail != 0.0 {
        let vlength = scale_expansion_zeroelim(&bc, adztail, &mut v);
        fin_add(&mut fin, &mut now, &mut finlength, &v[..vlength]);
    }
    if bdztail != 0.0 {
        let vlength = scale_expansion_zeroelim(&ca, bdztail, &mut v);
        fin_add(&mut fin, &mut now, &mut finlength, &v[..vlength]);
    }
    if cdztail != 0.0 {
        let vlength = scale_expansion_zeroelim(&ab, cdztail, &mut v);
        fin_add(&mut fin, &mut now, &mut finlength, &v[..vlength]);
    }

    // the eight products of two tails times a third coordinate (shewchuk.c 2265-2340)
    let tail_products = |xt: f64, yt: f64, negate_first: bool, z: f64, ztail: f64, fin: &mut [Vec<f64>; 2], now: &mut usize, finlength: &mut usize| {
        let a = if negate_first { -xt } else { xt };
        let (p1, p0) = two_product(a, yt);
        let (u3, u2, u1, u0) = two_one_product(p1, p0, z);
        fin_add(fin, now, finlength, &[u0, u1, u2, u3]);
        if ztail != 0.0 {
            let (u3, u2, u1, u0) = two_one_product(p1, p0, ztail);
            fin_add(fin, now, finlength, &[u0, u1, u2, u3]);
        }
    };
    if adxtail != 0.0 {
        if bdytail != 0.0 {
            tail_products(adxtail, bdytail, false, cdz, cdztail, &mut fin, &mut now, &mut finlength);
        }
        if cdytail != 0.0 {
            tail_products(adxtail, cdytail, true, bdz, bdztail, &mut fin, &mut now, &mut finlength);
        }
    }
    if bdxtail != 0.0 {
        if cdytail != 0.0 {
            tail_products(bdxtail, cdytail, false, adz, adztail, &mut fin, &mut now, &mut finlength);
        }
        if adytail != 0.0 {
            tail_products(bdxtail, adytail, true, cdz, cdztail, &mut fin, &mut now, &mut finlength);
        }
    }
    if cdxtail != 0.0 {
        if adytail != 0.0 {
            tail_products(cdxtail, adytail, false, bdz, bdztail, &mut fin, &mut now, &mut finlength);
        }
        if bdytail != 0.0 {
            tail_products(cdxtail, bdytail, true, adz, adztail, &mut fin, &mut now, &mut finlength);
        }
    }

    if adztail != 0.0 {
        let wlength = scale_expansion_zeroelim(&bct[..bctlen], adztail, &mut w);
        fin_add(&mut fin, &mut now, &mut finlength, &w[..wlength]);
    }
    if bdztail != 0.0 {
        let wlength = scale_expansion_zeroelim(&cat[..catlen], bdztail, &mut w);
        fin_add(&mut fin, &mut now, &mut finlength, &w[..wlength]);
    }
    if cdztail != 0.0 {
        let wlength = scale_expansion_zeroelim(&abt[..abtlen], cdztail, &mut w);
        fin_add(&mut fin, &mut now, &mut finlength, &w[..wlength]);
    }

    fin[now][finlength - 1]
}

/// shewchuk.c:2367-2410, `orient3d(pa, pb, pc, pd)`: positive if pd lies below the plane through
/// pa, pb, pc (pa, pb, pc counterclockwise seen from above), negative if above, zero if coplanar;
/// an approximation of six times the signed volume whose sign is exact
pub fn orient3d(pa: &[f64; 3], pb: &[f64; 3], pc: &[f64; 3], pd: &[f64; 3]) -> f64 {
    let adx = pa[0] - pd[0];
    let bdx = pb[0] - pd[0];
    let cdx = pc[0] - pd[0];
    let ady = pa[1] - pd[1];
    let bdy = pb[1] - pd[1];
    let cdy = pc[1] - pd[1];
    let adz = pa[2] - pd[2];
    let bdz = pb[2] - pd[2];
    let cdz = pc[2] - pd[2];

    let bdxcdy = bdx * cdy;
    let cdxbdy = cdx * bdy;

    let cdxady = cdx * ady;
    let adxcdy = adx * cdy;

    let adxbdy = adx * bdy;
    let bdxady = bdx * ady;

    // adz * (bdxcdy - cdxbdy) + bdz * (cdxady - adxcdy) + cdz * (adxbdy - bdxady), left to right,
    // the left product of the first sum and the product of the second fused
    let det = cdz.mul_add(adxbdy - bdxady, adz.mul_add(bdxcdy - cdxbdy, bdz * (cdxady - adxcdy)));

    let permanent = (absolute(adxbdy) + absolute(bdxady)).mul_add(absolute(cdz), (absolute(bdxcdy) + absolute(cdxbdy)).mul_add(absolute(adz), (absolute(cdxady) + absolute(adxcdy)) * absolute(bdz)));
    let errbound = O3DERRBOUND_A * permanent;
    if det > errbound || -det > errbound {
        return det;
    }

    orient3dadapt(pa, pb, pc, pd, permanent)
}

/// shewchuk.c 427, `iccerrboundA`
pub const ICCERRBOUND_A: f64 = 1.1102230246251577e-15;
/// shewchuk.c 428, `iccerrboundB`
pub const ICCERRBOUND_B: f64 = 4.4408920985006321e-16;
/// shewchuk.c 429, `iccerrboundC`
pub const ICCERRBOUND_C: f64 = 5.4234187233944640e-31;

/// shewchuk.c `Two_One_Sum(a1, a0, b, x2, x1, x0)`
fn two_one_sum(a1: f64, a0: f64, b: f64) -> (f64, f64, f64) {
    let (i, x0) = two_sum(a0, b);
    let (x2, x1) = two_sum(a1, i);
    (x2, x1, x0)
}

/// shewchuk.c `Two_Two_Sum(a1, a0, b1, b0, x3, x2, x1, x0)`
fn two_two_sum(a1: f64, a0: f64, b1: f64, b0: f64) -> (f64, f64, f64, f64) {
    let (j, z0, x0) = two_one_sum(a1, a0, b0);
    let (x3, x2, x1) = two_one_sum(j, z0, b1);
    (x3, x2, x1, x0)
}

/// shewchuk.c `Square(a, x, y)` (the half products are exact, so fusing changes nothing)
fn square(a: f64) -> (f64, f64) {
    let x = a * a;
    let (ahi, alo) = split(a);
    let err1 = x - (ahi * ahi);
    let err3 = err1 - ((ahi + ahi) * alo);
    (x, (alo * alo) - err3)
}

/// `Two_Two_Diff` / `Two_Two_Sum` of two products into a 4-expansion (as the C writes `x[3] = x3`)
fn four(t: (f64, f64, f64, f64)) -> [f64; 4] {
    [t.3, t.2, t.1, t.0]
}

/// shewchuk.c:2727-3299, `incircleadapt(pa, pb, pc, pd, permanent)`
pub fn incircleadapt(pa: &[f64; 2], pb: &[f64; 2], pc: &[f64; 2], pd: &[f64; 2], permanent: f64) -> f64 {
    let adx = pa[0] - pd[0];
    let bdx = pb[0] - pd[0];
    let cdx = pc[0] - pd[0];
    let ady = pa[1] - pd[1];
    let bdy = pb[1] - pd[1];
    let cdy = pc[1] - pd[1];

    let (bdxcdy1, bdxcdy0) = two_product(bdx, cdy);
    let (cdxbdy1, cdxbdy0) = two_product(cdx, bdy);
    let bc = four(two_two_diff(bdxcdy1, bdxcdy0, cdxbdy1, cdxbdy0));
    let (mut axbc, mut axxbc, mut aybc, mut ayybc, mut adet) = ([0.0; 8], [0.0; 16], [0.0; 8], [0.0; 16], [0.0; 32]);
    let axbclen = scale_expansion_zeroelim(&bc, adx, &mut axbc);
    let axxbclen = scale_expansion_zeroelim(&axbc[..axbclen], adx, &mut axxbc);
    let aybclen = scale_expansion_zeroelim(&bc, ady, &mut aybc);
    let ayybclen = scale_expansion_zeroelim(&aybc[..aybclen], ady, &mut ayybc);
    let alen = fast_expansion_sum_zeroelim(&axxbc[..axxbclen], &ayybc[..ayybclen], &mut adet);

    let (cdxady1, cdxady0) = two_product(cdx, ady);
    let (adxcdy1, adxcdy0) = two_product(adx, cdy);
    let ca = four(two_two_diff(cdxady1, cdxady0, adxcdy1, adxcdy0));
    let (mut bxca, mut bxxca, mut byca, mut byyca, mut bdet) = ([0.0; 8], [0.0; 16], [0.0; 8], [0.0; 16], [0.0; 32]);
    let bxcalen = scale_expansion_zeroelim(&ca, bdx, &mut bxca);
    let bxxcalen = scale_expansion_zeroelim(&bxca[..bxcalen], bdx, &mut bxxca);
    let bycalen = scale_expansion_zeroelim(&ca, bdy, &mut byca);
    let byycalen = scale_expansion_zeroelim(&byca[..bycalen], bdy, &mut byyca);
    let blen = fast_expansion_sum_zeroelim(&bxxca[..bxxcalen], &byyca[..byycalen], &mut bdet);

    let (adxbdy1, adxbdy0) = two_product(adx, bdy);
    let (bdxady1, bdxady0) = two_product(bdx, ady);
    let ab = four(two_two_diff(adxbdy1, adxbdy0, bdxady1, bdxady0));
    let (mut cxab, mut cxxab, mut cyab, mut cyyab, mut cdet) = ([0.0; 8], [0.0; 16], [0.0; 8], [0.0; 16], [0.0; 32]);
    let cxablen = scale_expansion_zeroelim(&ab, cdx, &mut cxab);
    let cxxablen = scale_expansion_zeroelim(&cxab[..cxablen], cdx, &mut cxxab);
    let cyablen = scale_expansion_zeroelim(&ab, cdy, &mut cyab);
    let cyyablen = scale_expansion_zeroelim(&cyab[..cyablen], cdy, &mut cyyab);
    let clen = fast_expansion_sum_zeroelim(&cxxab[..cxxablen], &cyyab[..cyyablen], &mut cdet);

    let mut abdet = [0.0; 64];
    let ablen = fast_expansion_sum_zeroelim(&adet[..alen], &bdet[..blen], &mut abdet);
    let mut fin: [Vec<f64>; 2] = [vec![0.0; 1152], vec![0.0; 1152]];
    let mut finlength = fast_expansion_sum_zeroelim(&abdet[..ablen], &cdet[..clen], &mut fin[0]);
    let mut now = 0usize;

    let mut det = estimate(&fin[0][..finlength]);
    let mut errbound = ICCERRBOUND_B * permanent;
    if det >= errbound || -det >= errbound {
        return det;
    }

    let adxtail = two_diff_tail(pa[0], pd[0], adx);
    let adytail = two_diff_tail(pa[1], pd[1], ady);
    let bdxtail = two_diff_tail(pb[0], pd[0], bdx);
    let bdytail = two_diff_tail(pb[1], pd[1], bdy);
    let cdxtail = two_diff_tail(pc[0], pd[0], cdx);
    let cdytail = two_diff_tail(pc[1], pd[1], cdy);
    if adxtail == 0.0 && bdxtail == 0.0 && cdxtail == 0.0 && adytail == 0.0 && bdytail == 0.0 && cdytail == 0.0 {
        return det;
    }

    // iccerrboundC * permanent + resulterrbound * Absolute(det): the left product fused
    errbound = ICCERRBOUND_C.mul_add(permanent, RESULTERRBOUND * absolute(det));
    // each of the three terms `(x*x + y*y) * (S1 - S2) + 2.0 * (x*xt + y*yt) * (u*v - w*z)` fuses
    // `x*x + y*y`, the sums in S1 / S2 and `u*v - w*z` on their left product, and the term's add on
    // its left product; the three terms are then added plainly and added to det
    let term = |x: f64, y: f64, xt: f64, yt: f64, s1: f64, s2: f64, d: f64| -> f64 {
        let lift = x.mul_add(x, y * y);
        let q = 2.0 * xt.mul_add(x, yt * y) * d;
        lift.mul_add(s1 - s2, q)
    };
    let t_a = term(
        adx,
        ady,
        adxtail,
        adytail,
        bdx.mul_add(cdytail, cdy * bdxtail),
        bdy.mul_add(cdxtail, cdx * bdytail),
        bdx.mul_add(cdy, -(bdy * cdx)),
    );
    let t_b = term(
        bdx,
        bdy,
        bdxtail,
        bdytail,
        cdx.mul_add(adytail, ady * cdxtail),
        cdy.mul_add(adxtail, adx * cdytail),
        cdx.mul_add(ady, -(cdy * adx)),
    );
    let t_c = term(
        cdx,
        cdy,
        cdxtail,
        cdytail,
        adx.mul_add(bdytail, bdy * adxtail),
        ady.mul_add(bdxtail, bdx * adytail),
        adx.mul_add(bdy, -(ady * bdx)),
    );
    det += (t_a + t_b) + t_c;
    if det >= errbound || -det >= errbound {
        return det;
    }

    let (mut aa, mut bb, mut cc) = ([0.0; 4], [0.0; 4], [0.0; 4]);
    if bdxtail != 0.0 || bdytail != 0.0 || cdxtail != 0.0 || cdytail != 0.0 {
        let (adxadx1, adxadx0) = square(adx);
        let (adyady1, adyady0) = square(ady);
        aa = four(two_two_sum(adxadx1, adxadx0, adyady1, adyady0));
    }
    if cdxtail != 0.0 || cdytail != 0.0 || adxtail != 0.0 || adytail != 0.0 {
        let (bdxbdx1, bdxbdx0) = square(bdx);
        let (bdybdy1, bdybdy0) = square(bdy);
        bb = four(two_two_sum(bdxbdx1, bdxbdx0, bdybdy1, bdybdy0));
    }
    if adxtail != 0.0 || adytail != 0.0 || bdxtail != 0.0 || bdytail != 0.0 {
        let (cdxcdx1, cdxcdx0) = square(cdx);
        let (cdycdy1, cdycdy0) = square(cdy);
        cc = four(two_two_sum(cdxcdx1, cdxcdx0, cdycdy1, cdycdy0));
    }

    let (mut temp8, mut temp16a, mut temp16b, mut temp16c) = ([0.0; 8], [0.0; 16], [0.0; 16], [0.0; 16]);
    let (mut temp32a, mut temp32b, mut temp48, mut temp64) = ([0.0; 32], [0.0; 32], [0.0; 48], [0.0; 64]);
    let (mut axtbc, mut aytbc, mut bxtca, mut bytca, mut cxtab, mut cytab) = ([0.0; 8], [0.0; 8], [0.0; 8], [0.0; 8], [0.0; 8], [0.0; 8]);
    let (mut axtbclen, mut aytbclen, mut bxtcalen, mut bytcalen, mut cxtablen, mut cytablen) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut xt_tmp = [0.0; 8];

    // one of the six first-order tail blocks (shewchuk.c 2882-2985): s * tail and the two others
    macro_rules! first_order {
        ($e:expr, $tail:expr, $two:expr, $len_out:ident, $out:ident, $p2:expr, $m2:expr, $p3:expr, $m3:expr) => {{
            $len_out = scale_expansion_zeroelim(&$e, $tail, &mut $out);
            let t16a = scale_expansion_zeroelim(&$out[..$len_out], 2.0 * $two, &mut temp16a);
            let l2 = scale_expansion_zeroelim(&$p2, $tail, &mut xt_tmp);
            let t16b = scale_expansion_zeroelim(&xt_tmp[..l2], $m2, &mut temp16b);
            let l3 = scale_expansion_zeroelim(&$p3, $tail, &mut xt_tmp);
            let t16c = scale_expansion_zeroelim(&xt_tmp[..l3], $m3, &mut temp16c);
            let t32a = fast_expansion_sum_zeroelim(&temp16a[..t16a], &temp16b[..t16b], &mut temp32a);
            let t48 = fast_expansion_sum_zeroelim(&temp16c[..t16c], &temp32a[..t32a], &mut temp48);
            fin_add(&mut fin, &mut now, &mut finlength, &temp48[..t48]);
        }};
    }
    if adxtail != 0.0 {
        first_order!(bc, adxtail, adx, axtbclen, axtbc, cc, bdy, bb, -cdy);
    }
    if adytail != 0.0 {
        first_order!(bc, adytail, ady, aytbclen, aytbc, bb, cdx, cc, -bdx);
    }
    if bdxtail != 0.0 {
        first_order!(ca, bdxtail, bdx, bxtcalen, bxtca, aa, cdy, cc, -ady);
    }
    if bdytail != 0.0 {
        first_order!(ca, bdytail, bdy, bytcalen, bytca, cc, adx, aa, -cdx);
    }
    if cdxtail != 0.0 {
        first_order!(ab, cdxtail, cdx, cxtablen, cxtab, bb, ady, aa, -bdy);
    }
    if cdytail != 0.0 {
        first_order!(ab, cdytail, cdy, cytablen, cytab, aa, bdx, bb, -adx);
    }

    // the second-order blocks (shewchuk.c 2987-3297), for a, b, c in turn
    macro_rules! second_order {
        ($xtail:expr, $ytail:expr, $o1xt:expr, $o1yt:expr, $o2xt:expr, $o2yt:expr,
         $p_u1:expr, $p_u2:expr, $p_v1:expr, $p_v2:expr,
         $q_xt:expr, $q_yt:expr,
         $x:expr, $y:expr, $xtbc:ident, $xtbclen:ident, $ytbc:ident, $ytbclen:ident,
         $xsq_y:expr, $xsq_m:expr, $xsq_ytail:expr, $xsq_mtail:expr) => {{
            let (mut bct, bctlen, mut bctt, bcttlen) = ([0.0; 8], 0usize, [0.0; 4], 0usize);
            let (bctlen, bcttlen) = (bctlen, bcttlen);
            #[allow(unused_assignments)]
            let (mut bctlen, mut bcttlen) = (bctlen, bcttlen);
            if $o1xt != 0.0 || $o1yt != 0.0 || $o2xt != 0.0 || $o2yt != 0.0 {
                let (ti1, ti0) = two_product($p_u1.0, $p_u1.1);
                let (tj1, tj0) = two_product($p_u2.0, $p_u2.1);
                let u = four(two_two_sum(ti1, ti0, tj1, tj0));
                let (ti1, ti0) = two_product($p_v1.0, $p_v1.1);
                let (tj1, tj0) = two_product($p_v2.0, $p_v2.1);
                let v = four(two_two_sum(ti1, ti0, tj1, tj0));
                bctlen = fast_expansion_sum_zeroelim(&u, &v, &mut bct);
                let (ti1, ti0) = two_product($q_xt.0, $q_xt.1);
                let (tj1, tj0) = two_product($q_yt.0, $q_yt.1);
                bctt = four(two_two_diff(ti1, ti0, tj1, tj0));
                bcttlen = 4;
            } else {
                bct[0] = 0.0;
                bctlen = 1;
                bctt[0] = 0.0;
                bcttlen = 1;
            }
            let mut xtbct = [0.0; 16];
            let mut xtbctt = [0.0; 8];
            if $xtail != 0.0 {
                let t16a = scale_expansion_zeroelim(&$xtbc[..$xtbclen], $xtail, &mut temp16a);
                let xtbctlen = scale_expansion_zeroelim(&bct[..bctlen], $xtail, &mut xtbct);
                let t32a = scale_expansion_zeroelim(&xtbct[..xtbctlen], 2.0 * $x, &mut temp32a);
                let t48 = fast_expansion_sum_zeroelim(&temp16a[..t16a], &temp32a[..t32a], &mut temp48);
                fin_add(&mut fin, &mut now, &mut finlength, &temp48[..t48]);
                if $xsq_ytail != 0.0 {
                    let t8 = scale_expansion_zeroelim(&$xsq_y, $xtail, &mut temp8);
                    let t16a = scale_expansion_zeroelim(&temp8[..t8], $xsq_ytail, &mut temp16a);
                    fin_add(&mut fin, &mut now, &mut finlength, &temp16a[..t16a]);
                }
                if $xsq_mtail != 0.0 {
                    let t8 = scale_expansion_zeroelim(&$xsq_m, -$xtail, &mut temp8);
                    let t16a = scale_expansion_zeroelim(&temp8[..t8], $xsq_mtail, &mut temp16a);
                    fin_add(&mut fin, &mut now, &mut finlength, &temp16a[..t16a]);
                }
                let t32a = scale_expansion_zeroelim(&xtbct[..xtbctlen], $xtail, &mut temp32a);
                let xtbcttlen = scale_expansion_zeroelim(&bctt[..bcttlen], $xtail, &mut xtbctt);
                let t16a = scale_expansion_zeroelim(&xtbctt[..xtbcttlen], 2.0 * $x, &mut temp16a);
                let t16b = scale_expansion_zeroelim(&xtbctt[..xtbcttlen], $xtail, &mut temp16b);
                let t32b = fast_expansion_sum_zeroelim(&temp16a[..t16a], &temp16b[..t16b], &mut temp32b);
                let t64 = fast_expansion_sum_zeroelim(&temp32a[..t32a], &temp32b[..t32b], &mut temp64);
                fin_add(&mut fin, &mut now, &mut finlength, &temp64[..t64]);
            }
            if $ytail != 0.0 {
                let t16a = scale_expansion_zeroelim(&$ytbc[..$ytbclen], $ytail, &mut temp16a);
                let ytbctlen = scale_expansion_zeroelim(&bct[..bctlen], $ytail, &mut xtbct);
                let t32a = scale_expansion_zeroelim(&xtbct[..ytbctlen], 2.0 * $y, &mut temp32a);
                let t48 = fast_expansion_sum_zeroelim(&temp16a[..t16a], &temp32a[..t32a], &mut temp48);
                fin_add(&mut fin, &mut now, &mut finlength, &temp48[..t48]);
                let t32a = scale_expansion_zeroelim(&xtbct[..ytbctlen], $ytail, &mut temp32a);
                let ytbcttlen = scale_expansion_zeroelim(&bctt[..bcttlen], $ytail, &mut xtbctt);
                let t16a = scale_expansion_zeroelim(&xtbctt[..ytbcttlen], 2.0 * $y, &mut temp16a);
                let t16b = scale_expansion_zeroelim(&xtbctt[..ytbcttlen], $ytail, &mut temp16b);
                let t32b = fast_expansion_sum_zeroelim(&temp16a[..t16a], &temp16b[..t16b], &mut temp32b);
                let t64 = fast_expansion_sum_zeroelim(&temp32a[..t32a], &temp32b[..t32b], &mut temp64);
                fin_add(&mut fin, &mut now, &mut finlength, &temp64[..t64]);
            }
        }};
    }
    if adxtail != 0.0 || adytail != 0.0 {
        second_order!(
            adxtail, adytail, bdxtail, bdytail, cdxtail, cdytail,
            (bdxtail, cdy), (bdx, cdytail), (cdxtail, -bdy), (cdx, -bdytail),
            (bdxtail, cdytail), (cdxtail, bdytail),
            adx, ady, axtbc, axtbclen, aytbc, aytbclen,
            cc, bb, bdytail, cdytail
        );
    }
    if bdxtail != 0.0 || bdytail != 0.0 {
        second_order!(
            bdxtail, bdytail, cdxtail, cdytail, adxtail, adytail,
            (cdxtail, ady), (cdx, adytail), (adxtail, -cdy), (adx, -cdytail),
            (cdxtail, adytail), (adxtail, cdytail),
            bdx, bdy, bxtca, bxtcalen, bytca, bytcalen,
            aa, cc, cdytail, adytail
        );
    }
    if cdxtail != 0.0 || cdytail != 0.0 {
        second_order!(
            cdxtail, cdytail, adxtail, adytail, bdxtail, bdytail,
            (adxtail, bdy), (adx, bdytail), (bdxtail, -ady), (bdx, -adytail),
            (adxtail, bdytail), (bdxtail, adytail),
            cdx, cdy, cxtab, cxtablen, cytab, cytablen,
            bb, aa, adytail, bdytail
        );
    }

    fin[now][finlength - 1]
}

/// shewchuk.c:3301-3346, `incircle(pa, pb, pc, pd)`: positive if pd lies inside the circle through
/// pa, pb, pc (counterclockwise), negative outside, zero on it
pub fn incircle(pa: &[f64; 2], pb: &[f64; 2], pc: &[f64; 2], pd: &[f64; 2]) -> f64 {
    let adx = pa[0] - pd[0];
    let bdx = pb[0] - pd[0];
    let cdx = pc[0] - pd[0];
    let ady = pa[1] - pd[1];
    let bdy = pb[1] - pd[1];
    let cdy = pc[1] - pd[1];

    let bdxcdy = bdx * cdy;
    let cdxbdy = cdx * bdy;
    let alift = adx.mul_add(adx, ady * ady);

    let cdxady = cdx * ady;
    let adxcdy = adx * cdy;
    let blift = bdx.mul_add(bdx, bdy * bdy);

    let adxbdy = adx * bdy;
    let bdxady = bdx * ady;
    let clift = cdx.mul_add(cdx, cdy * cdy);

    // alift * (..) + blift * (..) + clift * (..): the left product of the first sum and the
    // product of the second fused
    let det = clift.mul_add(adxbdy - bdxady, alift.mul_add(bdxcdy - cdxbdy, blift * (cdxady - adxcdy)));

    let permanent = (absolute(adxbdy) + absolute(bdxady)).mul_add(clift, (absolute(bdxcdy) + absolute(cdxbdy)).mul_add(alift, (absolute(cdxady) + absolute(adxcdy)) * blift));
    let errbound = ICCERRBOUND_A * permanent;
    if det > errbound || -det > errbound {
        return det;
    }
    incircleadapt(pa, pb, pc, pd, permanent)
}
