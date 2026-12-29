//! CGAL/Filtered_kernel/internal/Static_filters/ (CGAL 5.4): the semi-static filters Epick runs
//! before the interval stage. Each returns `None` where CGAL calls `Base::operator()` (the
//! `Filtered_predicate`). `fit_in_double` is always true for the double coordinates of Epick.
//!
//! The pin's object code may contract the determinant into fused multiply-adds; the filter's
//! error bound covers both forms, and a filter that answers gives the exact sign, so the result
//! does not depend on it.

use crate::r#enum::{Orientation, Oriented_side, Sign};

/// Static_filters/Orientation_2.h:40-92, `Orientation_2::operator()(p, q, r)`
pub fn orientation_2(px: f64, py: f64, qx: f64, qy: f64, rx: f64, ry: f64) -> Option<Orientation> {
    // Orientation_2.h:54-60
    let pqx = qx - px;
    let pqy = qy - py;
    let prx = rx - px;
    let pry = ry - py;
    // determinant.h:28-35
    let det = pqx * pry - prx * pqy;
    // Orientation_2.h:63-74
    let mut maxx = pqx.abs();
    let mut maxy = pqy.abs();
    let aprx = prx.abs();
    let apry = pry.abs();
    if maxx < aprx {
        maxx = aprx;
    }
    if maxy < apry {
        maxy = apry;
    }
    if maxx > maxy {
        std::mem::swap(&mut maxx, &mut maxy);
    }
    // Orientation_2.h:77-86
    if maxx < 1e-146 {
        if maxx == 0.0 {
            return Some(Sign::ZERO);
        }
    } else if maxy < 1e153 {
        let eps = 8.8872057372592798e-16 * maxx * maxy;
        if det > eps {
            return Some(Sign::POSITIVE);
        }
        if det < -eps {
            return Some(Sign::NEGATIVE);
        }
    }
    None
}

/// Static_filters/Side_of_oriented_circle_2.h:30-103, `Side_of_oriented_circle_2::operator()(p, q, r, t)`
pub fn side_of_oriented_circle_2(px: f64, py: f64, qx: f64, qy: f64, rx: f64, ry: f64, tx: f64, ty: f64) -> Option<Oriented_side> {
    // Side_of_oriented_circle_2.h:45-55
    let qpx = qx - px;
    let qpy = qy - py;
    let rpx = rx - px;
    let rpy = ry - py;
    let tpx = tx - px;
    let tpy = ty - py;
    let tqx = tx - qx;
    let tqy = ty - qy;
    let rqx = rx - qx;
    let rqy = ry - qy;
    // Side_of_oriented_circle_2.h:57-58 with determinant.h:28-35
    let a00 = qpx * tpy - qpy * tpx;
    let a01 = tpx * tqx + tpy * tqy;
    let a10 = qpx * rpy - qpy * rpx;
    let a11 = rpx * rqx + rpy * rqy;
    let det = a00 * a11 - a10 * a01;
    // Side_of_oriented_circle_2.h:61-86
    let mut maxx = qpx.abs();
    let mut maxy = qpy.abs();
    let arpx = rpx.abs();
    let arpy = rpy.abs();
    let atqx = tqx.abs();
    let atqy = tqy.abs();
    let atpx = tpx.abs();
    let atpy = tpy.abs();
    let arqx = rqx.abs();
    let arqy = rqy.abs();
    if maxx < arpx {
        maxx = arpx;
    }
    if maxx < atpx {
        maxx = atpx;
    }
    if maxx < atqx {
        maxx = atqx;
    }
    if maxx < arqx {
        maxx = arqx;
    }
    if maxy < arpy {
        maxy = arpy;
    }
    if maxy < atpy {
        maxy = atpy;
    }
    if maxy < atqy {
        maxy = atqy;
    }
    if maxy < arqy {
        maxy = arqy;
    }
    if maxx > maxy {
        std::mem::swap(&mut maxx, &mut maxy);
    }
    // Side_of_oriented_circle_2.h:89-97
    if maxx < 1e-73 {
        if maxx == 0.0 {
            return Some(Sign::ZERO);
        }
    } else if maxy < 1e76 {
        let eps = 8.8878565762001373e-15 * maxx * maxy * (maxy * maxy);
        if det > eps {
            return Some(Sign::POSITIVE);
        }
        if det < -eps {
            return Some(Sign::NEGATIVE);
        }
    }
    None
}

/// Static_filters/Orientation_3.h:40-139, `Orientation_3::operator()(p, q, r, s)` (the arm without
/// `CGAL_USE_SSE2_MAX`)
pub fn orientation_3(p: [f64; 3], q: [f64; 3], r: [f64; 3], s: [f64; 3]) -> Option<Orientation> {
    // Orientation_3.h:60-68
    let pqx = q[0] - p[0];
    let pqy = q[1] - p[1];
    let pqz = q[2] - p[2];
    let prx = r[0] - p[0];
    let pry = r[1] - p[1];
    let prz = r[2] - p[2];
    let psx = s[0] - p[0];
    let psy = s[1] - p[1];
    let psz = s[2] - p[2];
    // Orientation_3.h:73-97
    let mut maxx = pqx.abs();
    let mut maxy = pqy.abs();
    let mut maxz = pqz.abs();
    let aprx = prx.abs();
    let apsx = psx.abs();
    let apry = pry.abs();
    let apsy = psy.abs();
    let aprz = prz.abs();
    let apsz = psz.abs();
    if maxx < aprx {
        maxx = aprx;
    }
    if maxx < apsx {
        maxx = apsx;
    }
    if maxy < apry {
        maxy = apry;
    }
    if maxy < apsy {
        maxy = apsy;
    }
    if maxz < aprz {
        maxz = aprz;
    }
    if maxz < apsz {
        maxz = apsz;
    }
    // Orientation_3.h:99-101 with determinant.h:40-52
    let m01 = pqx * pry - prx * pqy;
    let m02 = pqx * psy - psx * pqy;
    let m12 = prx * psy - psx * pry;
    let det = m01 * psz - m02 * prz + m12 * pqz;
    // Orientation_3.h:103
    let eps = 5.1107127829973299e-15 * maxx * maxy * maxz;
    // Orientation_3.h:116-122
    if maxx > maxz {
        std::mem::swap(&mut maxx, &mut maxz);
    }
    if maxy > maxz {
        std::mem::swap(&mut maxy, &mut maxz);
    } else if maxy < maxx {
        std::mem::swap(&mut maxx, &mut maxy);
    }
    // Orientation_3.h:124-134
    if maxx < 1e-97 {
        if maxx == 0.0 {
            return Some(Sign::ZERO);
        }
    } else if maxz < 1e102 {
        if det > eps {
            return Some(Sign::POSITIVE);
        }
        if det < -eps {
            return Some(Sign::NEGATIVE);
        }
    }
    None
}
