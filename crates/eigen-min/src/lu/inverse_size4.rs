//! Eigen/src/LU/arch/InverseSize4.h `compute_inverse_size4<Target, double, MatrixType, ResultType>`: `Matrix4d::inverse()`,
//! by the 2x2 blocks of the matrix, two doubles a packet. No product is fused.
use crate::scalar::M4;

type Packet2d = [f64; 2];

fn pmul(a: Packet2d, b: Packet2d) -> Packet2d {
    [a[0] * b[0], a[1] * b[1]]
}

fn padd(a: Packet2d, b: Packet2d) -> Packet2d {
    [a[0] + b[0], a[1] + b[1]]
}

fn psub(a: Packet2d, b: Packet2d) -> Packet2d {
    [a[0] - b[0], a[1] - b[1]]
}

/// `vec2d_swizzle2(a, b, mask)`: the lane `mask & 1` of `a`, the lane `mask >> 1` of `b`.
fn swizzle(a: Packet2d, b: Packet2d, mask: usize) -> Packet2d {
    [a[mask & 1], b[(mask >> 1) & 1]]
}

/// `vec2d_duplane(a, p)`
fn dup(a: Packet2d, p: usize) -> Packet2d {
    [a[p], a[p]]
}

/// The inverse of `m`; what a singular matrix gives is not checked, as Eigen does not.
pub fn compute_inverse_size4(m: &M4) -> M4 {
    // The matrix and the result are both stored by columns (StorageOrdersMatch), so a packet is half a column.
    let load = |column: usize, half: usize| [m[half][column], m[half + 1][column]];
    let (a1, b1, a2, b2) = (load(0, 0), load(0, 2), load(1, 0), load(1, 2));
    let (c1, d1, c2, d2) = (load(2, 0), load(2, 2), load(3, 0), load(3, 2));

    // determinants of the sub-matrices
    let det2 = |r1: Packet2d, r2: Packet2d| {
        let d = pmul(r1, swizzle(r2, r2, 1));
        psub(d, dup(d, 1))
    };
    let (da, db, dc, dd) = (det2(a1, a2), det2(b1, b2), det2(c1, c2), det2(d1, d2));

    // AB = A# * B, where A# denotes the adjugate of A
    let ab1 = psub(pmul(b1, dup(a2, 1)), pmul(b2, dup(a1, 1)));
    let ab2 = psub(pmul(b2, dup(a1, 0)), pmul(b1, dup(a2, 0)));
    // DC = D# * C
    let dc1 = psub(pmul(c1, dup(d2, 1)), pmul(c2, dup(d1, 1)));
    let dc2 = psub(pmul(c2, dup(d1, 0)), pmul(c1, dup(d2, 0)));

    // determinant of the input matrix, det = |A||D| + |B||C| - trace(A#*B*D#*C)
    let trace = padd(pmul(ab1, swizzle(dc1, dc2, 0)), pmul(ab2, swizzle(dc1, dc2, 3)));
    let trace = padd(trace, dup(trace, 1));
    let det = psub(padd(pmul(da, dd), pmul(db, dc)), trace)[0];
    let rd = 1.0 / det;

    // rows of four sub-matrices of the inverse
    let (da, db, dc, dd) = (dup(da, 0), dup(db, 0), dup(dc, 0), dup(dd, 0));
    // iD = D*|A| - C*A#*B
    let id = |d: Packet2d, c: Packet2d| psub(pmul(d, da), padd(pmul(ab1, dup(c, 0)), pmul(ab2, dup(c, 1))));
    // iA = A*|D| - B*D#*C
    let ia = |a: Packet2d, b: Packet2d| psub(pmul(a, dd), padd(pmul(dc1, dup(b, 0)), pmul(dc2, dup(b, 1))));
    // iB = C*|B| - D*B#*A
    let ib = |c: Packet2d, d: Packet2d| {
        psub(pmul(c, db), psub(pmul(d, swizzle(ab2, ab1, 1)), pmul(swizzle(d, d, 1), swizzle(ab2, ab1, 2))))
    };
    // iC = B*|C| - A*C#*D
    let ic = |b: Packet2d, a: Packet2d| {
        psub(pmul(b, dc), psub(pmul(a, swizzle(dc2, dc1, 1)), pmul(swizzle(a, a, 1), swizzle(dc2, dc1, 2))))
    };
    let (ia1, ia2, ib1, ib2) = (ia(a1, b1), ia(a2, b2), ib(c1, d1), ib(c2, d2));
    let (ic1, ic2, id1, id2) = (ic(b1, a1), ic(b2, a2), id(d1, c1), id(d2, c2));

    let (pn, np) = ([rd, -rd], [-rd, rd]);
    let mut r = [[0.0; 4]; 4];
    let mut store = |column: usize, half: usize, p: Packet2d| {
        r[half][column] = p[0];
        r[half + 1][column] = p[1];
    };
    store(0, 0, pmul(swizzle(ia2, ia1, 3), pn));
    store(1, 0, pmul(swizzle(ia2, ia1, 0), np));
    store(0, 2, pmul(swizzle(ib2, ib1, 3), pn));
    store(1, 2, pmul(swizzle(ib2, ib1, 0), np));
    store(2, 0, pmul(swizzle(ic2, ic1, 3), pn));
    store(3, 0, pmul(swizzle(ic2, ic1, 0), np));
    store(2, 2, pmul(swizzle(id2, id1, 3), pn));
    store(3, 2, pmul(swizzle(id2, id1, 0), np));
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn times_the_matrix_is_the_identity() {
        let m = [[2.0, -1.0, 0.5, 3.0], [0.25, 4.0, -2.0, 1.0], [1.5, 0.0, 3.0, -7.0], [0.0, 1.0, 0.0, 1.0]];
        let inverse = compute_inverse_size4(&m);
        for r in 0..4 {
            for c in 0..4 {
                let sum: f64 = (0..4).map(|k| m[r][k] * inverse[k][c]).sum();
                assert!((sum - f64::from(u8::from(r == c))).abs() < 1e-14, "{r} {c}: {sum}");
            }
        }
    }
}
