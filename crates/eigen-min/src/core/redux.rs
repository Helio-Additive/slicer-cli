//! Eigen/src/Core/Redux.h and the NEON `predux` of Eigen/src/Core/arch/NEON/PacketMath.h.
// Eigen 5.0.1 as the pin's build compiles it: clang, arm64, -O3, -ffp-contract=on, NEON 4-lane float packets
// (Packet4f, half packet Packet2f) with EIGEN_VECTORIZE_FMA, so `pmadd` is a fused multiply-add per lane; the
// kernels reproduce the order of every rounding the vectorized code makes.

/// `predux<Packet4f>` on aarch64: `vaddvq_f32`, i.e. `(a0 + a1) + (a2 + a3)` (NEON/PacketMath.h:3347-3349).
#[inline]
pub fn predux4(p: [f32; 4]) -> f32 {
    (p[0] + p[1]) + (p[2] + p[3])
}

/// `predux<Packet2f>` on aarch64: `vaddv_f32` (NEON/PacketMath.h:3343-3345).
#[inline]
pub fn predux2(p: [f32; 2]) -> f32 {
    p[0] + p[1]
}

/// `redux_impl<scalar_sum_op, Evaluator, LinearVectorizedTraversal, NoUnrolling>::run` (Redux.h:275-324)
/// over an expression without direct access (`first_default_aligned` is 0): two packet
/// accumulators, `padd` of the packets of `coeff`, `predux`, then the tail one scalar add at a time.
/// `coeff(i)` is the rounded coefficient (a square for `squaredNorm`, a product for a lazy
/// coefficient-based product). `DenseBase::sum` of an empty expression is 0 (Redux.h).
pub fn redux_sum(size: usize, coeff: impl Fn(usize) -> f32) -> f32 {
    if size == 0 {
        return 0.0;
    }
    const PS: usize = 4;
    let packet = |index: usize| -> [f32; 4] {
        [coeff(index), coeff(index + 1), coeff(index + 2), coeff(index + 3)]
    };
    let padd = |a: [f32; 4], b: [f32; 4]| -> [f32; 4] {
        [a[0] + b[0], a[1] + b[1], a[2] + b[2], a[3] + b[3]]
    };
    let aligned_start = 0usize;
    let aligned_size2 = ((size - aligned_start) / (2 * PS)) * (2 * PS);
    let aligned_size = ((size - aligned_start) / PS) * PS;
    let aligned_end2 = aligned_start + aligned_size2;
    let aligned_end = aligned_start + aligned_size;
    if aligned_size > 0 {
        let mut packet_res0 = packet(aligned_start);
        if aligned_size > PS {
            let mut packet_res1 = packet(aligned_start + PS);
            let mut index = aligned_start + 2 * PS;
            while index < aligned_end2 {
                packet_res0 = padd(packet_res0, packet(index));
                packet_res1 = padd(packet_res1, packet(index + PS));
                index += 2 * PS;
            }
            packet_res0 = padd(packet_res0, packet_res1);
            if aligned_end > aligned_end2 {
                packet_res0 = padd(packet_res0, packet(aligned_end2));
            }
        }
        let mut res = super::redux::predux4(packet_res0);
        for index in aligned_end..size {
            res = res + coeff(index);
        }
        res
    } else {
        let mut res = coeff(0);
        for index in 1..size {
            res = res + coeff(index);
        }
        res
    }
}


/// `redux_impl<scalar_sum_op, ..., LinearVectorizedTraversal, NoUnrolling>::run` for `double`: NEON packets of two
/// (Packet2d, `predux` = `vaddvq_f64`, `a0 + a1`), two packet accumulators, then the tail one scalar add at a time;
/// the same structure as [`redux_sum`] with a packet size of 2.
pub fn redux_sum_f64(size: usize, coeff: impl Fn(usize) -> f64) -> f64 {
    if size == 0 {
        return 0.0;
    }
    const PS: usize = 2;
    let packet = |index: usize| -> [f64; 2] { [coeff(index), coeff(index + 1)] };
    let padd = |a: [f64; 2], b: [f64; 2]| -> [f64; 2] { [a[0] + b[0], a[1] + b[1]] };
    let aligned_size2 = (size / (2 * PS)) * (2 * PS);
    let aligned_size = (size / PS) * PS;
    if aligned_size > 0 {
        let mut packet_res0 = packet(0);
        if aligned_size > PS {
            let mut packet_res1 = packet(PS);
            let mut index = 2 * PS;
            while index < aligned_size2 {
                packet_res0 = padd(packet_res0, packet(index));
                packet_res1 = padd(packet_res1, packet(index + PS));
                index += 2 * PS;
            }
            packet_res0 = padd(packet_res0, packet_res1);
            if aligned_size > aligned_size2 {
                packet_res0 = padd(packet_res0, packet(aligned_size2));
            }
        }
        let mut res = packet_res0[0] + packet_res0[1];
        for index in aligned_size..size {
            res = res + coeff(index);
        }
        res
    } else {
        let mut res = coeff(0);
        for index in 1..size {
            res = res + coeff(index);
        }
        res
    }
}

/// `Matrix3d::trace()` (the redux of the diagonal, not packet accessible: `d0 + (d1 + d2)`).
#[inline]
pub fn trace3(m: &crate::scalar::M3) -> f64 {
    m[0][0] + (m[1][1] + m[2][2])
}

/// The sum of the squares of the nine coefficients of a `Matrix3d`, column-major (`cwiseAbs2().sum()`,
/// LinearVectorizedTraversal over 9: four packets added as `(p0 + p1) + (p2 + p3)`, `predux`, then the ninth).
pub fn sum_abs2_9(e: &[f64; 9]) -> f64 {
    let s = |k: usize| e[k] * e[k];
    let lane0 = (s(0) + s(2)) + (s(4) + s(6));
    let lane1 = (s(1) + s(3)) + (s(5) + s(7));
    (lane0 + lane1) + s(8)
}

/// `Vec2<T>::maxCoeff()` (T = double, float; Redux.h with `scalar_max_op<PropagateFast>`): one packet, `predux_max`,
/// the FMAX of the two lanes.
#[inline]
pub fn max_coeff2<T: crate::core::arch::neon::packet_math::PacketLane>(a: &[T; 2]) -> T {
    crate::core::arch::neon::packet_math::pmax_lane(a[0], a[1])
}

/// `Vec2<T>::minCoeff()`: the FMIN of the two lanes.
#[inline]
pub fn min_coeff2<T: crate::core::arch::neon::packet_math::PacketLane>(a: &[T; 2]) -> T {
    crate::core::arch::neon::packet_math::pmin_lane(a[0], a[1])
}

/// `Vec3<T>::maxCoeff()`: `predux_max` of the packet of the first two coefficients, then `numext::maxi(that, a[2])`.
#[inline]
pub fn max_coeff3<T: crate::core::arch::neon::packet_math::PacketLane>(a: &[T; 3]) -> T {
    use crate::core::arch::neon::packet_math::{maxi, pmax_lane};
    maxi(pmax_lane(a[0], a[1]), a[2])
}

/// `Vec3<T>::minCoeff()`: `predux_min` of the packet of the first two coefficients, then `numext::mini(that, a[2])`.
#[inline]
pub fn min_coeff3<T: crate::core::arch::neon::packet_math::PacketLane>(a: &[T; 3]) -> T {
    use crate::core::arch::neon::packet_math::{mini, pmin_lane};
    mini(pmin_lane(a[0], a[1]), a[2])
}

/// `maxCoeff()` of a `coord_t` vector (Vec2crd, Vec3crd): exact.
#[inline]
pub fn max_coeff_i64<const N: usize>(a: &[i64; N]) -> i64 {
    a[1..].iter().fold(a[0], |r, &x| crate::core::arch::neon::packet_math::maxi(r, x))
}

/// `minCoeff()` of a `coord_t` vector (Vec2crd, Vec3crd): exact.
#[inline]
pub fn min_coeff_i64<const N: usize>(a: &[i64; N]) -> i64 {
    a[1..].iter().fold(a[0], |r, &x| crate::core::arch::neon::packet_math::mini(r, x))
}

/// [`redux_sum_f64`] for an expression whose first 16-byte aligned coefficient is `aligned_start` (Redux.h
/// `first_default_aligned`: the packets start there; the leading coefficients are added after the packets' `predux`,
/// then the tail).
pub fn redux_sum_f64_from(size: usize, aligned_start: usize, coeff: impl Fn(usize) -> f64) -> f64 {
    if size == 0 {
        return 0.0;
    }
    const PS: usize = 2;
    let aligned_start = aligned_start.min(size);
    let packet = |index: usize| -> [f64; 2] { [coeff(index), coeff(index + 1)] };
    let padd = |a: [f64; 2], b: [f64; 2]| -> [f64; 2] { [a[0] + b[0], a[1] + b[1]] };
    let aligned_size2 = ((size - aligned_start) / (2 * PS)) * (2 * PS);
    let aligned_size = ((size - aligned_start) / PS) * PS;
    let aligned_end2 = aligned_start + aligned_size2;
    let aligned_end = aligned_start + aligned_size;
    if aligned_size > 0 {
        let mut packet_res0 = packet(aligned_start);
        if aligned_size > PS {
            let mut packet_res1 = packet(aligned_start + PS);
            let mut index = aligned_start + 2 * PS;
            while index < aligned_end2 {
                packet_res0 = padd(packet_res0, packet(index));
                packet_res1 = padd(packet_res1, packet(index + PS));
                index += 2 * PS;
            }
            packet_res0 = padd(packet_res0, packet_res1);
            if aligned_end > aligned_end2 {
                packet_res0 = padd(packet_res0, packet(aligned_end2));
            }
        }
        let mut res = packet_res0[0] + packet_res0[1];
        for index in 0..aligned_start {
            res = res + coeff(index);
        }
        for index in aligned_end..size {
            res = res + coeff(index);
        }
        res
    } else {
        let mut res = coeff(0);
        for index in 1..size {
            res = res + coeff(index);
        }
        res
    }
}

/// `redux_impl<Func, Evaluator, LinearVectorizedTraversal, NoUnrolling>::run` (Redux.h 275-324) for a binary
/// functor with a packet form over a plain dynamic object (`first_default_aligned` 0): two packet accumulators of
/// `PS` lanes joined by `packet_op` lane by lane, the functor's `predux` (the lanes reduced pairwise, as
/// `vminvq_f32` / `vmaxvq_f32` and their 64-bit and integer forms reduce them), then the coefficients after the
/// last whole packet one `scalar_op` at a time. Fewer than `PS` coefficients: `scalar_op` from the first on.
/// `size` 0 is `eigen_assert(size > 0 && "you are using an empty matrix")` in Eigen.
pub fn redux_packet<T: Copy, const PS: usize>(
    size: usize,
    coeff: impl Fn(usize) -> T,
    packet_op: impl Fn(T, T) -> T,
    scalar_op: impl Fn(T, T) -> T,
) -> T {
    assert!(size > 0, "you are using an empty matrix");
    let packet = |index: usize| -> [T; PS] { std::array::from_fn(|k| coeff(index + k)) };
    let pop = |a: [T; PS], b: [T; PS]| -> [T; PS] { std::array::from_fn(|k| packet_op(a[k], b[k])) };
    let aligned_size2 = (size / (2 * PS)) * (2 * PS);
    let aligned_size = (size / PS) * PS;
    if aligned_size > 0 {
        let mut packet_res0 = packet(0);
        if aligned_size > PS {
            let mut packet_res1 = packet(PS);
            let mut index = 2 * PS;
            while index < aligned_size2 {
                packet_res0 = pop(packet_res0, packet(index));
                packet_res1 = pop(packet_res1, packet(index + PS));
                index += 2 * PS;
            }
            packet_res0 = pop(packet_res0, packet_res1);
            if aligned_size > aligned_size2 {
                packet_res0 = pop(packet_res0, packet(aligned_size2));
            }
        }
        // predux: the lanes pairwise
        let mut lanes: Vec<T> = packet_res0.to_vec();
        while lanes.len() > 1 {
            lanes = lanes.chunks(2).map(|c| if c.len() == 2 { packet_op(c[0], c[1]) } else { c[0] }).collect();
        }
        let mut res = lanes[0];
        for index in aligned_size..size {
            res = scalar_op(res, coeff(index));
        }
        res
    } else {
        let mut res = coeff(0);
        for index in 1..size {
            res = scalar_op(res, coeff(index));
        }
        res
    }
}
