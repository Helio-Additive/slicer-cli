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

