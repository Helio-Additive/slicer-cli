//! Eigen/src/Core/InnerProduct.h (`MatrixBase::dot`, Dot.h:52-54).
// Eigen 5.0.1 as the pin's build compiles it: clang, arm64, -O3, -ffp-contract=on, NEON 4-lane float packets
// (Packet4f, half packet Packet2f) with EIGEN_VECTORIZE_FMA, so `pmadd` is a fused multiply-add per lane; the
// kernels reproduce the order of every rounding the vectorized code makes.

/// `MatrixBase::dot` (Dot.h:52-54 -> InnerProduct.h `inner_product_impl<Evaluator, true>::run`):
/// four packet accumulators, `pmul` for the first packet of each, `pmadd` (fused) after, the
/// accumulators added pairwise, `predux`, and the tail through the scalar `pmadd`, which is
/// `numext::madd` = `x * y + z` contracted to an fma (MathFunctions.h:1001-1005). Fewer than four
/// coefficients take the scalar loop (`pmul` then `pmadd`).
pub fn dot(a: &[f32], b: &[f32]) -> f32 {
    let size = a.len();
    const PS: usize = 4;
    if size < PS {
        if size == 0 {
            return 0.0;
        }
        let mut result = a[0] * b[0];
        for k in 1..size {
            result = a[k].mul_add(b[k], result);
        }
        return result;
    }
    let pmul = |k: usize| -> [f32; 4] { [a[k] * b[k], a[k + 1] * b[k + 1], a[k + 2] * b[k + 2], a[k + 3] * b[k + 3]] };
    let pmadd = |acc: [f32; 4], k: usize| -> [f32; 4] {
        [
            a[k].mul_add(b[k], acc[0]),
            a[k + 1].mul_add(b[k + 1], acc[1]),
            a[k + 2].mul_add(b[k + 2], acc[2]),
            a[k + 3].mul_add(b[k + 3], acc[3]),
        ]
    };
    let padd = |x: [f32; 4], y: [f32; 4]| -> [f32; 4] { [x[0] + y[0], x[1] + y[1], x[2] + y[2], x[3] + y[3]] };
    let packet_end = size / PS * PS;
    let quad_end = size / (4 * PS) * (4 * PS);
    let num_packets = size / PS;
    let num_rem_packets = (packet_end - quad_end) / PS;
    let mut presult0 = pmul(0);
    let mut presult1 = [0.0f32; 4];
    let mut presult2 = [0.0f32; 4];
    if num_packets >= 2 {
        presult1 = pmul(PS);
    }
    if num_packets >= 3 {
        presult2 = pmul(2 * PS);
    }
    if num_packets >= 4 {
        let mut presult3 = pmul(3 * PS);
        let mut k = 4 * PS;
        while k < quad_end {
            presult0 = pmadd(presult0, k);
            presult1 = pmadd(presult1, k + PS);
            presult2 = pmadd(presult2, k + 2 * PS);
            presult3 = pmadd(presult3, k + 3 * PS);
            k += 4 * PS;
        }
        if num_rem_packets >= 1 {
            presult0 = pmadd(presult0, quad_end);
        }
        if num_rem_packets >= 2 {
            presult1 = pmadd(presult1, quad_end + PS);
        }
        if num_rem_packets == 3 {
            presult2 = pmadd(presult2, quad_end + 2 * PS);
        }
        presult2 = padd(presult2, presult3);
    }
    if num_packets >= 3 {
        presult1 = padd(presult1, presult2);
    }
    if num_packets >= 2 {
        presult0 = padd(presult0, presult1);
    }
    let mut result = super::redux::predux4(presult0);
    for k in packet_end..size {
        result = a[k].mul_add(b[k], result);
    }
    result
}


/// [`dot`] for `double` (NEON Packet2d with FMA): four packet accumulators of two, `pmul` first, `pmadd` (fused)
/// after, added pairwise, `predux` (`a0 + a1`), the tail through the scalar fused `pmadd`; fewer than two
/// coefficients take the scalar loop.
pub fn dot_f64(a: &[f64], b: &[f64]) -> f64 {
    let size = a.len();
    const PS: usize = 2;
    if size < PS {
        if size == 0 {
            return 0.0;
        }
        return a[0] * b[0];
    }
    let pmul = |k: usize| -> [f64; 2] { [a[k] * b[k], a[k + 1] * b[k + 1]] };
    let pmadd = |acc: [f64; 2], k: usize| -> [f64; 2] { [a[k].mul_add(b[k], acc[0]), a[k + 1].mul_add(b[k + 1], acc[1])] };
    let padd = |x: [f64; 2], y: [f64; 2]| -> [f64; 2] { [x[0] + y[0], x[1] + y[1]] };
    let packet_end = size / PS * PS;
    let quad_end = size / (4 * PS) * (4 * PS);
    let num_packets = size / PS;
    let num_rem_packets = (packet_end - quad_end) / PS;
    let mut presult0 = pmul(0);
    let mut presult1 = [0.0f64; 2];
    let mut presult2 = [0.0f64; 2];
    if num_packets >= 2 {
        presult1 = pmul(PS);
    }
    if num_packets >= 3 {
        presult2 = pmul(2 * PS);
    }
    if num_packets >= 4 {
        let mut presult3 = pmul(3 * PS);
        let mut k = 4 * PS;
        while k < quad_end {
            presult0 = pmadd(presult0, k);
            presult1 = pmadd(presult1, k + PS);
            presult2 = pmadd(presult2, k + 2 * PS);
            presult3 = pmadd(presult3, k + 3 * PS);
            k += 4 * PS;
        }
        if num_rem_packets >= 1 {
            presult0 = pmadd(presult0, quad_end);
        }
        if num_rem_packets >= 2 {
            presult1 = pmadd(presult1, quad_end + PS);
        }
        if num_rem_packets == 3 {
            presult2 = pmadd(presult2, quad_end + 2 * PS);
        }
        presult2 = padd(presult2, presult3);
    }
    if num_packets >= 3 {
        presult1 = padd(presult1, presult2);
    }
    if num_packets >= 2 {
        presult0 = padd(presult0, presult1);
    }
    let mut result = presult0[0] + presult0[1];
    for k in packet_end..size {
        result = a[k].mul_add(b[k], result);
    }
    result
}
