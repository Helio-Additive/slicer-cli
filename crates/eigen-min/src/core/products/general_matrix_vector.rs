//! Eigen/src/Core/products/GeneralMatrixVector.h.
// Eigen 5.0.1 as the pin's build compiles it: clang, arm64, -O3, -ffp-contract=on, NEON 4-lane float packets
// (Packet4f, half packet Packet2f) with EIGEN_VECTORIZE_FMA, so `pmadd` is a fused multiply-add per lane; the
// kernels reproduce the order of every rounding the vectorized code makes.

/// `general_matrix_vector_product<..., RowMajor, ...>::run` (GeneralMatrixVector.h:300-470) with
/// `alpha = 1` into a zeroed destination: `res[r] = sum_c lhs(r, c) * rhs[c]`. Rows in groups of
/// 8, 4 and 2 take full packets (fused per lane) and a scalar tail with a separate product and add;
/// a last single row also takes a half packet. `res += alpha * cc` is contracted (fma(1, cc, 0)).
pub fn gemv_row_major(rows: usize, cols: usize, lhs: impl Fn(usize, usize) -> f32, rhs: &[f32]) -> Vec<f32> {
    let full_col_block_end = 4 * (cols / 4);
    let half_col_block_end = 2 * (cols / 2);
    let mut res = vec![0.0f32; rows];
    let grouped_rows = rows - rows % 2;
    for r in 0..rows {
        let mut c = [0.0f32; 4];
        let mut j = 0;
        while j < full_col_block_end {
            for l in 0..4 {
                c[l] = lhs(r, j + l).mul_add(rhs[j + l], c[l]);
            }
            j += 4;
        }
        let mut cc = crate::core::redux::predux4(c);
        let mut tail_start = full_col_block_end;
        if r >= grouped_rows {
            // The single-row loop: half packets (Packet2f), no quarter packets for float on NEON.
            let mut ch = [0.0f32; 2];
            let mut j = full_col_block_end;
            while j < half_col_block_end {
                for l in 0..2 {
                    ch[l] = lhs(r, j + l).mul_add(rhs[j + l], ch[l]);
                }
                j += 2;
            }
            cc = cc + crate::core::redux::predux2(ch);
            tail_start = half_col_block_end;
        }
        for j in tail_start..cols {
            cc = cc + lhs(r, j) * rhs[j];
        }
        res[r] = 1.0f32.mul_add(cc, res[r]);
    }
    res
}

/// `general_matrix_vector_product<..., ColMajor, ...>::run` (GeneralMatrixVector.h:107-262) with
/// `alpha = -1`, as the triangular solve calls it: `res[r] -= sum_c lhs(r, c) * rhs[c]`. Rows in
/// full and half packets accumulate fused per lane; a last odd row accumulates with a separate
/// product and add. `pmadd(c, palpha, res)` / `res += alpha * c` with alpha -1 is `res - c`.
pub fn gemv_col_major_minus(rows: usize, cols: usize, lhs: impl Fn(usize, usize) -> f32, rhs: &[f32], res: &mut [f32]) {
    let packet_rows = rows - rows % 2;
    for r in 0..rows {
        let mut c = 0.0f32;
        if r < packet_rows {
            for j in 0..cols {
                c = lhs(r, j).mul_add(rhs[j], c);
            }
            res[r] = c.mul_add(-1.0, res[r]);
        } else {
            for j in 0..cols {
                c = c + lhs(r, j) * rhs[j];
            }
            res[r] = (-1.0f32).mul_add(c, res[r]);
        }
    }
}


/// [`gemv_row_major`] for `double` (Packet2d, no smaller half packet): per row, a packet accumulator fused over the
/// full packets of columns, `predux`, the scalar tail with a separate product and add, `res += 1 * cc` contracted.
pub fn gemv_row_major_f64(rows: usize, cols: usize, lhs: impl Fn(usize, usize) -> f64, rhs: &[f64]) -> Vec<f64> {
    let full_col_block_end = 2 * (cols / 2);
    let mut res = vec![0.0f64; rows];
    for r in 0..rows {
        let mut c = [0.0f64; 2];
        let mut j = 0;
        while j < full_col_block_end {
            for l in 0..2 {
                c[l] = lhs(r, j + l).mul_add(rhs[j + l], c[l]);
            }
            j += 2;
        }
        let mut cc = c[0] + c[1];
        for j in full_col_block_end..cols {
            cc = cc + lhs(r, j) * rhs[j];
        }
        res[r] = 1.0f64.mul_add(cc, res[r]);
    }
    res
}
