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

/// `internal::first_aligned<16>(array, size)` (Eigen/src/Core/util/Memory.h) for a float at index `at` of an array whose
/// first element is 16-byte aligned.
fn first_aligned(at: usize, size: usize) -> usize {
    ((4 - at % 4) % 4).min(size)
}

/// Eigen 3.3.7's `general_matrix_vector_product<..., RowMajor, ...>::run` (GeneralMatrixVector.h 357-610) with `alpha = 1`
/// into a zeroed destination. `lhs_at` and `rhs_at` are the places of the first elements of the two operands in arrays that
/// are 16-byte aligned: the packets start at the first aligned element of `rhs`, the elements before and after them are
/// multiplied and added apart. The order the rows are worked on in does not change a value.
pub fn gemv_row_major_3_3(rows: usize, cols: usize, lhs: impl Fn(usize, usize) -> f32, lhs_at: usize, rhs: &[f32], rhs_at: usize) -> Vec<f32> {
    let mut aligned_start = first_aligned(rhs_at, cols);
    let mut aligned_size = aligned_start + (cols - aligned_start) / 4 * 4;
    if first_aligned(lhs_at, cols) == cols || first_aligned(rhs_at, rows) == rows {
        aligned_size = 0;
        aligned_start = 0;
    }
    (0..rows)
        .map(|r| {
            let mut tmp = 0.0f32;
            for j in 0..aligned_start {
                tmp += lhs(r, j) * rhs[j];
            }
            if aligned_size > aligned_start {
                let mut packet = [0.0f32; 4];
                for j in (aligned_start..aligned_size).step_by(4) {
                    for (l, lane) in packet.iter_mut().enumerate() {
                        *lane = lhs(r, j + l).mul_add(rhs[j + l], *lane);
                    }
                }
                tmp += crate::core::redux::predux4(packet);
            }
            for j in aligned_size..cols {
                tmp += lhs(r, j) * rhs[j];
            }
            tmp
        })
        .collect()
}

/// Eigen 3.3.7's `general_matrix_vector_product<..., ColMajor, ...>::run` (GeneralMatrixVector.h 88-321) with `alpha = -1`:
/// `res -= lhs * rhs`. `res` starts on a 16-byte boundary, `lhs_at` is the place of the first element of `lhs` in an array
/// that does, `lhs_stride` the distance of two of its columns. The alignment of the columns decides in which order the
/// products of four columns are added.
pub fn gemv_col_major_minus_3_3(
    rows: usize,
    cols: usize,
    lhs: impl Fn(usize, usize) -> f32,
    lhs_at: usize,
    lhs_stride: usize,
    rhs: &[f32],
    res: &mut [f32],
) {
    #[derive(PartialEq)]
    enum Pattern {
        AllAligned,
        EvenAligned,
        FirstAligned,
        NoneAligned,
    }
    // alignedStart is 0: the result starts on a boundary
    let mut aligned_size = rows / 4 * 4;
    let peeled_size = aligned_size as isize - 4 * 2 - 4 + 1;
    let alignment_step = (4 - lhs_stride % 4) % 4;
    let mut pattern = match alignment_step {
        0 => Pattern::AllAligned,
        2 => Pattern::EvenAligned,
        _ => Pattern::FirstAligned,
    };
    let lhs_alignment_offset = first_aligned(lhs_at, rows);
    let mut skip_columns = 0;
    if lhs_alignment_offset == rows {
        aligned_size = 0;
        pattern = Pattern::NoneAligned;
    } else {
        while skip_columns < 4 && (lhs_alignment_offset + alignment_step * skip_columns) % 4 != 0 {
            skip_columns += 1;
        }
        if skip_columns == 4 {
            // nothing can be aligned, no need to skip any column
            pattern = Pattern::NoneAligned;
            skip_columns = 0;
        } else {
            skip_columns = skip_columns.min(cols);
        }
    }
    let first_aligned_pattern = pattern == Pattern::FirstAligned;
    let (offset1, offset3) = if first_aligned_pattern && alignment_step == 1 { (3, 1) } else { (1, 3) };

    let column_bound = (cols - skip_columns) / 4 * 4 + skip_columns;
    for i in (skip_columns..column_bound).step_by(4) {
        let columns = [i, i + offset1, i + 2, i + offset3];
        let ptmp = columns.map(|c| -rhs[c]);
        let mut j = 0;
        if first_aligned_pattern {
            // two packets of rows at a time, the columns one after the other with fused steps
            while (j as isize) < peeled_size {
                for row in j..j + 8 {
                    for (c, p) in columns.iter().zip(ptmp) {
                        res[row] = lhs(row, *c).mul_add(p, res[row]);
                    }
                }
                j += 8;
            }
        }
        for row in j..aligned_size {
            let product = |n: usize| lhs(row, columns[n]) * ptmp[n];
            res[row] += (product(0) + product(1)) + (product(2) + product(3));
        }
        for row in aligned_size..rows {
            for (c, p) in columns.iter().zip(ptmp) {
                res[row] += lhs(row, *c) * p;
            }
        }
    }

    // the remaining last columns, then the first ones
    for k in (column_bound..cols).chain(0..skip_columns) {
        let p = -rhs[k];
        for row in 0..aligned_size {
            res[row] = lhs(row, k).mul_add(p, res[row]);
        }
        for row in aligned_size..rows {
            res[row] += lhs(row, k) * p;
        }
    }
}
