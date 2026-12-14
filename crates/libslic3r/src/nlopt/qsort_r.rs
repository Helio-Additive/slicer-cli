// Copyright (c) (qsort_r.c: from FreeBSD, Copyright (c) 1992, 1993 The Regents of the University of California; NLopt files Copyright (c) 2007-2014 Massachusetts Institute of Technology)
//
// Permission is hereby granted, free of charge, to any person obtaining
// a copy of this software and associated documentation files (the
// "Software"), to deal in the Software without restriction, including
// without limitation the rights to use, copy, modify, merge, publish,
// distribute, sublicense, and/or sell copies of the Software, and to
// permit persons to whom the Software is furnished to do so, subject to
// the following conditions:
//
// The above copyright notice and this permission notice shall be
// included in all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
// EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
// MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
// NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE
// LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION
// OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
// WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
//
//! Port of NLopt 2.10.1 src/util/qsort_r.c `qsort_r_fallback` (the BSD quicksort with insertion sort for
//! fewer than 7 elements), sorting an index array with a comparison that reads a thunk, and the variant
//! the macOS system `qsort_r` is (qsort_r.c:182-186 calls it there: `HAVE_QSORT_R && __APPLE__`).

/// qsort_r.c:57-62 `med3` on positions.
fn med3<C: Fn(i32, i32) -> i32>(v: &[i32], a: usize, b: usize, c: usize, cmp: &C) -> usize {
    if cmp(v[a], v[b]) < 0 {
        if cmp(v[b], v[c]) < 0 {
            b
        } else if cmp(v[a], v[c]) < 0 {
            c
        } else {
            a
        }
    } else if cmp(v[b], v[c]) > 0 {
        b
    } else if cmp(v[a], v[c]) < 0 {
        a
    } else {
        c
    }
}

fn vecswap(v: &mut [i32], a: usize, b: usize, n: usize) {
    for k in 0..n {
        v.swap(a + k, b + k);
    }
}

fn insertion(v: &mut [i32], base: usize, n: usize, cmp: &impl Fn(i32, i32) -> i32) {
    for pm in base + 1..base + n {
        let mut pl = pm;
        while pl > base && cmp(v[pl - 1], v[pl]) > 0 {
            v.swap(pl, pl - 1);
            pl -= 1;
        }
    }
}

/// qsort_r.c:65-170 `qsort_r_fallback(a, n, es, thunk, cmp)` over `v[base..base + n]`.
pub fn qsort_r_fallback<C: Fn(i32, i32) -> i32>(v: &mut [i32], base: usize, n: usize, cmp: &C) {
    qsort_r_bsd(v, base, n, cmp, 7)
}

/// The BSD quicksort of qsort_r.c:65-170 with the insertion-sort threshold as a parameter: elements fewer
/// than `insertion_below` are insertion-sorted (7 in qsort_r.c).
pub fn qsort_r_bsd<C: Fn(i32, i32) -> i32>(v: &mut [i32], mut base: usize, mut n: usize, cmp: &C, insertion_below: usize) {
    loop {
        let mut swap_cnt = false;
        if n < insertion_below {
            insertion(v, base, n, cmp);
            return;
        }
        let mut pm = base + n / 2;
        if n > 7 {
            let mut pl = base;
            let mut pn = base + n - 1;
            if n > 40 {
                let d = n / 8;
                pl = med3(v, pl, pl + d, pl + 2 * d, cmp);
                pm = med3(v, pm - d, pm, pm + d, cmp);
                pn = med3(v, pn - 2 * d, pn - d, pn, cmp);
            }
            pm = med3(v, pl, pm, pn, cmp);
        }
        v.swap(base, pm);
        let mut pa = base + 1;
        let mut pb = base + 1;
        let mut pc = base + n - 1;
        let mut pd = base + n - 1;
        loop {
            while pb <= pc {
                let r = cmp(v[pb], v[base]);
                if r > 0 {
                    break;
                }
                if r == 0 {
                    swap_cnt = true;
                    v.swap(pa, pb);
                    pa += 1;
                }
                pb += 1;
            }
            while pb <= pc {
                let r = cmp(v[pc], v[base]);
                if r < 0 {
                    break;
                }
                if r == 0 {
                    swap_cnt = true;
                    v.swap(pc, pd);
                    pd -= 1;
                }
                pc -= 1;
            }
            if pb > pc {
                break;
            }
            v.swap(pb, pc);
            swap_cnt = true;
            pb += 1;
            pc -= 1;
        }
        if !swap_cnt {
            // Switch to insertion sort
            insertion(v, base, n, cmp);
            return;
        }
        let pn = base + n;
        let d1 = (pa - base).min(pb - pa);
        vecswap(v, base, pb - d1, d1);
        let d1 = (pd - pc).min(pn - pd - 1);
        vecswap(v, pb, pn - d1, d1);
        let d1 = pb - pa;
        let d2 = pd - pc;
        if d1 <= d2 {
            // Recurse on left partition, then iterate on right partition
            if d1 > 1 {
                qsort_r_bsd(v, base, d1, cmp, insertion_below);
            }
            if d2 > 1 {
                base = pn - d2;
                n = d2;
                continue;
            }
        } else {
            // Recurse on right partition, then iterate on left partition
            if d2 > 1 {
                qsort_r_bsd(v, pn - d2, d2, cmp, insertion_below);
            }
            if d1 > 1 {
                n = d1;
                continue;
            }
        }
        return;
    }
}

/// qsort_r.c:182-195 `nlopt_qsort_r(base, nmemb, size, thunk, compar)` for an `int` array. On macOS the
/// library calls the system `qsort_r`; a probe of it (nlopt_sbplx/qsort_probe.cpp, 3,000 index sorts of 1
/// to 12 elements with ties) matches this BSD quicksort with insertion sort below 8 elements, where
/// qsort_r.c's fallback (also matched exactly by the probe) uses it below 7: they differ for 7 elements and
/// in some larger sorts. Elsewhere the fallback is taken (Windows: no `qsort_r`). Linux's glibc `qsort_r`
/// is another algorithm (a stable merge sort), which equals both for fewer than 7 elements (all three are
/// stable there); larger sorts on Linux are not ported.
pub fn nlopt_qsort_r<C: Fn(i32, i32) -> i32>(v: &mut [i32], cmp: &C) {
    let n = v.len();
    if cfg!(target_os = "macos") {
        qsort_r_bsd(v, 0, n, cmp, 8);
    } else {
        qsort_r_fallback(v, 0, n, cmp);
    }
}
