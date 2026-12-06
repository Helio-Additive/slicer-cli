//! libc++'s `std::nth_element` (`__algorithm/nth_element.h`, `__algorithm/sort.h` `__sort3`, `__selection_sort`), which CGAL calls in
//! `Hilbert_sort_base.h:37-38` (`internal::hilbert_split`) and `AABB_traits::Split_primitives`. The pin is
//! built with Apple clang's libc++; which element lands where among equal keys depends on it.
//! Moved here from libslic3r's `texture_to_color/cgal_utils.rs` (R1037), which re-exports it.

/// `__algorithm/sort.h`, `__sort3` (the arm without `__use_branchless_sort`): whether it swapped
fn libcxx_sort3<T: Copy, F: FnMut(&T, &T) -> bool>(v: &mut [T], x: usize, y: usize, z: usize, c: &mut F) -> bool {
    if !c(&v[y], &v[x]) {
        // if x <= y
        if !c(&v[z], &v[y]) {
            // if y <= z
            return false; // x <= y && y <= z
        }
        v.swap(y, z); // x <= z && y < z
        if c(&v[y], &v[x]) {
            // if x > y
            v.swap(x, y); // x < y && y <= z
        }
        return true; // x <= y && y < z
    }
    if c(&v[z], &v[y]) {
        // x > y, if y > z
        v.swap(x, z); // x < y && y < z
        return true;
    }
    v.swap(x, y); // x > y && y <= z
    if c(&v[z], &v[y]) {
        // if y > z
        v.swap(y, z); // x <= y && y < z
    }
    true
}

/// `__algorithm/sort.h`, `__selection_sort` over `[first, last)`
fn libcxx_selection_sort<T: Copy, F: FnMut(&T, &T) -> bool>(v: &mut [T], mut first: usize, last: usize, c: &mut F) {
    let lm1 = last - 1;
    while first != lm1 {
        // std::__min_element(first, last, comp)
        let mut i = first;
        let mut j = first;
        loop {
            j += 1;
            if j == last {
                break;
            }
            if c(&v[j], &v[i]) {
                i = j;
            }
        }
        if i != first {
            v.swap(first, i);
        }
        first += 1;
    }
}

/// `__algorithm/nth_element.h`, `__nth_element(first, nth, last, comp)`
pub fn libcxx_nth_element<T: Copy, F: FnMut(&T, &T) -> bool>(v: &mut [T], mut first: usize, nth: usize, mut last: usize, c: &mut F) {
    const LIMIT: usize = 7;
    loop {
        if nth == last {
            return;
        }
        let len = last - first;
        match len {
            0 | 1 => return,
            2 => {
                last -= 1;
                if c(&v[last], &v[first]) {
                    v.swap(first, last);
                }
                return;
            }
            3 => {
                libcxx_sort3(v, first, first + 1, last - 1, c);
                return;
            }
            _ => {}
        }
        if len <= LIMIT {
            libcxx_selection_sort(v, first, last, c);
            return;
        }
        // __len > __limit >= 3
        let mut m = first + len / 2;
        let lm1 = last - 1;
        let mut n_swaps: u32 = libcxx_sort3(v, first, m, lm1, c) as u32;
        // *__m is median
        // partition [__first, __m) < *__m and *__m <= [__m, __last)
        let mut i = first;
        let mut j = lm1;
        // j points beyond range to be tested, *__lm1 is known to be <= *__m
        // The search going up is known to be guarded but the search coming down isn't.
        // Prime the downward search with a guard.
        let mut restart = false;
        if !c(&v[i], &v[m]) {
            // if *__first == *__m
            // __nth_element_find_guard: manually guard downward moving __j against __i
            let mut found = false;
            loop {
                j -= 1;
                if i == j {
                    break;
                }
                if c(&v[j], &v[m]) {
                    found = true; // found guard for downward moving __j, now use unguarded partition
                    break;
                }
            }
            if found {
                v.swap(i, j);
                n_swaps += 1;
            } else {
                // *__first == *__m, *__m <= all other elements
                // Partition instead into [__first, __i) == *__first and *__first < [__i, __last)
                i += 1; // __first + 1
                j = last;
                j -= 1;
                if !c(&v[first], &v[j]) {
                    // we need a guard if *__first == *(__last-1)
                    loop {
                        if i == j {
                            return; // [__first, __last) all equivalent elements
                        } else if c(&v[first], &v[i]) {
                            v.swap(i, j);
                            n_swaps += 1;
                            i += 1;
                            break;
                        }
                        i += 1;
                    }
                }
                // [__first, __i) == *__first and *__first < [__j, __last) and __j == __last - 1
                if i == j {
                    return;
                }
                loop {
                    while !c(&v[first], &v[i]) {
                        i += 1;
                    }
                    loop {
                        j -= 1;
                        if !c(&v[first], &v[j]) {
                            break;
                        }
                    }
                    if i >= j {
                        break;
                    }
                    v.swap(i, j);
                    n_swaps += 1;
                    i += 1;
                }
                let _ = n_swaps;
                // [__first, __i) == *__first and *__first < [__i, __last)
                // The first part is sorted,
                if nth < i {
                    return;
                }
                // __nth_element the second part
                first = i;
                restart = true;
            }
        }
        if restart {
            continue;
        }
        i += 1;
        // j points beyond range to be tested, *__lm1 is known to be <= *__m
        // if not yet partitioned...
        if i < j {
            // known that *(__i - 1) < *__m
            loop {
                // __m still guards upward moving __i
                while c(&v[i], &v[m]) {
                    i += 1;
                }
                // It is now known that a guard exists for downward moving __j
                loop {
                    j -= 1;
                    if c(&v[j], &v[m]) {
                        break;
                    }
                }
                if i >= j {
                    break;
                }
                v.swap(i, j);
                n_swaps += 1;
                // It is known that __m != __j
                // If __m just moved, follow it
                if m == i {
                    m = j;
                }
                i += 1;
            }
        }
        // [__first, __i) < *__m and *__m <= [__i, __last)
        if i != m && c(&v[m], &v[i]) {
            v.swap(i, m);
            n_swaps += 1;
        }
        // [__first, __i) < *__i and *__i <= [__i+1, __last)
        if nth == i {
            return;
        }
        if n_swaps == 0 {
            // We were given a perfectly partitioned sequence.  Coincidence?
            if nth < i {
                // Check for [__first, __i) already sorted
                j = first;
                m = first;
                loop {
                    j += 1;
                    if j == i {
                        // [__first, __i) sorted
                        return;
                    }
                    if c(&v[j], &v[m]) {
                        // not yet sorted, so sort
                        break;
                    }
                    m = j;
                }
            } else {
                // Check for [__i, __last) already sorted
                j = i;
                m = i;
                loop {
                    j += 1;
                    if j == last {
                        // [__i, __last) sorted
                        return;
                    }
                    if c(&v[j], &v[m]) {
                        // not yet sorted, so sort
                        break;
                    }
                    m = j;
                }
            }
        }
        // __nth_element on range containing __nth
        if nth < i {
            last = i;
        } else {
            i += 1;
            first = i;
        }
    }
}
