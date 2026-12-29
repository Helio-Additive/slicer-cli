//! libc++'s `std::partition` (`__algorithm/partition.h`, `__partition_impl` for bidirectional
//! iterators, which a `std::vector` iterator is): the pin's macOS build compiles CGAL's calls of
//! `std::partition` (Box_intersection_d/segment_tree.h) against it, and the order it leaves the
//! elements in decides the order of the reported box pairs.

/// partition.h `__partition_impl(first, last, pred, bidirectional_iterator_tag)`: moves the elements
/// for which `pred` holds to the front by swapping the first failing element from the front with
/// the last holding element from the back; returns the index of the first element of the second
/// group.
pub fn libcxx_partition<T, F: FnMut(&T) -> bool>(v: &mut [T], mut pred: F) -> usize {
    let mut first = 0usize;
    let mut last = v.len();
    loop {
        loop {
            if first == last {
                return first;
            }
            if !pred(&v[first]) {
                break;
            }
            first += 1;
        }
        loop {
            last -= 1;
            if first == last {
                return first;
            }
            if pred(&v[last]) {
                break;
            }
        }
        v.swap(first, last);
        first += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::libcxx_partition;

    #[test]
    fn swaps_from_both_ends() {
        let mut v = [1, 2, 3, 4, 5, 6, 7];
        let m = libcxx_partition(&mut v, |x| x % 2 == 0);
        assert_eq!(m, 3);
        // first odd (1) swaps with the last even (6), 3 with 4; the scan stops at 5
        assert_eq!(v, [6, 2, 4, 3, 5, 1, 7]);
    }
}
