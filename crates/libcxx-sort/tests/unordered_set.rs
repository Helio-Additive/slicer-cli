//! `data/unordered_set.txt`: random insertions (`+`) and erasures (`-`) of a `std::unordered_set<size_t>` and the order of
//! its elements afterwards, written by a program built with Apple's libc++.

use libcxx_sort::LibcxxUnorderedSet;

#[test]
fn the_order_is_that_of_libcxx() {
    let mut cases = 0;
    for line in include_str!("data/unordered_set.txt").lines() {
        let (steps, order) = line.split_once('=').expect("a line of the program");
        let mut set = LibcxxUnorderedSet::new();
        for step in steps.split_whitespace() {
            let value = step[1..].parse().expect("a number");
            if step.starts_with('+') {
                set.insert(value);
            } else {
                set.remove(value);
            }
        }
        let order: Vec<usize> = order.split_whitespace().map(|v| v.parse().expect("a number")).collect();
        assert_eq!(set.iter().collect::<Vec<_>>(), order, "{steps}");
        assert_eq!(set.first(), order.first().copied());
        cases += 1;
    }
    assert_eq!(cases, 120);
}

/// `data/unordered_copy.txt`, written by `data/gen_unordered_copy.cpp`: the hashes of the keys that an `unordered_map` took,
/// its order and the order of a copy.
#[test]
fn a_copy_has_the_order_of_libcxx() {
    let numbers = |text: &str| text.split_whitespace().map(|v| v.parse().expect("a number")).collect::<Vec<usize>>();
    let mut cases = 0;
    for line in include_str!("data/unordered_copy.txt").lines() {
        let mut parts = line.split('=').map(numbers);
        let mut next = || parts.next().expect("a line of the program");
        let (hashes, order, copy) = (next(), next(), next());
        assert_eq!(libcxx_sort::unordered_order(&hashes), order, "{line}");
        let of_order: Vec<usize> = order.iter().map(|&at| hashes[at]).collect();
        let copied: Vec<usize> = libcxx_sort::unordered_copy_order(&of_order).into_iter().map(|at| order[at]).collect();
        assert_eq!(copied, copy, "{line}");
        cases += 1;
    }
    assert_eq!(cases, 200);
}
