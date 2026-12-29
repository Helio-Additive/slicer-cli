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
