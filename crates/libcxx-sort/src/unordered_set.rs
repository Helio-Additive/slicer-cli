//! `std::unordered_set<size_t>` as libc++ implements it (`<__hash_table>`, `__hash_table<..., _UniqueKeys>`), as far as
//! its iteration order goes: which element `*set.begin()` gives after some `insert` and `erase` calls.

/// The nodes hang on one list; a bucket knows the node before its first one. A new element goes in front of its bucket's
/// elements, or to the front of the list when the bucket is empty. `max_load_factor()` is 1 and `std::hash<size_t>` gives
/// the number itself.
#[derive(Debug, Default, Clone)]
pub struct LibcxxUnorderedSet {
    /// The elements in the order of `begin()..end()`; those of a bucket stand next to each other.
    list: Vec<usize>,
    bucket_count: usize,
}

/// `__constrain_hash`
fn constrain_hash(h: usize, bc: usize) -> usize {
    if bc & (bc - 1) == 0 {
        h & (bc - 1)
    } else if h < bc {
        h
    } else {
        h % bc
    }
}

/// `__is_hash_power2`
fn is_hash_power2(bc: usize) -> bool {
    bc > 2 && bc & (bc - 1) == 0
}

/// `__next_prime`: the smallest prime not below `n`.
fn next_prime(n: usize) -> usize {
    (n.max(2)..).find(|m| (2..).take_while(|d| d * d <= *m).all(|d| m % d != 0)).expect("a prime")
}

impl LibcxxUnorderedSet {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.list.is_empty()
    }

    /// `*begin()`
    pub fn first(&self) -> Option<usize> {
        self.list.first().copied()
    }

    /// `begin()..end()`
    pub fn iter(&self) -> impl Iterator<Item = usize> + '_ {
        self.list.iter().copied()
    }

    /// The position of the first element of the bucket of `value`.
    fn bucket_begin(&self, value: usize) -> Option<usize> {
        let bucket = constrain_hash(value, self.bucket_count);
        self.list.iter().position(|v| constrain_hash(*v, self.bucket_count) == bucket)
    }

    /// `__emplace_unique_key_args` with `__node_insert_unique_perform`; whether the element is new.
    pub fn insert(&mut self, value: usize) -> bool {
        if self.list.contains(&value) {
            return false;
        }
        let bc = self.bucket_count;
        if self.list.len() + 1 > bc {
            self.rehash((2 * bc + usize::from(!is_hash_power2(bc))).max(self.list.len() + 1));
        }
        let at = self.bucket_begin(value).unwrap_or(0);
        self.list.insert(at, value);
        true
    }

    /// `erase(key)`; whether the element was there.
    pub fn remove(&mut self, value: usize) -> bool {
        let at = self.list.iter().position(|v| *v == value);
        at.map(|at| self.list.remove(at)).is_some()
    }

    /// `__rehash_unique(n)` for an `n` above the number of buckets (`__do_rehash`): the list is walked once, and an
    /// element whose bucket has some already moves in front of them unless it follows one of them.
    fn rehash(&mut self, n: usize) {
        let n = if n == 1 {
            2
        } else if n & (n - 1) != 0 {
            next_prime(n)
        } else {
            n
        };
        self.bucket_count = n;
        for i in 1..self.list.len() {
            let bucket = constrain_hash(self.list[i], n);
            if constrain_hash(self.list[i - 1], n) == bucket {
                continue;
            }
            if let Some(at) = self.list[..i].iter().position(|v| constrain_hash(*v, n) == bucket) {
                let value = self.list.remove(i);
                self.list.insert(at, value);
            }
        }
    }
}
