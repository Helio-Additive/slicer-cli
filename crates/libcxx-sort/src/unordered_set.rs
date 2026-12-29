//! `std::unordered_set<size_t>` as libc++ implements it (`<__hash_table>`, `__hash_table<..., _UniqueKeys>`), as far as
//! its iteration order goes: which element `*set.begin()` gives after some `insert` and `erase` calls.

/// The nodes hang on one list; a bucket knows the node before its first one. A new element goes in front of its bucket's
/// elements, or to the front of the list when the bucket is empty. `max_load_factor()` is 1 and `std::hash<size_t>` gives
/// the number itself.
#[derive(Debug, Default, Clone)]
pub struct LibcxxUnorderedSet {
    table: HashTable,
}

/// `__hash_table`: the hash of each element beside the element.
#[derive(Debug, Default, Clone)]
struct HashTable {
    /// The elements in the order of `begin()..end()`; those of a bucket stand next to each other.
    list: Vec<(usize, usize)>,
    bucket_count: usize,
}

/// The order of `begin()..end()` of an `unordered_map` or `unordered_set` that took different keys with these hashes one
/// after the other, as places in `hashes`. Keys may share a hash.
pub fn unordered_order(hashes: &[usize]) -> Vec<usize> {
    let mut table = HashTable::default();
    for (at, hash) in hashes.iter().enumerate() {
        table.insert_new(*hash, at);
    }
    table.list.iter().map(|(_, at)| *at).collect()
}

/// The order of a copy, `map = other`, of an `unordered_map` whose elements stand with these hashes in `begin()..end()`:
/// `__assign_multi` puts every element behind those of its bucket.
pub fn unordered_copy_order(hashes: &[usize]) -> Vec<usize> {
    let mut table = HashTable::default();
    for (at, hash) in hashes.iter().enumerate() {
        table.insert_multi(*hash, at);
    }
    table.list.iter().map(|(_, at)| *at).collect()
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
        self.table.list.is_empty()
    }

    /// `*begin()`
    pub fn first(&self) -> Option<usize> {
        self.iter().next()
    }

    /// `begin()..end()`
    pub fn iter(&self) -> impl Iterator<Item = usize> + '_ {
        self.table.list.iter().map(|(_, value)| *value)
    }

    /// `insert(value)`; whether the element is new.
    pub fn insert(&mut self, value: usize) -> bool {
        let new = !self.iter().any(|v| v == value);
        if new {
            self.table.insert_new(value, value);
        }
        new
    }

    /// `erase(key)`; whether the element was there.
    pub fn remove(&mut self, value: usize) -> bool {
        let at = self.iter().position(|v| v == value);
        at.map(|at| self.table.list.remove(at)).is_some()
    }
}

impl HashTable {
    /// The position of the first element of the bucket of `hash`.
    fn bucket_begin(&self, hash: usize) -> Option<usize> {
        let bucket = constrain_hash(hash, self.bucket_count);
        self.list.iter().position(|(h, _)| constrain_hash(*h, self.bucket_count) == bucket)
    }

    /// `__emplace_unique_key_args` with `__node_insert_unique_perform` for an element that is not there.
    fn insert_new(&mut self, hash: usize, element: usize) {
        self.grow_for_one();
        let at = self.bucket_begin(hash).unwrap_or(0);
        self.list.insert(at, (hash, element));
    }

    /// `__node_insert_multi` for an element that equals none of the table.
    fn insert_multi(&mut self, hash: usize, element: usize) {
        self.grow_for_one();
        let bucket = constrain_hash(hash, self.bucket_count);
        let last = self.list.iter().rposition(|(h, _)| constrain_hash(*h, self.bucket_count) == bucket);
        self.list.insert(last.map_or(0, |last| last + 1), (hash, element));
    }

    fn grow_for_one(&mut self) {
        let bc = self.bucket_count;
        if self.list.len() + 1 > bc {
            self.rehash((2 * bc + usize::from(!is_hash_power2(bc))).max(self.list.len() + 1));
        }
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
            let bucket = constrain_hash(self.list[i].0, n);
            if constrain_hash(self.list[i - 1].0, n) == bucket {
                continue;
            }
            if let Some(at) = self.list[..i].iter().position(|(h, _)| constrain_hash(*h, n) == bucket) {
                let value = self.list.remove(i);
                self.list.insert(at, value);
            }
        }
    }
}
