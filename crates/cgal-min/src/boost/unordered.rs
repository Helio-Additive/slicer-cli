//! `boost::unordered_map` / `boost::unordered_set` of Boost 1.90 (the closed-addressing "FCA"
//! tables: boost/unordered/detail/fca.hpp, implementation.hpp, prime_fmod.hpp), as far as the
//! order of iteration goes. CGAL 5.4's corefinement keeps its edge-to-faces map in them
//! (Corefinement/intersection_impl.h 196-197) and numbers the intersection nodes in their order, so
//! that order is reproduced here (the owner's decision of R1041: the containers are not ported as
//! a library, their behaviour is reproduced where it decides the output).
//!
//! The model: `size_ + 1` buckets (the last a permanently empty sentinel) of a prime size from
//! `prime_fmod_size::sizes`, a bucket's nodes a singly linked list with new nodes pushed at the
//! front (fca.hpp `insert_node`), buckets in groups of 64 with a bitmask, the non-empty groups a
//! circular list through the sentinel's group in which a group that becomes non-empty is linked
//! right after the sentinel's group (`append_bucket_group`) and an emptied one is unlinked
//! (`unlink_bucket`); iteration starts at the sentinel and follows the group list, buckets in a
//! group by increasing index (`grouped_bucket_iterator::increment`). A rehash moves the nodes
//! bucket by bucket in raw order, each to the front of its new bucket (`table::rehash_impl`). The
//! maximum load factor is 1 (`mlf_(1.0f)`), so the table grows when an insertion would make the
//! size larger than the bucket count (`emplace_unique`: `reserve(size_ + 1)`).

use crate::surface_mesh::{SM_Edge_index, SM_Face_index, SM_Halfedge_index, SM_Vertex_index};

/// `boost::hash<Key>` as a `std::size_t`. For CGAL's Surface_mesh indices it is the index
/// (Surface_mesh.h 111-115 `hash_value(const SM_Index<T>&)` and 302-305 for `SM_Edge_index`,
/// whose `size_type` is the edge's index).
pub trait Boost_hash {
    fn boost_hash(&self) -> usize;
}

impl Boost_hash for usize {
    fn boost_hash(&self) -> usize {
        *self
    }
}
/// boost/container_hash/detail/hash_integral.hpp 69-75: an `int` (not wider than `std::size_t`)
/// hashes to `static_cast<std::size_t>(v)`
impl Boost_hash for i32 {
    fn boost_hash(&self) -> usize {
        (*self as i64) as usize
    }
}
impl Boost_hash for u32 {
    fn boost_hash(&self) -> usize {
        *self as usize
    }
}
impl Boost_hash for SM_Face_index {
    fn boost_hash(&self) -> usize {
        self.idx() as usize
    }
}
impl Boost_hash for SM_Vertex_index {
    fn boost_hash(&self) -> usize {
        self.idx() as usize
    }
}
impl Boost_hash for SM_Halfedge_index {
    fn boost_hash(&self) -> usize {
        self.idx() as usize
    }
}
impl Boost_hash for SM_Edge_index {
    fn boost_hash(&self) -> usize {
        self.idx() as usize
    }
}

const NIL: usize = usize::MAX;
/// `bucket_group::N = sizeof(std::size_t) * CHAR_BIT`
const N: usize = 64;

/// prime_fmod.hpp 36-46 `prime_fmod_size::sizes` (64-bit `std::size_t`)
const SIZES: [usize; 38] = [
    13, 29, 53, 97, 193, 389, 769, 1543, 3079, 6151, 12289, 24593, 49157, 98317, 196613, 393241, 786433, 1572869, 3145739, 6291469, 12582917, 25165843, 50331653, 100663319, 201326611, 402653189,
    805306457, 1610612741, 3221225473, 6442450939, 12884901893, 25769803751, 51539607551, 103079215111, 206158430209, 412316860441, 824633720831, 1649267441651,
];
/// prime_fmod.hpp 52-62 `inv_sizes32`
const INV_SIZES32: [u64; 29] = [
    1418980313362273202, 636094623231363849, 348051774975651918, 190172619316593316, 95578984837873325, 47420935922132524, 23987963684927896, 11955116055547344, 5991147799191151, 2998982941588287,
    1501077717772769, 750081082979285, 375261795343686, 187625172388393, 93822606204624, 46909513691883, 23456218233098, 11728086747027, 5864041509391, 2932024948977, 1466014921160, 733007198436,
    366503839517, 183251896093, 91625960335, 45812983922, 22906489714, 11453246088, 5726623060,
];

/// prime_fmod.hpp `size_index(n)`: the first size not smaller than `n` (the last if none)
fn size_index(n: usize) -> usize {
    let mut i = 0;
    while i < SIZES.len() - 1 {
        if SIZES[i] >= n {
            break;
        }
        i += 1;
    }
    i
}

/// prime_fmod.hpp `position(hash, size_index)`: `fast_modulo` of the folded 32-bit hash below
/// 2^32 buckets, `hash % size` above
fn position(hash: usize, size_index: usize) -> usize {
    if size_index < INV_SIZES32.len() {
        let a = (hash as u32).wrapping_add((hash >> 32) as u32);
        let fractional = INV_SIZES32[size_index].wrapping_mul(a as u64);
        (((fractional as u128) * (SIZES[size_index] as u32 as u128)) >> 64) as usize
    } else {
        hash % SIZES[size_index]
    }
}

/// fca.hpp `reset_first_bits(n)` (n > 0)
fn reset_first_bits(n: usize) -> u64 {
    !(!0u64 >> (64 - n))
}

#[derive(Debug, Clone, Copy)]
struct Group {
    /// index of the group's first bucket (`pbg->buckets`), set when the group is first linked
    buckets: usize,
    bitmask: u64,
    next: usize,
    prev: usize,
}

/// fca.hpp `grouped_bucket_array`: the heads of the bucket lists and the groups
#[derive(Debug, Clone)]
struct Grouped_bucket_array {
    size_index: usize,
    /// `size_`: the bucket count (0 before the first allocation)
    size: usize,
    heads: Vec<usize>,
    groups: Vec<Group>,
}

impl Grouped_bucket_array {
    fn empty() -> Self {
        Self { size_index: 0, size: 0, heads: Vec::new(), groups: Vec::new() }
    }

    /// fca.hpp 546-588 `grouped_bucket_array(n, al)`
    fn new(n: usize) -> Self {
        if n == 0 {
            return Self::empty();
        }
        let size_index = size_index(n);
        let size = SIZES[size_index];
        let num_groups = size / N + 1;
        let mut groups = vec![Group { buckets: NIL, bitmask: 0, next: NIL, prev: NIL }; num_groups];
        let last = num_groups - 1;
        groups[last] = Group { buckets: N * (size / N), bitmask: 1u64 << (size % N), next: last, prev: last };
        Self { size_index, size, heads: vec![NIL; size + 1], groups }
    }

    fn position(&self, hash: usize) -> usize {
        position(hash, self.size_index)
    }

    /// fca.hpp `append_bucket_group(itb)`
    fn append_bucket_group(&mut self, n: usize) {
        if self.heads[n] == NIL {
            let g = n / N;
            if self.groups[g].bitmask == 0 {
                let last = self.groups.len() - 1;
                self.groups[g].buckets = N * (n / N);
                let lnext = self.groups[last].next;
                self.groups[g].next = lnext;
                self.groups[lnext].prev = g;
                self.groups[g].prev = last;
                self.groups[last].next = g;
            }
            self.groups[g].bitmask |= 1u64 << (n % N);
        }
    }

    /// fca.hpp `unlink_bucket(itb)` (with `unlink_group`)
    fn unlink_bucket(&mut self, n: usize) {
        let g = n / N;
        self.groups[g].bitmask &= !(1u64 << (n - self.groups[g].buckets));
        if self.groups[g].bitmask == 0 {
            let (prev, next) = (self.groups[g].prev, self.groups[g].next);
            self.groups[next].prev = prev;
            self.groups[prev].next = next;
            self.groups[g].prev = NIL;
            self.groups[g].next = NIL;
        }
    }

    /// fca.hpp `grouped_bucket_iterator::increment` from bucket `p`
    fn increment(&self, p: usize) -> usize {
        let mut g = p / N;
        // the sentinel bucket (index size_) lives in the last group
        if g >= self.groups.len() {
            g = self.groups.len() - 1;
        }
        let offset = p - self.groups[g].buckets;
        let n = (self.groups[g].bitmask & reset_first_bits(offset + 1)).trailing_zeros() as usize;
        if n < N {
            self.groups[g].buckets + n
        } else {
            let g = self.groups[g].next;
            self.groups[g].buckets + self.groups[g].bitmask.trailing_zeros() as usize
        }
    }

    /// fca.hpp `begin()`: `++at(size_)`
    fn begin(&self) -> usize {
        if self.size == 0 {
            return self.size;
        }
        self.increment(self.size)
    }
}

/// `boost::unordered_map<K, V, boost::hash<K>>` (Boost 1.90) with its order of iteration;
/// `boost::unordered_set<K>` is [`Boost_unordered_set`].
#[derive(Debug, Clone)]
pub struct Boost_unordered_map<K, V> {
    keys: Vec<K>,
    values: Vec<Option<V>>,
    next: Vec<usize>,
    free: Vec<usize>,
    buckets: Grouped_bucket_array,
    size: usize,
    /// `max_load_`; `mlf_` is 1
    max_load: usize,
}

impl<K: Boost_hash + Eq + Copy, V> Default for Boost_unordered_map<K, V> {
    fn default() -> Self {
        Self::new()
    }
}

impl<K: Boost_hash + Eq + Copy, V> Boost_unordered_map<K, V> {
    pub fn new() -> Self {
        Self { keys: Vec::new(), values: Vec::new(), next: Vec::new(), free: Vec::new(), buckets: Grouped_bucket_array::empty(), size: 0, max_load: 0 }
    }

    pub fn len(&self) -> usize {
        self.size
    }

    pub fn is_empty(&self) -> bool {
        self.size == 0
    }

    pub fn bucket_count(&self) -> usize {
        self.buckets.size
    }

    /// implementation.hpp `find_node_impl` in the key's bucket
    fn find_node(&self, k: &K) -> Option<usize> {
        if self.buckets.size == 0 {
            return None;
        }
        let b = self.buckets.position(k.boost_hash());
        let mut p = self.buckets.heads[b];
        while p != NIL {
            if self.keys[p] == *k {
                return Some(p);
            }
            p = self.next[p];
        }
        None
    }

    pub fn contains_key(&self, k: &K) -> bool {
        self.find_node(k).is_some()
    }

    pub fn get(&self, k: &K) -> Option<&V> {
        self.find_node(k).map(|p| self.values[p].as_ref().unwrap())
    }

    pub fn get_mut(&mut self, k: &K) -> Option<&mut V> {
        self.find_node(k).map(move |p| self.values[p].as_mut().unwrap())
    }

    /// implementation.hpp 1337-1351 `recalculate_max_load` with `mlf_ = 1`
    fn recalculate_max_load(&mut self) {
        let bc = self.buckets.size;
        self.max_load = if bc == 0 { 0 } else { (1.0f32 as f64 * bc as f64) as usize };
    }

    /// implementation.hpp 1782-1791 `min_buckets(num_elements, mlf)` with `mlf = 1`
    fn min_buckets(num_elements: usize) -> usize {
        (num_elements as f32 / 1.0f32).ceil() as usize
    }

    /// implementation.hpp 2694-2709 `rehash(num_buckets)` via `reserve(num_elements)`
    fn reserve(&mut self, num_elements: usize) {
        let nb = Self::min_buckets(num_elements);
        let m = Self::min_buckets(self.size).max(nb);
        let nb = if m == 0 { 0 } else { SIZES[size_index(m)] };
        if nb != self.buckets.size {
            self.rehash_impl(nb);
        }
    }

    /// implementation.hpp 2722-2763 `rehash_impl(num_buckets)` with `transfer_node` (1773-1780)
    fn rehash_impl(&mut self, num_buckets: usize) {
        let mut nb = Grouped_bucket_array::new(num_buckets);
        for b in 0..self.buckets.size {
            let mut p = self.buckets.heads[b];
            while p != NIL {
                let next_p = self.next[p];
                let nbk = nb.position(self.keys[p].boost_hash());
                nb.append_bucket_group(nbk);
                self.next[p] = nb.heads[nbk];
                nb.heads[nbk] = p;
                p = next_p;
            }
        }
        self.buckets = nb;
        self.recalculate_max_load();
    }

    fn new_node(&mut self, k: K, v: V) -> usize {
        if let Some(p) = self.free.pop() {
            self.keys[p] = k;
            self.values[p] = Some(v);
            self.next[p] = NIL;
            p
        } else {
            self.keys.push(k);
            self.values.push(Some(v));
            self.next.push(NIL);
            self.keys.len() - 1
        }
    }

    /// implementation.hpp 1837-1866 `emplace_unique(k, v)` / 1933-1965 `try_emplace_unique(k)`:
    /// the node of `k` and whether it was inserted
    pub fn insert(&mut self, k: K, v: V) -> (usize, bool) {
        if let Some(p) = self.find_node(&k) {
            return (p, false);
        }
        let p = self.new_node(k, v);
        if self.size + 1 > self.max_load {
            self.reserve(self.size + 1);
        }
        let b = self.buckets.position(k.boost_hash());
        self.buckets.append_bucket_group(b);
        self.next[p] = self.buckets.heads[b];
        self.buckets.heads[b] = p;
        self.size += 1;
        (p, true)
    }

    /// `operator[](k)` (`try_emplace_unique(k).first->second`)
    pub fn entry_or_default(&mut self, k: K) -> &mut V
    where
        V: Default,
    {
        let (p, _) = self.insert(k, V::default());
        self.values[p].as_mut().unwrap()
    }

    fn extract_from_bucket(&mut self, b: usize, p: usize) {
        if self.buckets.heads[b] == p {
            self.buckets.heads[b] = self.next[p];
        } else {
            let mut q = self.buckets.heads[b];
            while self.next[q] != p {
                q = self.next[q];
            }
            self.next[q] = self.next[p];
        }
        if self.buckets.heads[b] == NIL {
            self.buckets.unlink_bucket(b);
        }
        self.values[p] = None;
        self.next[p] = NIL;
        self.free.push(p);
        self.size -= 1;
    }

    /// implementation.hpp 2201-2214 `erase_key_unique_impl(k)`: 1 if `k` was there
    pub fn erase(&mut self, k: &K) -> usize {
        if self.size == 0 {
            return 0;
        }
        let b = self.buckets.position(k.boost_hash());
        let mut p = self.buckets.heads[b];
        while p != NIL {
            if self.keys[p] == *k {
                self.extract_from_bucket(b, p);
                return 1;
            }
            p = self.next[p];
        }
        0
    }

    /// `erase(begin())` (implementation.hpp `erase_node`): the key erased
    pub fn erase_begin(&mut self) -> Option<K> {
        let (b, p) = self.begin_node()?;
        let k = self.keys[p];
        self.extract_from_bucket(b, p);
        Some(k)
    }

    /// implementation.hpp 1298-1306 `begin()`: the bucket and node of the first element
    fn begin_node(&self) -> Option<(usize, usize)> {
        if self.size == 0 {
            return None;
        }
        let b = self.buckets.begin();
        Some((b, self.buckets.heads[b]))
    }

    /// `*begin()`'s key
    pub fn first_key(&self) -> Option<K> {
        self.begin_node().map(|(_, p)| self.keys[p])
    }

    /// the nodes in the order of `begin()` .. `end()` (implementation.hpp 1048-1054
    /// `iterator::increment`)
    fn nodes_in_order(&self) -> Vec<usize> {
        let mut out = Vec::with_capacity(self.size);
        let Some((mut b, mut p)) = self.begin_node() else { return out };
        loop {
            out.push(p);
            p = self.next[p];
            while p == NIL {
                b = self.buckets.increment(b);
                if b == self.buckets.size {
                    return out;
                }
                p = self.buckets.heads[b];
            }
        }
    }

    /// the keys in the order of iteration
    pub fn keys_in_order(&self) -> Vec<K> {
        self.nodes_in_order().into_iter().map(|p| self.keys[p]).collect()
    }

    /// `(key, value)` in the order of iteration
    pub fn iter(&self) -> impl Iterator<Item = (K, &V)> + '_ {
        self.nodes_in_order().into_iter().map(move |p| (self.keys[p], self.values[p].as_ref().unwrap()))
    }
}

/// `boost::unordered_set<K, boost::hash<K>>` (Boost 1.90): the map with no value
#[derive(Debug, Clone)]
pub struct Boost_unordered_set<K> {
    map: Boost_unordered_map<K, ()>,
}

impl<K: Boost_hash + Eq + Copy> Default for Boost_unordered_set<K> {
    fn default() -> Self {
        Self::new()
    }
}

impl<K: Boost_hash + Eq + Copy> Boost_unordered_set<K> {
    pub fn new() -> Self {
        Self { map: Boost_unordered_map::new() }
    }
    pub fn len(&self) -> usize {
        self.map.len()
    }
    pub fn is_empty(&self) -> bool {
        self.map.is_empty()
    }
    pub fn bucket_count(&self) -> usize {
        self.map.bucket_count()
    }
    /// `insert(k).second`
    pub fn insert(&mut self, k: K) -> bool {
        self.map.insert(k, ()).1
    }
    /// `count(k)`
    pub fn contains(&self, k: &K) -> bool {
        self.map.contains_key(k)
    }
    /// `erase(k)`
    pub fn erase(&mut self, k: &K) -> usize {
        self.map.erase(k)
    }
    /// `erase(begin())`
    pub fn erase_begin(&mut self) -> Option<K> {
        self.map.erase_begin()
    }
    /// `*begin()`
    pub fn first(&self) -> Option<K> {
        self.map.first_key()
    }
    /// the elements in the order of iteration
    pub fn in_order(&self) -> Vec<K> {
        self.map.keys_in_order()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn small_table_iterates_by_bucket_then_front_inserted_first() {
        // 13 buckets: 1 and 14 share bucket 1, the later one comes first
        let mut s = Boost_unordered_set::<usize>::new();
        for k in [5usize, 1, 14, 0] {
            s.insert(k);
        }
        assert_eq!(s.bucket_count(), 13);
        assert_eq!(s.in_order(), vec![0, 14, 1, 5]);
        assert_eq!(s.erase_begin(), Some(0));
        assert_eq!(s.first(), Some(14));
    }
}
