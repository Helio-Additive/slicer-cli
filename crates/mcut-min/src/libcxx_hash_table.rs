//! libc++'s `std::unordered_set` / `std::unordered_map` (`__hash_table`), as far as their order of
//! iteration goes, for any key with its `std::hash` given as a function: the nodes are one singly
//! linked list, each bucket points at the node before its first node, each node keeps its full
//! hash. mcut's CDT iterates such containers (frontend.cpp reads `triangulator_t::fixedEdges` in
//! iteration order), so the order is part of the result. Not mcut code: the containers mcut uses,
//! as the engine's libc++ implements them (the integer-keyed precedent is cgal-min's
//! libcxx_unordered_map.rs).

const NIL: usize = usize::MAX;

/// `std::unordered_map<K, V, Hash>` of libc++ (`std::unordered_set<K>` is `V = ()`)
#[derive(Debug, Clone)]
pub struct libcxx_hash_table<K, V> {
    /// node 0 is the node before the first (`__p1_`); its key and value are not read
    keys: Vec<Option<K>>,
    hashes: Vec<usize>,
    values: Vec<Option<V>>,
    next: Vec<usize>,
    /// `__bucket_list_`: for each bucket the node before its first node, or `NIL`
    buckets: Vec<usize>,
    size: usize,
    hasher: fn(&K) -> usize,
}

/// `__constrain_hash(h, bc)`
fn constrain_hash(h: usize, bc: usize) -> usize {
    if bc & (bc.wrapping_sub(1)) == 0 {
        h & (bc - 1)
    } else if h < bc {
        h
    } else {
        h % bc
    }
}

/// `__next_prime(n)`: the smallest prime not below `n`
fn next_prime(n: usize) -> usize {
    let mut p = n.max(2);
    loop {
        let mut is_prime = true;
        let mut d = 2usize;
        while d * d <= p {
            if p % d == 0 {
                is_prime = false;
                break;
            }
            d += 1;
        }
        if is_prime {
            return p;
        }
        p += 1;
    }
}

impl<K: PartialEq + Clone, V: Default + Clone> libcxx_hash_table<K, V> {
    /// the default constructor (no bucket)
    pub fn new(hasher: fn(&K) -> usize) -> Self {
        libcxx_hash_table { keys: vec![None], hashes: vec![0], values: vec![None], next: vec![NIL], buckets: Vec::new(), size: 0, hasher }
    }

    /// `reserve(n)` = `rehash(ceil(n / max_load_factor()))` with the max load factor 1
    pub fn reserve(&mut self, n: usize) {
        self.rehash(n);
    }

    /// `bucket_count()`
    pub fn bucket_count(&self) -> usize {
        self.buckets.len()
    }

    /// `__hash_table::__rehash<true>(n)`: grow to `n` (a prime unless a power of two), or shrink
    /// to no fewer buckets than the size needs (inserts only grow; `reserve` can shrink)
    fn rehash(&mut self, mut n: usize) {
        if n == 1 {
            n = 2;
        } else if n & (n.wrapping_sub(1)) != 0 {
            n = next_prime(n);
        }
        let bc = self.buckets.len();
        if n > bc {
            self.do_rehash(n);
        } else if n < bc {
            // ceil(float(size()) / max_load_factor()) with the max load factor 1
            let need = (self.size as f32).ceil() as usize;
            let is_hash_power2 = bc > 2 && bc & (bc - 1) == 0;
            let m = if is_hash_power2 {
                if need < 2 {
                    need
                } else {
                    1usize << (usize::BITS - (need - 1).leading_zeros())
                }
            } else if need == 0 {
                0 // __next_prime(0) is 0 (libc++'s small primes start at 0)
            } else {
                next_prime(need)
            };
            n = n.max(m);
            if n < bc {
                self.do_rehash(n);
            }
        }
    }

    /// `__hash_table::__do_rehash<true>(nbc)`
    fn do_rehash(&mut self, nbc: usize) {
        self.buckets = vec![NIL; nbc];
        if nbc == 0 {
            return; // the bucket list freed
        }
        let mut pp = 0usize;
        let mut cp = self.next[pp];
        if cp != NIL {
            let mut chash = constrain_hash(self.hashes[cp], nbc);
            self.buckets[chash] = pp;
            let mut phash = chash;
            pp = cp;
            cp = self.next[cp];
            while cp != NIL {
                chash = constrain_hash(self.hashes[cp], nbc);
                if chash == phash {
                    pp = cp;
                } else if self.buckets[chash] == NIL {
                    self.buckets[chash] = pp;
                    pp = cp;
                    phash = chash;
                } else {
                    let np = cp;
                    self.next[pp] = self.next[np];
                    self.next[np] = self.next[self.buckets[chash]];
                    let b = self.buckets[chash];
                    self.next[b] = cp;
                }
                cp = self.next[pp];
            }
        }
    }

    /// `find(k)`: the node of the key, or `NIL`
    fn find_node(&self, k: &K) -> usize {
        let hash = (self.hasher)(k);
        let bc = self.buckets.len();
        if bc != 0 {
            let chash = constrain_hash(hash, bc);
            let mut nd = self.buckets[chash];
            if nd != NIL {
                nd = self.next[nd];
                while nd != NIL && (self.hashes[nd] == hash || constrain_hash(self.hashes[nd], bc) == chash) {
                    if self.hashes[nd] == hash && self.keys[nd].as_ref() == Some(k) {
                        return nd;
                    }
                    nd = self.next[nd];
                }
            }
        }
        NIL
    }

    /// `count(k)`
    pub fn count(&self, k: &K) -> usize {
        (self.find_node(k) != NIL) as usize
    }

    /// `find(k) != end()` with the value
    pub fn get(&self, k: &K) -> Option<&V> {
        let nd = self.find_node(k);
        if nd == NIL {
            None
        } else {
            self.values[nd].as_ref()
        }
    }

    /// `size()`
    pub fn len(&self) -> usize {
        self.size
    }

    /// `empty()`
    pub fn is_empty(&self) -> bool {
        self.size == 0
    }

    fn new_node(&mut self, k: K, hash: usize, v: V) -> usize {
        let nd = self.keys.len();
        self.keys.push(Some(k));
        self.hashes.push(hash);
        self.values.push(Some(v));
        self.next.push(NIL);
        nd
    }

    /// `__emplace_unique_key_args`: inserts `(k, v)` unless the key is there; the node and whether
    /// it was inserted
    fn emplace_unique(&mut self, k: &K, v: V) -> (usize, bool) {
        let found = self.find_node(k);
        if found != NIL {
            return (found, false);
        }
        let hash = (self.hasher)(k);
        let mut bc = self.buckets.len();
        // if (size() + 1 > __bc * max_load_factor() || __bc == 0)
        if (self.size + 1) as f32 > bc as f32 * 1.0f32 || bc == 0 {
            let is_hash_power2 = bc > 2 && (bc & (bc - 1)) == 0;
            let a = 2 * bc + (!is_hash_power2) as usize;
            let b = ((self.size + 1) as f32 / 1.0f32).ceil() as usize;
            self.rehash(a.max(b));
            bc = self.buckets.len();
        }
        let chash = constrain_hash(hash, bc);
        let nd = self.new_node(k.clone(), hash, v);
        let pn = self.buckets[chash];
        if pn == NIL {
            let pn = 0usize;
            self.next[nd] = self.next[pn];
            self.next[pn] = nd;
            // fix up __bucket_list_
            self.buckets[chash] = pn;
            if self.next[nd] != NIL {
                let nh = constrain_hash(self.hashes[self.next[nd]], bc);
                self.buckets[nh] = nd;
            }
        } else {
            self.next[nd] = self.next[pn];
            self.next[pn] = nd;
        }
        self.size += 1;
        (nd, true)
    }

    /// `insert(k)` of the set / `insert({k, v})` of the map: whether it was inserted
    pub fn insert(&mut self, k: &K, v: V) -> bool {
        self.emplace_unique(k, v).1
    }

    /// `operator[](k)`: the value of the key, added with the default value when it is not there
    pub fn entry(&mut self, k: &K) -> &mut V {
        let (nd, _) = self.emplace_unique(k, V::default());
        self.values[nd].as_mut().expect("a node with a value")
    }

    /// `clear()`: every node is freed, the bucket count kept and every bucket emptied
    pub fn clear(&mut self) {
        let bc = self.buckets.len();
        self.keys = vec![None];
        self.hashes = vec![0];
        self.values = vec![None];
        self.next = vec![NIL];
        self.buckets = vec![NIL; bc];
        self.size = 0;
    }

    /// `find(k)->second` for writing: the value of the key when it is there (no insertion)
    pub fn get_mut(&mut self, k: &K) -> Option<&mut V> {
        let nd = self.find_node(k);
        if nd == NIL {
            None
        } else {
            self.values[nd].as_mut()
        }
    }

    /// `erase(k)` (`__hash_table::remove`): whether a node was removed
    pub fn erase(&mut self, k: &K) -> bool {
        let cn = self.find_node(k);
        if cn == NIL {
            return false;
        }
        let bc = self.buckets.len();
        let chash = constrain_hash(self.hashes[cn], bc);
        // find previous node
        let mut pn = self.buckets[chash];
        while self.next[pn] != cn {
            pn = self.next[pn];
        }
        // Fix up __bucket_list_
        if (pn == 0 || constrain_hash(self.hashes[pn], bc) != chash) && (self.next[cn] == NIL || constrain_hash(self.hashes[self.next[cn]], bc) != chash) {
            self.buckets[chash] = NIL;
        }
        if self.next[cn] != NIL {
            let nhash = constrain_hash(self.hashes[self.next[cn]], bc);
            if nhash != chash {
                self.buckets[nhash] = pn;
            }
        }
        // remove __cn
        self.next[pn] = self.next[cn];
        self.next[cn] = NIL;
        self.keys[cn] = None;
        self.values[cn] = None;
        self.size -= 1;
        true
    }

    /// `__node_insert_multi(nd)` for a key not yet in the table: the node goes after the last node
    /// of its bucket's run (`__node_insert_multi_prepare` walks to the end when no equal key is
    /// found), or at the front of the list for an empty bucket
    fn node_insert_multi(&mut self, k: K, hash: usize, v: V) {
        let mut bc = self.buckets.len();
        if (self.size + 1) as f32 > bc as f32 * 1.0f32 || bc == 0 {
            let is_hash_power2 = bc > 2 && (bc & (bc - 1)) == 0;
            let a = 2 * bc + (!is_hash_power2) as usize;
            let b = ((self.size + 1) as f32 / 1.0f32).ceil() as usize;
            self.rehash(a.max(b));
            bc = self.buckets.len();
        }
        let chash = constrain_hash(hash, bc);
        let mut pn = self.buckets[chash];
        if pn != NIL {
            let mut found = false;
            while self.next[pn] != NIL && constrain_hash(self.hashes[self.next[pn]], bc) == chash {
                let nx = self.next[pn];
                let eq = self.hashes[nx] == hash && self.keys[nx].as_ref() == Some(&k);
                if found != eq {
                    if !found {
                        found = true;
                    } else {
                        break;
                    }
                }
                pn = nx;
            }
        }
        let nd = self.new_node(k, hash, v);
        // __node_insert_multi_perform
        if pn == NIL {
            self.next[nd] = self.next[0];
            self.next[0] = nd;
            self.buckets[chash] = 0;
            if self.next[nd] != NIL {
                let nh = constrain_hash(self.hashes[self.next[nd]], bc);
                self.buckets[nh] = nd;
            }
        } else {
            self.next[nd] = self.next[pn];
            self.next[pn] = nd;
            if self.next[nd] != NIL {
                let nh = constrain_hash(self.hashes[self.next[nd]], bc);
                if nh != chash {
                    self.buckets[nh] = nd;
                }
            }
        }
        self.size += 1;
    }

    /// copy assignment `*this = u` (`__hash_table::operator=(const&)` -> `__assign_multi(u.begin(),
    /// u.end())`): the buckets are kept (all emptied) and `u`'s elements inserted in `u`'s order
    /// as a multi-insert does (a reused node is inserted the same way as a new one)
    pub fn assign_from(&mut self, u: &libcxx_hash_table<K, V>) {
        let bc = self.buckets.len();
        let items = u.items();
        self.keys = vec![None];
        self.hashes = vec![0];
        self.values = vec![None];
        self.next = vec![NIL];
        self.buckets = vec![NIL; bc];
        self.size = 0;
        self.hasher = u.hasher;
        for (k, v) in items {
            let h = (self.hasher)(&k);
            self.node_insert_multi(k, h, v);
        }
    }


    /// the copy constructor (`unordered_set(const unordered_set&)` / `unordered_map(const
    /// unordered_map&)`): an empty table rehashed to `u`'s bucket count, then `u`'s elements
    /// inserted uniquely in `u`'s order (so the copy's order can differ from `u`'s)
    pub fn copy_construct(u: &libcxx_hash_table<K, V>) -> Self {
        let mut t = Self::new(u.hasher);
        let bc = u.bucket_count();
        if bc > 0 {
            t.rehash(bc);
        }
        for (k, v) in u.items() {
            t.insert(&k, v);
        }
        t
    }

    /// The keys from `begin()` to `end()`
    pub fn keys(&self) -> Vec<K> {
        let mut out = Vec::with_capacity(self.size);
        let mut nd = self.next[0];
        while nd != NIL {
            out.push(self.keys[nd].clone().expect("a live node"));
            nd = self.next[nd];
        }
        out
    }

    /// The pairs from `begin()` to `end()`
    pub fn items(&self) -> Vec<(K, V)> {
        let mut out = Vec::with_capacity(self.size);
        let mut nd = self.next[0];
        while nd != NIL {
            out.push((self.keys[nd].clone().expect("a live node"), self.values[nd].clone().expect("a node with a value")));
            nd = self.next[nd];
        }
        out
    }
}
