//! `std::unordered_map<std::size_t, V>` of libc++ (the pin's standard library), as far as the
//! order of iteration goes, for the CGAL code that iterates one (repair_polygon_soup.h's
//! `Duplicate_collector`, 734-753). The same port as the engine crate's
//! texture_to_color/color_utils.rs `LibcxxUnorderedMap` (libc++ `__hash_table`), which cannot be
//! used from this crate.

/// `std::unordered_map<std::size_t, V>` of libc++, as far as the order of iteration goes: the
/// nodes are one singly linked list, a bucket points at the node before its first one, the hash
/// of a `std::size_t` is the value itself (`__hash_table` of libc++). `std::unordered_set` is the
/// map with `V = ()`.
#[derive(Debug, Clone)]
pub struct LibcxxUnorderedMap<V> {
    /// node 0 is the node before the first (`__p1_`); its key is not read
    keys: Vec<usize>,
    values: Vec<Option<V>>,
    next: Vec<usize>,
    /// `__bucket_list_`: for each bucket the node before its first node, or `NIL`
    buckets: Vec<usize>,
    size: usize,
}

const NIL: usize = usize::MAX;

impl<V: Default> Default for LibcxxUnorderedMap<V> {
    fn default() -> Self {
        Self::new()
    }
}

impl<V: Default> LibcxxUnorderedMap<V> {
    pub fn new() -> Self {
        LibcxxUnorderedMap { keys: vec![0], values: vec![None], next: vec![NIL], buckets: Vec::new(), size: 0 }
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

    /// `__next_prime`: the smallest prime not below `n`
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

    /// `__hash_table::__rehash<true>(n)`, the growing branch (the only one an insertion takes)
    fn rehash(&mut self, mut n: usize) {
        if n == 1 {
            n = 2;
        } else if n & (n - 1) != 0 {
            n = Self::next_prime(n);
        }
        let bc = self.buckets.len();
        if n > bc {
            self.do_rehash(n);
        }
    }

    /// `__hash_table::__do_rehash<true>(nbc)`
    fn do_rehash(&mut self, nbc: usize) {
        self.buckets = vec![NIL; nbc];
        let mut pp = 0usize;
        let mut cp = self.next[pp];
        if cp != NIL {
            let mut chash = Self::constrain_hash(self.keys[cp], nbc);
            self.buckets[chash] = pp;
            let mut phash = chash;
            pp = cp;
            cp = self.next[cp];
            while cp != NIL {
                chash = Self::constrain_hash(self.keys[cp], nbc);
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
    fn find_node(&self, k: usize) -> usize {
        let bc = self.buckets.len();
        if bc != 0 {
            let chash = Self::constrain_hash(k, bc);
            let mut nd = self.buckets[chash];
            if nd != NIL {
                nd = self.next[nd];
                while nd != NIL && (self.keys[nd] == k || Self::constrain_hash(self.keys[nd], bc) == chash) {
                    if self.keys[nd] == k {
                        return nd;
                    }
                    nd = self.next[nd];
                }
            }
        }
        NIL
    }

    /// `count(k)`
    pub fn count(&self, k: usize) -> usize {
        (self.find_node(k) != NIL) as usize
    }

    /// `size()`
    pub fn len(&self) -> usize {
        self.size
    }

    /// `empty()`
    pub fn is_empty(&self) -> bool {
        self.size == 0
    }

    /// `operator[](k)` (`__emplace_unique_key_args`): the value of the key, added with the default
    /// value when it is not there
    pub fn entry(&mut self, k: usize) -> &mut V {
        let found = self.find_node(k);
        if found != NIL {
            return self.values[found].as_mut().expect("a node with a value");
        }
        let mut bc = self.buckets.len();
        // if (size() + 1 > __bc * max_load_factor() || __bc == 0)
        if (self.size + 1) as f32 > bc as f32 * 1.0f32 || bc == 0 {
            let is_hash_power2 = bc > 2 && (bc & (bc - 1)) == 0;
            let a = 2 * bc + (!is_hash_power2) as usize;
            let b = ((self.size + 1) as f32 / 1.0f32).ceil() as usize;
            self.rehash(a.max(b));
            bc = self.buckets.len();
        }
        let chash = Self::constrain_hash(k, bc);
        let nd = self.keys.len();
        self.keys.push(k);
        self.values.push(Some(V::default()));
        self.next.push(NIL);
        let pn = self.buckets[chash];
        if pn == NIL {
            let pn = 0usize;
            self.next[nd] = self.next[pn];
            self.next[pn] = nd;
            // fix up __bucket_list_
            self.buckets[chash] = pn;
            if self.next[nd] != NIL {
                let nh = Self::constrain_hash(self.keys[self.next[nd]], bc);
                self.buckets[nh] = nd;
            }
        } else {
            self.next[nd] = self.next[pn];
            self.next[pn] = nd;
        }
        self.size += 1;
        self.values[nd].as_mut().expect("a node with a value")
    }

    /// `insert(k)` of the set: nothing happens when the key is there
    pub fn insert(&mut self, k: usize) {
        self.entry(k);
    }

    /// `erase(k)` (`__hash_table::remove`)
    pub fn erase(&mut self, k: usize) {
        let cn = self.find_node(k);
        if cn == NIL {
            return;
        }
        let bc = self.buckets.len();
        let chash = Self::constrain_hash(self.keys[cn], bc);
        // find previous node
        let mut pn = self.buckets[chash];
        while self.next[pn] != cn {
            pn = self.next[pn];
        }
        // Fix up __bucket_list_
        if pn == 0 || Self::constrain_hash(self.keys[pn], bc) != chash {
            if self.next[cn] == NIL || Self::constrain_hash(self.keys[self.next[cn]], bc) != chash {
                self.buckets[chash] = NIL;
            }
        }
        if self.next[cn] != NIL {
            let nhash = Self::constrain_hash(self.keys[self.next[cn]], bc);
            if nhash != chash {
                self.buckets[nhash] = pn;
            }
        }
        // remove __cn
        self.next[pn] = self.next[cn];
        self.next[cn] = NIL;
        self.values[cn] = None;
        self.size -= 1;
    }

    /// The keys from `begin()` to `end()`
    pub fn keys(&self) -> Vec<usize> {
        let mut out = Vec::with_capacity(self.size);
        let mut nd = self.next[0];
        while nd != NIL {
            out.push(self.keys[nd]);
            nd = self.next[nd];
        }
        out
    }
}

impl<V: Default + Clone> LibcxxUnorderedMap<V> {
    /// The pairs from `begin()` to `end()`
    pub fn items(&self) -> Vec<(usize, V)> {
        let mut out = Vec::with_capacity(self.size);
        let mut nd = self.next[0];
        while nd != NIL {
            out.push((self.keys[nd], self.values[nd].clone().expect("a node with a value")));
            nd = self.next[nd];
        }
        out
    }
}
