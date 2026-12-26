//! CGAL/Union_find.h (CGAL 5.4): `CGAL::Union_find<T>`, a union-find of values with union by size
//! and path compression, as `PMP::stitch_borders` uses it to merge the vertices of stitched
//! halfedges. The nodes C++ allocates one by one are the elements of an arena here; a `handle` is
//! the position of its node.

/// Union_find.h:88-97 `struct Union_find_struct`: the parent (`up`, null for a root), the size of
/// the set (meaningful at a root) and the value. `next` (the list `begin()` walks) is not kept:
/// nothing the crate ports iterates a `Union_find`.
#[derive(Debug, Clone)]
struct Union_find_struct<T> {
    up: Option<usize>,
    size: usize,
    value: T,
}

/// `Union_find<T>::handle`: the node of a value.
pub type Handle = usize;

/// Union_find.h:87-209 `class Union_find<T, A>`
#[derive(Debug, Clone)]
pub struct Union_find<T> {
    nodes: Vec<Union_find_struct<T>>,
    sets: usize,
}

impl<T: Clone> Default for Union_find<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Clone> Union_find<T> {
    /// Union_find.h:149 `Union_find()`
    pub fn new() -> Self {
        Union_find { nodes: Vec::new(), sets: 0 }
    }

    /// Union_find.h:131-142 `find(pointer p)`: the root, with path compression
    fn find_ptr(&mut self, p: usize) -> usize {
        let mut r = p;
        while let Some(u) = self.nodes[r].up {
            r = u; // now r is the root;
        }
        let mut p = p;
        while let Some(u) = self.nodes[p].up {
            self.nodes[p].up = Some(r); // path compression: assign root r as new parent
            p = u;
        }
        r
    }

    /// Union_find.h:154 `number_of_sets()`
    pub fn number_of_sets(&self) -> usize {
        self.sets
    }

    /// Union_find.h:157 `size()`: the number of values
    pub fn size(&self) -> usize {
        self.nodes.len()
    }

    /// Union_find.h:212-220 `make_set(const T& x)`: a new set holding `x` alone
    pub fn make_set(&mut self, x: T) -> Handle {
        self.nodes.push(Union_find_struct { up: None, size: 1, value: x });
        self.sets += 1;
        self.nodes.len() - 1
    }

    /// Union_find.h:185 `find(handle p)`: the handle of the root of `p`'s set
    pub fn find(&mut self, p: Handle) -> Handle {
        self.find_ptr(p)
    }

    /// `*handle`: the value of a node
    pub fn value(&self, p: Handle) -> T {
        self.nodes[p].value.clone()
    }

    /// Union_find.h:234-247 `unify_sets(handle p, handle q)`: the root of the smaller set (of `p`'s
    /// when both have the same size) is linked below the other root
    pub fn unify_sets(&mut self, p: Handle, q: Handle) {
        let mut pit = self.find_ptr(p);
        let mut qit = self.find_ptr(q);
        if pit == qit {
            return;
        }
        let sp = self.nodes[pit].size;
        let sq = self.nodes[qit].size;
        if sp > sq {
            std::mem::swap(&mut pit, &mut qit); // now sp <= sq
        }
        self.nodes[pit].up = Some(qit); // linking roots
        self.nodes[qit].size += self.nodes[pit].size; // updating size
        self.sets -= 1;
    }

    /// Union_find.h:198-200 `same_set(p, q)`
    pub fn same_set(&mut self, p: Handle, q: Handle) -> bool {
        self.find(p) == self.find(q)
    }

    /// Union_find.h:222-232 `clear()`
    pub fn clear(&mut self) {
        self.nodes.clear();
        self.sets = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn union_by_size_keeps_the_larger_root() {
        let mut uf: Union_find<u32> = Union_find::new();
        let a = uf.make_set(1);
        let b = uf.make_set(2);
        let c = uf.make_set(3);
        // equal sizes: p's root goes below q's
        uf.unify_sets(a, b);
        let r = uf.find(a);
        assert_eq!(uf.value(r), 2);
        // {1,2} is larger than {3}: 3 goes below 2 whatever the order
        uf.unify_sets(c, b);
        let r = uf.find(c);
        assert_eq!(uf.value(r), 2);
        assert_eq!(uf.number_of_sets(), 1);
    }
}
