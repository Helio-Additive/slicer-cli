//! CGAL/Compact_container.h (CGAL 5.4): the container `Triangulation_data_structure_2` keeps its
//! faces and vertices in. Which slot an insertion takes, and so the order `finite_face_handles()`
//! and every other iterator visit the elements in, is decided here: blocks of growing size
//! (`Addition_size_policy<14, 16>`, Compact_container.h:87-119), iterated block after block, each
//! from its first slot to its last; a LIFO free list (`put_on_free_list`, 596-600) that a new block
//! fills so that its slots are taken in address order (773-779).
//!
//! A handle is the slot's position counted over the blocks in their order (the boundary slots of
//! each block, which never hold an element, are not counted): increasing positions are the
//! iteration order.

/// Compact_container.h:212-700, `class Compact_container<T>` with the default increment policy
#[derive(Debug, Clone)]
pub struct Compact_container<T> {
    slots: Vec<Option<T>>,
    /// the free list, its head last
    free_list: Vec<usize>,
    /// Compact_container.h:696, `block_size` (the size of the next block)
    block_size: usize,
    /// `all_items`: the first position and the size of each block
    blocks: Vec<(usize, usize)>,
    size_: usize,
}

/// Compact_container.h:87, `CGAL_INIT_COMPACT_CONTAINER_BLOCK_SIZE`
pub const CGAL_INIT_COMPACT_CONTAINER_BLOCK_SIZE: usize = 14;
/// Compact_container.h:88, `CGAL_INCREMENT_COMPACT_CONTAINER_BLOCK_SIZE`
pub const CGAL_INCREMENT_COMPACT_CONTAINER_BLOCK_SIZE: usize = 16;

/// Dereferencing a handle (`*h`).
impl<T> std::ops::Index<usize> for Compact_container<T> {
    type Output = T;
    fn index(&self, x: usize) -> &T {
        self.get(x)
    }
}

impl<T> std::ops::IndexMut<usize> for Compact_container<T> {
    fn index_mut(&mut self, x: usize) -> &mut T {
        self.get_mut(x)
    }
}

impl<T> Default for Compact_container<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T> Compact_container<T> {
    /// `Compact_container()`
    pub fn new() -> Self {
        Compact_container { slots: Vec::new(), free_list: Vec::new(), block_size: CGAL_INIT_COMPACT_CONTAINER_BLOCK_SIZE, blocks: Vec::new(), size_: 0 }
    }

    /// Compact_container.h:764-795, `allocate_new_block()`: `block_size` new slots put on the free
    /// list from the last to the first, so that the first is taken first; then
    /// `Addition_size_policy::increase_size` (96-97): `block_size += 16`.
    fn allocate_new_block(&mut self) {
        let base = self.slots.len();
        self.blocks.push((base, self.block_size));
        self.slots.extend((0..self.block_size).map(|_| None));
        for i in (0..self.block_size).rev() {
            // put_on_free_list(new_block + i)
            self.free_list.push(base + i);
        }
        self.block_size += CGAL_INCREMENT_COMPACT_CONTAINER_BLOCK_SIZE;
    }

    /// Compact_container.h:392-404, `insert(const T& t)`: the head of the free list (a new block
    /// first when the list is empty).
    pub fn insert(&mut self, t: T) -> usize {
        if self.free_list.is_empty() {
            self.allocate_new_block();
        }
        let ret = self.free_list.pop().expect("a free slot");
        debug_assert!(self.slots[ret].is_none());
        self.slots[ret] = Some(t);
        self.size_ += 1;
        ret
    }

    /// Compact_container.h:420-431, `erase(iterator x)`: the slot goes to the head of the free list.
    pub fn erase(&mut self, x: usize) {
        assert!(self.slots[x].is_some(), "erase of a free slot");
        self.slots[x] = None;
        // put_on_free_list(&*x)
        self.free_list.push(x);
        self.size_ -= 1;
    }

    /// `size()`
    pub fn size(&self) -> usize {
        self.size_
    }

    /// `capacity()`: the slots of every block
    pub fn capacity(&self) -> usize {
        self.slots.len()
    }

    /// `empty()`
    pub fn empty(&self) -> bool {
        self.size_ == 0
    }

    /// The element in slot `x` (dereferencing a handle).
    pub fn get(&self, x: usize) -> &T {
        self.slots[x].as_ref().expect("a used slot")
    }

    /// The element in slot `x`, mutable.
    pub fn get_mut(&mut self, x: usize) -> &mut T {
        self.slots[x].as_mut().expect("a used slot")
    }

    /// Whether slot `x` holds an element (`type(x) == USED`).
    pub fn is_used(&self, x: usize) -> bool {
        x < self.slots.len() && self.slots[x].is_some()
    }

    /// `begin()` .. `end()`: the used slots, block after block, in address order within a block
    /// (Compact_container.h's iterator skips the FREE slots and jumps the BLOCK_BOUNDARY ones).
    pub fn iter(&self) -> impl Iterator<Item = usize> + '_ {
        self.slots.iter().enumerate().filter(|(_, s)| s.is_some()).map(|(i, _)| i)
    }

    /// `all_items`: (first position, size) of each block, in allocation order.
    pub fn blocks(&self) -> &[(usize, usize)] {
        &self.blocks
    }

    /// The block (in allocation order) that slot `x` lies in
    pub fn block_index(&self, x: usize) -> usize {
        self.blocks.partition_point(|&(first, _)| first <= x) - 1
    }
}
