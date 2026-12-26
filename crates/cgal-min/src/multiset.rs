//! `CGAL::Multiset` (Multiset.h, CGAL 5.4): the red-black tree the surface sweep keeps its status
//! line in, with the members the sweep calls: `insert_before(position, object)` (no comparison),
//! `erase(iterator)`, `find_lower(key, comp)` (`_bound`), `begin()`, `end()` and the iterator steps.
//!
//! The tree's shape matters: `find_lower` walks from the root (Multiset.h 1317-1380) and stops at
//! the first decided node, so on a sequence that is not sorted with respect to the key (the sweep
//! can leave a stale entry in its status line) the answer depends on which nodes it visits. The
//! nodes live in an arena; index 0 is `beginNode` (DUMMY_BEGIN) and 1 is `endNode` (DUMMY_END), as
//! the pin links them into the tree. An iterator is a node index, `None` for `end()`.

use crate::r#enum::{Comparison_result, EQUAL, SMALLER};

/// A position: a node index, or `None` for `end()`.
pub type Iter = Option<usize>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Node_color {
    RED,
    BLACK,
    DUMMY_BEGIN,
    DUMMY_END,
}

#[derive(Debug, Clone)]
struct Node<T> {
    object: Option<T>,
    color: Node_color,
    parent_p: Option<usize>,
    left_p: Option<usize>,
    right_p: Option<usize>,
}

const BEGIN: usize = 0;
const END: usize = 1;

/// `Multiset<T, Compare>`.
#[derive(Debug, Clone)]
pub struct Multiset<T> {
    nodes: Vec<Node<T>>,
    root_p: Option<usize>,
    i_size: usize,
}

impl<T: Clone> Default for Multiset<T> {
    fn default() -> Self {
        Multiset::new()
    }
}

impl<T: Clone> Multiset<T> {
    /// Multiset.h 1506-1518, `Multiset()`.
    pub fn new() -> Multiset<T> {
        let dummy = |c| Node { object: None, color: c, parent_p: None, left_p: None, right_p: None };
        Multiset { nodes: vec![dummy(Node_color::DUMMY_BEGIN), dummy(Node_color::DUMMY_END)], root_p: None, i_size: 0 }
    }

    fn is_valid_node(&self, n: Option<usize>) -> bool {
        // _is_valid (1261-1264): nodeP != nullptr && (color == BLACK || color == RED)
        match n {
            Some(i) => matches!(self.nodes[i].color, Node_color::RED | Node_color::BLACK),
            None => false,
        }
    }

    fn is_red(&self, n: Option<usize>) -> bool {
        n.map_or(false, |i| self.nodes[i].color == Node_color::RED)
    }

    fn is_black(&self, n: Option<usize>) -> bool {
        n.map_or(true, |i| self.nodes[i].color != Node_color::RED)
    }

    fn to_iter(&self, n: Option<usize>) -> Iter {
        match n {
            Some(END) | None => None,
            Some(i) => Some(i),
        }
    }

    /// Multiset.h 203-232, `Node::successor()`.
    fn successor(&self, i: usize) -> Option<usize> {
        if let Some(r) = self.nodes[i].right_p {
            let mut succ = r;
            while let Some(l) = self.nodes[succ].left_p {
                succ = l;
            }
            Some(succ)
        } else {
            let mut prev = i;
            let mut succ = self.nodes[i].parent_p;
            while let Some(s) = succ {
                if self.nodes[s].right_p != Some(prev) {
                    break;
                }
                prev = s;
                succ = self.nodes[s].parent_p;
            }
            succ
        }
    }

    /// Multiset.h 168-197, `Node::predecessor()`.
    fn predecessor(&self, i: usize) -> Option<usize> {
        if let Some(l) = self.nodes[i].left_p {
            let mut pred = l;
            while let Some(r) = self.nodes[pred].right_p {
                pred = r;
            }
            Some(pred)
        } else {
            let mut prev = i;
            let mut pred = self.nodes[i].parent_p;
            while let Some(p) = pred {
                if self.nodes[p].left_p != Some(prev) {
                    break;
                }
                prev = p;
                pred = self.nodes[p].parent_p;
            }
            pred
        }
    }

    /// Multiset.h 1737-1744, `begin()`.
    pub fn begin(&self) -> Iter {
        self.to_iter(self.nodes[BEGIN].parent_p)
    }

    /// Multiset.h 1750-1754, `end()`.
    pub fn end(&self) -> Iter {
        None
    }

    /// `size()`.
    pub fn size(&self) -> usize {
        self.i_size
    }

    /// `empty()`.
    pub fn empty(&self) -> bool {
        self.root_p.is_none()
    }

    /// `*it`.
    pub fn get(&self, it: Iter) -> &T {
        self.nodes[it.expect("dereference of end()")].object.as_ref().expect("a valid node")
    }

    /// `++it`.
    pub fn next(&self, it: Iter) -> Iter {
        let s = self.successor(it.expect("increment of end()"));
        self.to_iter(s)
    }

    /// `--it` (`--end()` is the last element; `--begin()` is not taken).
    pub fn prev(&self, it: Iter) -> Iter {
        let p = self.predecessor(it.unwrap_or(END));
        match p {
            Some(BEGIN) | None => None,
            Some(i) => Some(i),
        }
    }

    fn allocate_node(&mut self, object: T, color: Node_color) -> usize {
        self.nodes.push(Node { object: Some(object), color, parent_p: None, left_p: None, right_p: None });
        self.nodes.len() - 1
    }

    fn sub_minimum(&self, n: usize) -> usize {
        // Multiset.h 3552-3563
        let mut min = n;
        while self.is_valid_node(self.nodes[min].left_p) {
            min = self.nodes[min].left_p.unwrap();
        }
        min
    }

    fn sub_maximum(&self, n: usize) -> usize {
        // Multiset.h 3568-3579
        let mut max = n;
        while self.is_valid_node(self.nodes[max].right_p) {
            max = self.nodes[max].right_p.unwrap();
        }
        max
    }

    /// Multiset.h 2127-2196, `insert_before(position, object)`.
    pub fn insert_before(&mut self, position: Iter, object: T) -> usize {
        // if (nodeP == &endNode) nodeP = nullptr;
        let node_p = position;

        if self.root_p.is_none() {
            let r = self.allocate_node(object, Node_color::BLACK);
            self.root_p = Some(r);
            self.i_size = 1;
            self.nodes[BEGIN].parent_p = Some(r);
            self.nodes[r].left_p = Some(BEGIN);
            self.nodes[END].parent_p = Some(r);
            self.nodes[r].right_p = Some(END);
            return r;
        }

        let parent_p;
        let new_node_p = self.allocate_node(object, Node_color::RED);

        match node_p {
            None => {
                // Insert the new node as the right child of the maximum.
                parent_p = self.nodes[END].parent_p.expect("a maximum");
                self.nodes[parent_p].right_p = Some(new_node_p);
                self.nodes[END].parent_p = Some(new_node_p);
                self.nodes[new_node_p].right_p = Some(END);
            }
            Some(n) => {
                if !self.is_valid_node(self.nodes[n].left_p) {
                    // The new node becomes the left child of the given node.
                    parent_p = n;
                    self.nodes[parent_p].left_p = Some(new_node_p);
                } else {
                    // The new node becomes the right child of the predecessor.
                    parent_p = self.sub_maximum(self.nodes[n].left_p.unwrap());
                    self.nodes[parent_p].right_p = Some(new_node_p);
                }

                if Some(n) == self.nodes[BEGIN].parent_p {
                    // The new node is the new minimum.
                    self.nodes[BEGIN].parent_p = Some(new_node_p);
                    self.nodes[new_node_p].left_p = Some(BEGIN);
                }
            }
        }

        self.nodes[new_node_p].parent_p = Some(parent_p);

        if self.i_size > 0 {
            self.i_size += 1;
        }

        self.insert_fixup(new_node_p);

        new_node_p
    }

    /// Multiset.h 2256-2264, `erase(position)`.
    pub fn erase(&mut self, position: usize) {
        self.remove_at(position);
    }

    /// Multiset.h 2270-2286, `clear()`.
    pub fn clear(&mut self) {
        *self = Multiset::new();
    }

    /// Multiset.h 945-955 `find_lower(key, comp_key)` with `_bound(LOWER_BOUND, ...)` 1317-1380.
    pub fn find_lower(&self, mut comp_key: impl FnMut(&T) -> Comparison_result) -> (Iter, bool) {
        let mut is_equal = false;
        let root = match self.root_p {
            None => return (None, false),
            Some(r) => r,
        };
        let mut current_p = Some(root);
        let mut prev_p = root;
        let mut comp_res = EQUAL;

        while self.is_valid_node(current_p) {
            let c = current_p.unwrap();
            comp_res = comp_key(self.nodes[c].object.as_ref().unwrap());
            if comp_res == EQUAL {
                // The key is found in the tree: go backward as long as we find equivalent objects.
                is_equal = true;
                let mut cur = c;
                let mut p = self.predecessor(cur);
                while self.is_valid_node(p) {
                    if comp_key(self.nodes[p.unwrap()].object.as_ref().unwrap()) != EQUAL {
                        break;
                    }
                    cur = p.unwrap();
                    p = self.predecessor(cur);
                }
                return (self.to_iter(Some(cur)), is_equal);
            } else if comp_res == SMALLER {
                prev_p = c;
                current_p = self.nodes[c].left_p;
            } else {
                prev_p = c;
                current_p = self.nodes[c].right_p;
            }
        }

        let res = if comp_res == SMALLER { Some(prev_p) } else { self.successor(prev_p) };
        let it = self.to_iter(res);
        // find_lower: an invalid node is end().
        (if self.is_valid_node(it) { it } else { None }, if self.is_valid_node(it) { is_equal } else { false })
    }

    /// Multiset.h 3131-3240, `_remove_at(nodeP)`.
    fn remove_at(&mut self, node_p: usize) {
        if Some(node_p) == self.root_p && !self.is_valid_node(self.nodes[node_p].left_p) && !self.is_valid_node(self.nodes[node_p].right_p) {
            // The tree contains a single node.
            self.nodes[node_p].object = None;
            self.root_p = None;
            self.nodes[BEGIN].parent_p = None;
            self.nodes[END].parent_p = None;
            self.i_size = 0;
            return;
        }

        if self.is_valid_node(self.nodes[node_p].left_p) && self.is_valid_node(self.nodes[node_p].right_p) {
            // Swap the node with its successor, which has at most one child.
            let succ_p = self.sub_minimum(self.nodes[node_p].right_p.unwrap());
            self.swap_nodes(node_p, succ_p);
        }

        let child_p = if self.is_valid_node(self.nodes[node_p].left_p) { self.nodes[node_p].left_p } else { self.nodes[node_p].right_p };

        if self.is_valid_node(child_p) {
            self.nodes[child_p.unwrap()].parent_p = self.nodes[node_p].parent_p;
        }

        match self.nodes[node_p].parent_p {
            None => {
                self.root_p = child_p;
            }
            Some(p) => {
                if self.nodes[p].left_p == Some(node_p) {
                    self.nodes[p].left_p = child_p;
                } else {
                    self.nodes[p].right_p = child_p;
                }
            }
        }

        if self.nodes[node_p].color == Node_color::BLACK {
            let parent = self.nodes[node_p].parent_p;
            self.remove_fixup(child_p, parent);
        }

        if Some(node_p) == self.nodes[BEGIN].parent_p {
            let s = self.successor(node_p);
            self.nodes[BEGIN].parent_p = s;
            if self.is_valid_node(s) {
                self.nodes[s.unwrap()].left_p = Some(BEGIN);
            } else {
                self.nodes[BEGIN].parent_p = None;
            }
        } else if Some(node_p) == self.nodes[END].parent_p {
            let p = self.predecessor(node_p);
            self.nodes[END].parent_p = p;
            if self.is_valid_node(p) {
                self.nodes[p.unwrap()].right_p = Some(END);
            } else {
                self.nodes[END].parent_p = None;
            }
        }

        // _deallocate_node
        self.nodes[node_p].object = None;
        if self.i_size > 0 {
            self.i_size -= 1;
        }
    }

    fn set_child_of_parent(&mut self, parent: Option<usize>, old: usize, new: usize) {
        match parent {
            None => self.root_p = Some(new),
            Some(p) => {
                if self.nodes[p].left_p == Some(old) {
                    self.nodes[p].left_p = Some(new);
                } else {
                    self.nodes[p].right_p = Some(new);
                }
            }
        }
    }

    /// Multiset.h 3246-3381, `_swap(node1_P, node2_P)`: the two nodes exchange their places and
    /// colours in the tree.
    fn swap_nodes(&mut self, node1: usize, node2: usize) {
        // Store the properties of the first node.
        let color1 = self.nodes[node1].color;
        let parent1 = self.nodes[node1].parent_p;
        let right1 = self.nodes[node1].right_p;
        let left1 = self.nodes[node1].left_p;

        // Copy the properties of the second node to the first node.
        self.nodes[node1].color = self.nodes[node2].color;

        if Some(node1) != self.nodes[node2].parent_p {
            let p2 = self.nodes[node2].parent_p;
            self.set_child_of_parent(p2, node2, node1);
            self.nodes[node1].parent_p = p2;
        } else {
            self.nodes[node1].parent_p = Some(node2);
        }

        if Some(node1) != self.nodes[node2].right_p {
            let r2 = self.nodes[node2].right_p;
            if self.is_valid_node(r2) {
                self.nodes[r2.unwrap()].parent_p = Some(node1);
            }
            self.nodes[node1].right_p = r2;
        } else {
            self.nodes[node1].right_p = Some(node2);
        }

        if Some(node1) != self.nodes[node2].left_p {
            let l2 = self.nodes[node2].left_p;
            if self.is_valid_node(l2) {
                self.nodes[l2.unwrap()].parent_p = Some(node1);
            }
            self.nodes[node1].left_p = l2;
        } else {
            self.nodes[node1].left_p = Some(node2);
        }

        // Copy the stored properties of the first node to the second node.
        self.nodes[node2].color = color1;

        if Some(node2) != parent1 {
            match parent1 {
                None => self.root_p = Some(node2),
                Some(p) => {
                    if self.nodes[p].left_p == Some(node1) {
                        self.nodes[p].left_p = Some(node2);
                    } else {
                        self.nodes[p].right_p = Some(node2);
                    }
                }
            }
            self.nodes[node2].parent_p = parent1;
        } else {
            self.nodes[node2].parent_p = Some(node1);
        }

        if Some(node2) != right1 {
            if self.is_valid_node(right1) {
                self.nodes[right1.unwrap()].parent_p = Some(node2);
            }
            self.nodes[node2].right_p = right1;
        } else {
            self.nodes[node2].right_p = Some(node1);
        }

        if Some(node2) != left1 {
            if self.is_valid_node(left1) {
                self.nodes[left1.unwrap()].parent_p = Some(node2);
            }
            self.nodes[node2].left_p = left1;
        } else {
            self.nodes[node2].left_p = Some(node1);
        }

        // If one of the nodes is the minimum or the maximum, update the dummy nodes.
        if self.nodes[BEGIN].parent_p == Some(node1) {
            self.nodes[BEGIN].parent_p = Some(node2);
            self.nodes[node2].left_p = Some(BEGIN);
        } else if self.nodes[BEGIN].parent_p == Some(node2) {
            self.nodes[BEGIN].parent_p = Some(node1);
            self.nodes[node1].left_p = Some(BEGIN);
        }

        if self.nodes[END].parent_p == Some(node1) {
            self.nodes[END].parent_p = Some(node2);
            self.nodes[node2].right_p = Some(END);
        } else if self.nodes[END].parent_p == Some(node2) {
            self.nodes[END].parent_p = Some(node1);
            self.nodes[node1].right_p = Some(END);
        }
    }

    /// Multiset.h 3590-3631, `_rotate_left(xNodeP)`.
    fn rotate_left(&mut self, x: usize) {
        let y = self.nodes[x].right_p.expect("a right child");
        let yl = self.nodes[y].left_p;
        self.nodes[x].right_p = yl;
        if self.is_valid_node(yl) {
            self.nodes[yl.unwrap()].parent_p = Some(x);
        }
        let xp = self.nodes[x].parent_p;
        self.nodes[y].parent_p = xp;
        self.set_child_of_parent(xp, x, y);
        self.nodes[y].left_p = Some(x);
        self.nodes[x].parent_p = Some(y);
    }

    /// Multiset.h 3636-3677, `_rotate_right(yNodeP)`.
    fn rotate_right(&mut self, y: usize) {
        let x = self.nodes[y].left_p.expect("a left child");
        let xr = self.nodes[x].right_p;
        self.nodes[y].left_p = xr;
        if self.is_valid_node(xr) {
            self.nodes[xr.unwrap()].parent_p = Some(y);
        }
        let yp = self.nodes[y].parent_p;
        self.nodes[x].parent_p = yp;
        self.set_child_of_parent(yp, y, x);
        self.nodes[x].right_p = Some(y);
        self.nodes[y].parent_p = Some(x);
    }

    fn parent(&self, n: usize) -> usize {
        self.nodes[n].parent_p.expect("a parent")
    }

    /// Multiset.h 3734-3841, `_insert_fixup(nodeP)`.
    fn insert_fixup(&mut self, node_p: usize) {
        let mut curr_p = node_p;
        while Some(curr_p) != self.root_p && self.is_red(self.nodes[curr_p].parent_p) {
            let cp = self.parent(curr_p);
            let grandparent_p = self.parent(cp);

            if Some(cp) == self.nodes[grandparent_p].left_p {
                let uncle_p = self.nodes[grandparent_p].right_p;
                if self.is_red(uncle_p) {
                    self.nodes[cp].color = Node_color::BLACK;
                    self.nodes[uncle_p.unwrap()].color = Node_color::BLACK;
                    self.nodes[grandparent_p].color = Node_color::RED;
                    curr_p = grandparent_p;
                } else {
                    if Some(curr_p) == self.nodes[cp].right_p {
                        curr_p = cp;
                        self.rotate_left(curr_p);
                    }
                    let cp = self.parent(curr_p);
                    self.nodes[cp].color = Node_color::BLACK;
                    self.nodes[grandparent_p].color = Node_color::RED;
                    self.rotate_right(grandparent_p);
                }
            } else {
                let uncle_p = self.nodes[grandparent_p].left_p;
                if self.is_red(uncle_p) {
                    self.nodes[cp].color = Node_color::BLACK;
                    self.nodes[uncle_p.unwrap()].color = Node_color::BLACK;
                    self.nodes[grandparent_p].color = Node_color::RED;
                    curr_p = grandparent_p;
                } else {
                    if Some(curr_p) == self.nodes[cp].left_p {
                        curr_p = cp;
                        self.rotate_right(curr_p);
                    }
                    let cp = self.parent(curr_p);
                    self.nodes[cp].color = Node_color::BLACK;
                    self.nodes[grandparent_p].color = Node_color::RED;
                    self.rotate_left(grandparent_p);
                }
            }
        }

        if self.is_red(self.root_p) {
            let r = self.root_p.unwrap();
            self.nodes[r].color = Node_color::BLACK;
        }
    }

    /// Multiset.h 3846-3990, `_remove_fixup(nodeP, parentP)`.
    fn remove_fixup(&mut self, node_p: Option<usize>, parent_p: Option<usize>) {
        let mut curr_p = node_p;
        let mut curr_parent_p = parent_p;

        while curr_p != self.root_p && self.is_black(curr_p) {
            let cpp = curr_parent_p.expect("a parent");
            if curr_p == self.nodes[cpp].left_p {
                let mut sibling_p = self.nodes[cpp].right_p.expect("a sibling");
                if self.is_red(Some(sibling_p)) {
                    self.nodes[sibling_p].color = Node_color::BLACK;
                    self.nodes[cpp].color = Node_color::RED;
                    self.rotate_left(cpp);
                    sibling_p = self.nodes[cpp].right_p.expect("a sibling");
                }

                if self.is_black(self.nodes[sibling_p].left_p) && self.is_black(self.nodes[sibling_p].right_p) {
                    self.nodes[sibling_p].color = Node_color::RED;
                    curr_p = Some(cpp);
                    curr_parent_p = self.nodes[cpp].parent_p;
                } else {
                    if self.is_black(self.nodes[sibling_p].right_p) {
                        let sl = self.nodes[sibling_p].left_p.unwrap();
                        self.nodes[sl].color = Node_color::BLACK;
                        self.nodes[sibling_p].color = Node_color::RED;
                        self.rotate_right(sibling_p);
                        sibling_p = self.nodes[cpp].right_p.expect("a sibling");
                    }

                    self.nodes[sibling_p].color = self.nodes[cpp].color;
                    self.nodes[cpp].color = Node_color::BLACK;
                    let sr = self.nodes[sibling_p].right_p;
                    if self.is_valid_node(sr) {
                        self.nodes[sr.unwrap()].color = Node_color::BLACK;
                    }
                    self.rotate_left(cpp);
                    curr_p = self.root_p;
                }
            } else {
                let mut sibling_p = self.nodes[cpp].left_p.expect("a sibling");
                if self.is_red(Some(sibling_p)) {
                    self.nodes[sibling_p].color = Node_color::BLACK;
                    self.nodes[cpp].color = Node_color::RED;
                    self.rotate_right(cpp);
                    sibling_p = self.nodes[cpp].left_p.expect("a sibling");
                }

                if self.is_black(self.nodes[sibling_p].left_p) && self.is_black(self.nodes[sibling_p].right_p) {
                    self.nodes[sibling_p].color = Node_color::RED;
                    curr_p = Some(cpp);
                    curr_parent_p = self.nodes[cpp].parent_p;
                } else {
                    if self.is_black(self.nodes[sibling_p].left_p) {
                        let sr = self.nodes[sibling_p].right_p.unwrap();
                        self.nodes[sr].color = Node_color::BLACK;
                        self.nodes[sibling_p].color = Node_color::RED;
                        self.rotate_left(sibling_p);
                        sibling_p = self.nodes[cpp].left_p.expect("a sibling");
                    }

                    self.nodes[sibling_p].color = self.nodes[cpp].color;
                    self.nodes[cpp].color = Node_color::BLACK;
                    let sl = self.nodes[sibling_p].left_p;
                    if self.is_valid_node(sl) {
                        self.nodes[sl.unwrap()].color = Node_color::BLACK;
                    }
                    self.rotate_right(cpp);
                    curr_p = self.root_p;
                }
            }
        }

        if self.is_red(curr_p) {
            let c = curr_p.unwrap();
            self.nodes[c].color = Node_color::BLACK;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::r#enum::{LARGER, SMALLER};

    fn items(m: &Multiset<i32>) -> Vec<i32> {
        let mut v = Vec::new();
        let mut it = m.begin();
        while it.is_some() {
            v.push(*m.get(it));
            it = m.next(it);
        }
        v
    }

    #[test]
    fn red_black_tree_sequence() {
        let mut m: Multiset<i32> = Multiset::new();
        let mut its = Vec::new();
        for i in 0..50 {
            // keep the sequence sorted: insert i*2 at the end
            its.push(m.insert_before(None, i * 2));
        }
        // insert odd values before their successors
        for i in 0..49 {
            m.insert_before(Some(its[i + 1]), (i * 2 + 1) as i32);
        }
        assert_eq!(items(&m), (0..99).collect::<Vec<_>>());
        for i in (0..50).step_by(3) {
            m.erase(its[i]);
        }
        let v = items(&m);
        assert!(v.windows(2).all(|w| w[0] < w[1]));
        assert_eq!(m.size(), 99 - 17);
        assert_eq!(*m.get(m.prev(None)), 98 - 0 * 1 + 0);
        let (it, eq) = m.find_lower(|x| if 41 > *x { LARGER } else if 41 == *x { EQUAL } else { SMALLER });
        assert_eq!((*m.get(it), eq), (41, true));
        let (it, eq) = m.find_lower(|x| if 1000 > *x { LARGER } else { SMALLER });
        assert_eq!((it, eq), (None, false));
    }
}
