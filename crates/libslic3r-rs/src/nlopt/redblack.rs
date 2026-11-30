// Copyright (c) 2007-2014 Massachusetts Institute of Technology
//
// Permission is hereby granted, free of charge, to any person obtaining
// a copy of this software and associated documentation files (the
// "Software"), to deal in the Software without restriction, including
// without limitation the rights to use, copy, modify, merge, publish,
// distribute, sublicense, and/or sell copies of the Software, and to
// permit persons to whom the Software is furnished to do so, subject to
// the following conditions:
//
// The above copyright notice and this permission notice shall be
// included in all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
// EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
// MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
// NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE
// LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION
// OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
// WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
//
//! Port of NLopt 2.10.1 src/util/redblack.c (the same in 2.5.0 but for the `nlopt_` prefix): the red-black
//! tree nldrmd.c keeps the simplex in. Nodes live in a vector and refer to each other by index; index 0 is
//! the shared NIL node (redblack.c:32-33 `rb_node nil = { &nil, &nil, &nil, 0, BLACK }`). A key is the
//! row of a simplex vertex (the C key is a pointer to that row), and the comparison is passed to each
//! operation that compares, since it reads the simplex values the caller owns.

/// redblack.h `rb_color`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RbColor {
    Red,
    Black,
}

/// redblack.h `rb_node`: parent, right, left, key, color.
#[derive(Debug, Clone, Copy)]
pub struct RbNode {
    pub p: usize,
    pub r: usize,
    pub l: usize,
    pub k: usize,
    pub c: RbColor,
}

/// The NIL node's index.
pub const NIL: usize = 0;

/// redblack.h `rb_tree`.
#[derive(Debug, Clone)]
pub struct RbTree {
    pub nodes: Vec<RbNode>,
    pub root: usize,
    pub n: usize,
}

impl Default for RbTree {
    fn default() -> Self {
        Self::new()
    }
}

impl RbTree {
    /// An empty tree holding only the NIL node.
    pub fn new() -> Self {
        RbTree { nodes: vec![RbNode { p: NIL, r: NIL, l: NIL, k: 0, c: RbColor::Black }], root: NIL, n: 0 }
    }
}

/// redblack.c:36-41 `nlopt_rb_tree_init(t, compare)`.
pub fn nlopt_rb_tree_init(t: &mut RbTree) {
    t.root = NIL;
    t.n = 0;
}

/// redblack.c:52-56 `nlopt_rb_tree_destroy(t)`: the nodes are freed (here: dropped), the root is NIL.
pub fn nlopt_rb_tree_destroy(t: &mut RbTree) {
    t.nodes.truncate(1);
    t.root = NIL;
}

/// redblack.c:69-85 `rotate_left(p, t)`.
fn rotate_left(p: usize, t: &mut RbTree) {
    let n = t.nodes[p].r; // must be non-NIL
    t.nodes[p].r = t.nodes[n].l;
    t.nodes[n].l = p;
    let pp = t.nodes[p].p;
    if pp != NIL {
        if p == t.nodes[pp].l {
            t.nodes[pp].l = n;
        } else {
            t.nodes[pp].r = n;
        }
    } else {
        t.root = n;
    }
    t.nodes[n].p = pp;
    t.nodes[p].p = n;
    let pr = t.nodes[p].r;
    if pr != NIL {
        t.nodes[pr].p = p;
    }
}

/// redblack.c:87-103 `rotate_right(p, t)`.
fn rotate_right(p: usize, t: &mut RbTree) {
    let n = t.nodes[p].l; // must be non-NIL
    t.nodes[p].l = t.nodes[n].r;
    t.nodes[n].r = p;
    let pp = t.nodes[p].p;
    if pp != NIL {
        if p == t.nodes[pp].l {
            t.nodes[pp].l = n;
        } else {
            t.nodes[pp].r = n;
        }
    } else {
        t.root = n;
    }
    t.nodes[n].p = pp;
    t.nodes[p].p = n;
    let pl = t.nodes[p].l;
    if pl != NIL {
        t.nodes[pl].p = p;
    }
}

/// redblack.c:105-167 `insert_node(t, n)`.
fn insert_node<C: Fn(usize, usize) -> i32>(t: &mut RbTree, mut n: usize, compare: &C) {
    let k = t.nodes[n].k;
    let mut p = t.root;
    t.nodes[n].c = RbColor::Red;
    t.nodes[n].p = NIL;
    t.nodes[n].l = NIL;
    t.nodes[n].r = NIL;
    t.n += 1;
    if p == NIL {
        t.root = n;
        t.nodes[n].c = RbColor::Black;
        return;
    }
    // insert (RED) node into tree
    loop {
        if compare(k, t.nodes[p].k) <= 0 {
            // k <= p->k
            if t.nodes[p].l != NIL {
                p = t.nodes[p].l;
            } else {
                t.nodes[p].l = n;
                t.nodes[n].p = p;
                break;
            }
        } else if t.nodes[p].r != NIL {
            p = t.nodes[p].r;
        } else {
            t.nodes[p].r = n;
            t.nodes[n].p = p;
            break;
        }
    }
    // fixtree:
    loop {
        let np = t.nodes[n].p;
        if t.nodes[np].c != RbColor::Red {
            break;
        }
        // red cannot have red child
        let pp = t.nodes[p].p;
        let u = if p == t.nodes[pp].l { t.nodes[pp].r } else { t.nodes[pp].l };
        if u != NIL && t.nodes[u].c == RbColor::Red {
            t.nodes[p].c = RbColor::Black;
            t.nodes[u].c = RbColor::Black;
            n = t.nodes[p].p;
            p = t.nodes[n].p;
            if p != NIL {
                t.nodes[n].c = RbColor::Red;
                continue; // goto fixtree
            }
            break;
        } else {
            if n == t.nodes[p].r && p == t.nodes[t.nodes[p].p].l {
                rotate_left(p, t);
                p = n;
                n = t.nodes[n].l;
            } else if n == t.nodes[p].l && p == t.nodes[t.nodes[p].p].r {
                rotate_right(p, t);
                p = n;
                n = t.nodes[n].r;
            }
            t.nodes[p].c = RbColor::Black;
            let pp = t.nodes[p].p;
            t.nodes[pp].c = RbColor::Red;
            if n == t.nodes[p].l && p == t.nodes[t.nodes[p].p].l {
                rotate_right(t.nodes[p].p, t);
            } else if n == t.nodes[p].r && p == t.nodes[t.nodes[p].p].r {
                rotate_left(t.nodes[p].p, t);
            }
            break;
        }
    }
}

/// redblack.c:169-177 `nlopt_rb_tree_insert(t, k)`: a new node for the key.
pub fn nlopt_rb_tree_insert<C: Fn(usize, usize) -> i32>(t: &mut RbTree, k: usize, compare: &C) -> usize {
    t.nodes.push(RbNode { p: NIL, r: NIL, l: NIL, k, c: RbColor::Red });
    let n = t.nodes.len() - 1;
    insert_node(t, n, compare);
    n
}

/// redblack.c:305-311 `nlopt_rb_tree_min(t)`.
pub fn nlopt_rb_tree_min(t: &RbTree) -> Option<usize> {
    let mut n = t.root;
    while n != NIL && t.nodes[n].l != NIL {
        n = t.nodes[n].l;
    }
    if n == NIL {
        None
    } else {
        Some(n)
    }
}

/// redblack.c:313-319 `nlopt_rb_tree_max(t)`.
pub fn nlopt_rb_tree_max(t: &RbTree) -> Option<usize> {
    let mut n = t.root;
    while n != NIL && t.nodes[n].r != NIL {
        n = t.nodes[n].r;
    }
    if n == NIL {
        None
    } else {
        Some(n)
    }
}

/// redblack.c:321-338 `nlopt_rb_tree_succ(n)`.
pub fn nlopt_rb_tree_succ(t: &RbTree, n: Option<usize>) -> Option<usize> {
    let mut n = n?;
    if t.nodes[n].r == NIL {
        loop {
            let prev = n;
            n = t.nodes[n].p;
            if !(prev == t.nodes[n].r && n != NIL) {
                break;
            }
        }
        if n == NIL {
            None
        } else {
            Some(n)
        }
    } else {
        n = t.nodes[n].r;
        while t.nodes[n].l != NIL {
            n = t.nodes[n].l;
        }
        Some(n)
    }
}

/// redblack.c:340-357 `nlopt_rb_tree_pred(n)`.
pub fn nlopt_rb_tree_pred(t: &RbTree, n: Option<usize>) -> Option<usize> {
    let mut n = n?;
    if t.nodes[n].l == NIL {
        loop {
            let prev = n;
            n = t.nodes[n].p;
            if !(prev == t.nodes[n].l && n != NIL) {
                break;
            }
        }
        if n == NIL {
            None
        } else {
            Some(n)
        }
    } else {
        n = t.nodes[n].l;
        while t.nodes[n].r != NIL {
            n = t.nodes[n].r;
        }
        Some(n)
    }
}

/// redblack.c:359-435 `nlopt_rb_tree_remove(t, n)`: returns the node that was taken out of the tree, which
/// may be another node than `n` (it then carries `n`'s key, and `n` its in-order predecessor's).
pub fn nlopt_rb_tree_remove(t: &mut RbTree, mut n: usize) -> usize {
    let k = t.nodes[n].k;
    if t.nodes[n].l != NIL && t.nodes[n].r != NIL {
        let mut lmax = t.nodes[n].l;
        while t.nodes[lmax].r != NIL {
            lmax = t.nodes[lmax].r;
        }
        t.nodes[n].k = t.nodes[lmax].k;
        n = lmax;
    }
    let mut m = if t.nodes[n].l != NIL { t.nodes[n].l } else { t.nodes[n].r };
    let np = t.nodes[n].p;
    if np != NIL {
        if t.nodes[np].r == n {
            t.nodes[np].r = m;
        } else {
            t.nodes[np].l = m;
        }
    } else {
        t.root = m;
    }
    let mut mp = t.nodes[n].p;
    if m != NIL {
        t.nodes[m].p = mp;
    }
    if t.nodes[n].c == RbColor::Black {
        if t.nodes[m].c == RbColor::Red {
            t.nodes[m].c = RbColor::Black;
        } else {
            // deleteblack:
            while mp != NIL {
                let mut s = if m == t.nodes[mp].l { t.nodes[mp].r } else { t.nodes[mp].l };
                if t.nodes[s].c == RbColor::Red {
                    t.nodes[mp].c = RbColor::Red;
                    t.nodes[s].c = RbColor::Black;
                    if m == t.nodes[mp].l {
                        rotate_left(mp, t);
                    } else {
                        rotate_right(mp, t);
                    }
                    s = if m == t.nodes[mp].l { t.nodes[mp].r } else { t.nodes[mp].l };
                }
                let (sl, sr) = (t.nodes[s].l, t.nodes[s].r);
                if t.nodes[mp].c == RbColor::Black
                    && t.nodes[s].c == RbColor::Black
                    && t.nodes[sl].c == RbColor::Black
                    && t.nodes[sr].c == RbColor::Black
                {
                    if s != NIL {
                        t.nodes[s].c = RbColor::Red;
                    }
                    m = mp;
                    mp = t.nodes[m].p;
                    continue; // goto deleteblack
                } else if t.nodes[mp].c == RbColor::Red
                    && t.nodes[s].c == RbColor::Black
                    && t.nodes[sl].c == RbColor::Black
                    && t.nodes[sr].c == RbColor::Black
                {
                    if s != NIL {
                        t.nodes[s].c = RbColor::Red;
                    }
                    t.nodes[mp].c = RbColor::Black;
                } else {
                    if m == t.nodes[mp].l
                        && t.nodes[s].c == RbColor::Black
                        && t.nodes[sl].c == RbColor::Red
                        && t.nodes[sr].c == RbColor::Black
                    {
                        t.nodes[s].c = RbColor::Red;
                        t.nodes[sl].c = RbColor::Black;
                        rotate_right(s, t);
                        s = if m == t.nodes[mp].l { t.nodes[mp].r } else { t.nodes[mp].l };
                    } else if m == t.nodes[mp].r
                        && t.nodes[s].c == RbColor::Black
                        && t.nodes[sr].c == RbColor::Red
                        && t.nodes[sl].c == RbColor::Black
                    {
                        t.nodes[s].c = RbColor::Red;
                        t.nodes[sr].c = RbColor::Black;
                        rotate_left(s, t);
                        s = if m == t.nodes[mp].l { t.nodes[mp].r } else { t.nodes[mp].l };
                    }
                    t.nodes[s].c = t.nodes[mp].c;
                    t.nodes[mp].c = RbColor::Black;
                    if m == t.nodes[mp].l {
                        let sr = t.nodes[s].r;
                        t.nodes[sr].c = RbColor::Black;
                        rotate_left(mp, t);
                    } else {
                        let sl = t.nodes[s].l;
                        t.nodes[sl].c = RbColor::Black;
                        rotate_right(mp, t);
                    }
                }
                break;
            }
        }
    }
    t.n -= 1;
    t.nodes[n].k = k; // n may have changed during remove
    n // the node that was deleted may be different from initial n
}

/// redblack.c:437-442 `nlopt_rb_tree_resort(t, n)`: remove and insert again after its key changed.
pub fn nlopt_rb_tree_resort<C: Fn(usize, usize) -> i32>(t: &mut RbTree, n: usize, compare: &C) -> usize {
    let n = nlopt_rb_tree_remove(t, n);
    insert_node(t, n, compare);
    n
}

#[cfg(test)]
mod tests {
    use super::*;

    /// redblack.c:179-207 `check_node`: links, order and black heights.
    fn check_node<C: Fn(usize, usize) -> i32>(t: &RbTree, n: usize, compare: &C) -> Option<i32> {
        if n == NIL {
            return Some(0);
        }
        let nd = t.nodes[n];
        if nd.r != NIL && (t.nodes[nd.r].p != n || compare(t.nodes[nd.r].k, nd.k) < 0) {
            return None;
        }
        if nd.l != NIL && (t.nodes[nd.l].p != n || compare(t.nodes[nd.l].k, nd.k) > 0) {
            return None;
        }
        if nd.c == RbColor::Red && (t.nodes[nd.r].c == RbColor::Red || t.nodes[nd.l].c == RbColor::Red) {
            return None;
        }
        let nbl = check_node(t, nd.r, compare)?;
        let nbr = check_node(t, nd.l, compare)?;
        if nbl != nbr {
            return None;
        }
        Some(nbl + (nd.c == RbColor::Black) as i32)
    }

    #[test]
    fn insert_resort_keep_a_valid_ordered_tree() {
        let mut vals: Vec<f64> = (0..40).map(|i| ((i * 37) % 17) as f64).collect();
        let mut t = RbTree::new();
        {
            let cmp = |a: usize, b: usize| if vals[a] < vals[b] { -1 } else if vals[a] > vals[b] { 1 } else { a as i32 - b as i32 };
            for i in 0..vals.len() {
                nlopt_rb_tree_insert(&mut t, i, &cmp);
            }
            assert!(check_node(&t, t.root, &cmp).is_some());
        }
        for step in 0..200usize {
            let node = if step % 2 == 0 { nlopt_rb_tree_max(&t).unwrap() } else { nlopt_rb_tree_min(&t).unwrap() };
            let row = t.nodes[node].k;
            vals[row] = ((step * 13) % 23) as f64 - 5.0;
            let cmp = |a: usize, b: usize| if vals[a] < vals[b] { -1 } else if vals[a] > vals[b] { 1 } else { a as i32 - b as i32 };
            nlopt_rb_tree_resort(&mut t, node, &cmp);
            assert!(check_node(&t, t.root, &cmp).is_some());
            assert_eq!(t.nodes[NIL].p, NIL);
        }
        let cmp = |a: usize, b: usize| if vals[a] < vals[b] { -1 } else if vals[a] > vals[b] { 1 } else { a as i32 - b as i32 };
        let mut order = Vec::new();
        let mut n = nlopt_rb_tree_min(&t);
        while let Some(i) = n {
            order.push(t.nodes[i].k);
            n = nlopt_rb_tree_succ(&t, n);
        }
        let mut want: Vec<usize> = (0..vals.len()).collect();
        want.sort_by(|a, b| cmp(*a, *b).cmp(&0));
        assert_eq!(order, want);
    }
}
