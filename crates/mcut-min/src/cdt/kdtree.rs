//! mcut's include/mcut/internal/cdt/kdtree.h: the k-d tree the CDT uses to find a vertex near a
//! new point (`kdt::kdtree_t_` and `cdt::locator_kdtree_t`), for `TCoordType = double`.

use std::cell::RefCell;

use crate::cdt::utils::get_square_distance;
use crate::math::{max_f64, min_f64, Vec2};

/// kdtree.h 14-20, `NodeSplitDirection::Enum`
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum NodeSplitDirection {
    #[default]
    X,
    Y,
}

/// kdtree.h 46-70, `kdtree_t_::Node`: two children, or the points' data if a leaf ({0, 0})
#[derive(Debug, Clone, PartialEq)]
pub struct Node {
    pub children: [u32; 2],
    pub data: Vec<u32>,
}

impl Node {
    fn new(num_vertices_in_leaf: usize) -> Self {
        Node { children: [0, 0], data: Vec::with_capacity(num_vertices_in_leaf) }
    }
    /// kdtree.h 57-61
    pub fn set_children(&mut self, c1: u32, c2: u32) {
        self.children[0] = c1;
        self.children[1] = c2;
    }
    /// kdtree.h 63-67
    pub fn is_leaf(&self) -> bool {
        self.children[0] == self.children[1]
    }
}

/// kdtree.h 361-386, `NearestTask`
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct NearestTask {
    node: u32,
    min: Vec2,
    max: Vec2,
    dir: NodeSplitDirection,
    dist_sq: f64,
}

/// kdtree.h 31-388, `kdt::kdtree_t_<double, NumVerticesInLeaf, InitialStackDepth,
/// StackDepthIncrement>`
#[derive(Debug, Clone)]
pub struct kdtree_t_<const NUM_VERTICES_IN_LEAF: usize, const INITIAL_STACK_DEPTH: usize, const STACK_DEPTH_INCREMENT: usize> {
    m_root: u32,
    m_nodes: Vec<Node>,
    m_root_dir: NodeSplitDirection,
    m_min: Vec2,
    m_max: Vec2,
    m_is_root_box_initialized: bool,
    m_tasks_stack: RefCell<Vec<NearestTask>>,
}

impl<const L: usize, const I: usize, const S: usize> Default for kdtree_t_<L, I, S> {
    /// kdtree.h 72-85, the default constructor: an unbounded box, not yet initialised
    fn default() -> Self {
        let mut t = kdtree_t_ {
            m_root: 0,
            m_nodes: Vec::new(),
            m_root_dir: NodeSplitDirection::X,
            m_min: [-f64::MAX, -f64::MAX],
            m_max: [f64::MAX, f64::MAX],
            m_is_root_box_initialized: false,
            m_tasks_stack: RefCell::new(vec![NearestTask::default(); I]),
        };
        t.m_root = t.add_new_node();
        t
    }
}

impl<const L: usize, const I: usize, const S: usize> kdtree_t_<L, I, S> {
    /// kdtree.h 87-97, `kdtree_t_(min, max)`
    pub fn with_box(min: Vec2, max: Vec2) -> Self {
        let mut t = kdtree_t_ {
            m_root: 0,
            m_nodes: Vec::new(),
            m_root_dir: NodeSplitDirection::X,
            m_min: min,
            m_max: max,
            m_is_root_box_initialized: true,
            m_tasks_stack: RefCell::new(vec![NearestTask::default(); I]),
        };
        t.m_root = t.add_new_node();
        t
    }

    /// kdtree.h 104-164, `insert(iPoint, points)`: extend the root box until it holds the point,
    /// then walk down; a full leaf splits at its box's middle
    pub fn insert(&mut self, i_point: u32, points: &[Vec2]) {
        let pos = points[i_point as usize];
        while !Self::is_inside_box(&pos, &self.m_min, &self.m_max) {
            self.extend_tree(&pos);
        }

        let mut node = self.m_root;
        let mut min = self.m_min;
        let mut max = self.m_max;
        let mut dir = self.m_root_dir;

        let mut new_dir = NodeSplitDirection::X;
        let mut mid = 0.0f64;
        let mut new_min: Vec2 = [0.0; 2];
        let mut new_max: Vec2 = [0.0; 2];
        loop {
            if self.m_nodes[node as usize].is_leaf() {
                // add point if capacity is not reached
                if self.m_nodes[node as usize].data.len() < L {
                    self.m_nodes[node as usize].data.push(i_point);
                    return;
                }
                // initialize bbox first time the root capacity is reached
                if !self.m_is_root_box_initialized {
                    self.initialize_root_box(points);
                    min = self.m_min;
                    max = self.m_max;
                }
                // split a full leaf node
                Self::calc_split_info(&min, &max, dir, &mut mid, &mut new_dir, &mut new_min, &mut new_max);
                let c1 = self.add_new_node();
                let c2 = self.add_new_node();
                self.m_nodes[node as usize].set_children(c1, c2);
                let data = std::mem::take(&mut self.m_nodes[node as usize].data);
                for it in data.iter() {
                    if Self::which_child(&points[*it as usize], mid, dir) == 0 {
                        self.m_nodes[c1 as usize].data.push(*it);
                    } else {
                        self.m_nodes[c2 as usize].data.push(*it);
                    }
                }
                // n.data = point_data_vec(): a fresh vector
            } else {
                // current node is not a leaf: calculate its split info
                Self::calc_split_info(&min, &max, dir, &mut mid, &mut new_dir, &mut new_min, &mut new_max);
            }
            // add the point to a child
            let i_child = Self::which_child(&points[i_point as usize], mid, dir);
            if i_child == 0 {
                max = new_max;
            } else {
                min = new_min;
            }
            node = self.m_nodes[node as usize].children[i_child];
            dir = new_dir;
        }
    }

    /// kdtree.h 167-232, `nearest(point, points)`: a depth-first search with an explicit stack,
    /// the near child last pushed (searched first); the first point at the smallest squared
    /// distance wins
    pub fn nearest(&self, point: &Vec2, points: &[Vec2]) -> (Vec2, u32) {
        let mut out: (Vec2, u32) = ([0.0; 2], 0);
        let mut stack = self.m_tasks_stack.borrow_mut();
        let mut i_task: i32 = -1;
        let mut min_dist_sq = f64::MAX;
        i_task += 1;
        stack[i_task as usize] = NearestTask { node: self.m_root, min: self.m_min, max: self.m_max, dir: self.m_root_dir, dist_sq: min_dist_sq };
        while i_task != -1 {
            let t = stack[i_task as usize];
            i_task -= 1;
            if t.dist_sq > min_dist_sq {
                continue;
            }
            let n = &self.m_nodes[t.node as usize];
            if n.is_leaf() {
                for it in n.data.iter() {
                    let p = points[*it as usize];
                    let dist_sq = get_square_distance(point, &p);
                    if dist_sq < min_dist_sq {
                        min_dist_sq = dist_sq;
                        out.0 = p;
                        out.1 = *it;
                    }
                }
            } else {
                let mut mid = 0.0f64;
                let mut new_dir = NodeSplitDirection::X;
                let mut new_min: Vec2 = [0.0; 2];
                let mut new_max: Vec2 = [0.0; 2];
                Self::calc_split_info(&t.min, &t.max, t.dir, &mut mid, &mut new_dir, &mut new_min, &mut new_max);

                let dist_to_mid = if t.dir == NodeSplitDirection::X { point[0] - mid } else { point[1] - mid };
                let to_mid_sq = dist_to_mid * dist_to_mid;

                let i_child = Self::which_child(point, mid, t.dir);
                if i_task + 2 >= stack.len() as i32 {
                    let l = stack.len();
                    stack.resize(l + S, NearestTask::default());
                }
                // node containing point should end up on top of the stack
                if i_child == 0 {
                    i_task += 1;
                    stack[i_task as usize] = NearestTask { node: n.children[1], min: new_min, max: t.max, dir: new_dir, dist_sq: to_mid_sq };
                    i_task += 1;
                    stack[i_task as usize] = NearestTask { node: n.children[0], min: t.min, max: new_max, dir: new_dir, dist_sq: to_mid_sq };
                } else {
                    i_task += 1;
                    stack[i_task as usize] = NearestTask { node: n.children[0], min: t.min, max: new_max, dir: new_dir, dist_sq: to_mid_sq };
                    i_task += 1;
                    stack[i_task as usize] = NearestTask { node: n.children[1], min: new_min, max: t.max, dir: new_dir, dist_sq: to_mid_sq };
                }
            }
        }
        out
    }

    /// kdtree.h 236-242, `addNewNode()`
    fn add_new_node(&mut self) -> u32 {
        let new_node_index = self.m_nodes.len() as u32;
        self.m_nodes.push(Node::new(L));
        new_node_index
    }

    /// kdtree.h 247-255, `whichChild(point, split, dir)`: 1 if past the split
    fn which_child(point: &Vec2, split: f64, dir: NodeSplitDirection) -> usize {
        (if dir == NodeSplitDirection::X { point[0] > split } else { point[1] > split }) as usize
    }

    /// kdtree.h 258-283, `calcSplitInfo(min, max, dir, ...)`: the middle of the box along dir
    fn calc_split_info(min: &Vec2, max: &Vec2, dir: NodeSplitDirection, mid_out: &mut f64, new_dir_out: &mut NodeSplitDirection, new_min_out: &mut Vec2, new_max_out: &mut Vec2) {
        *new_max_out = *max;
        *new_min_out = *min;
        match dir {
            NodeSplitDirection::X => {
                *mid_out = (min[0] + max[0]) / 2.0;
                *new_dir_out = NodeSplitDirection::Y;
                new_min_out[0] = *mid_out;
                new_max_out[0] = *mid_out;
            }
            NodeSplitDirection::Y => {
                *mid_out = (min[1] + max[1]) / 2.0;
                *new_dir_out = NodeSplitDirection::X;
                new_min_out[1] = *mid_out;
                new_max_out[1] = *mid_out;
            }
        }
    }

    /// kdtree.h 286-292, `isInsideBox(p, min, max)`
    fn is_inside_box(p: &Vec2, min: &Vec2, max: &Vec2) -> bool {
        p[0] >= min[0] && p[0] <= max[0] && p[1] >= min[1] && p[1] <= max[1]
    }

    /// kdtree.h 295-322, `extendTree(point)`: a new root over the old one and a new leaf, the box
    /// doubled across the root's split direction toward the point
    fn extend_tree(&mut self, point: &Vec2) {
        let new_root = self.add_new_node();
        let new_leaf = self.add_new_node();
        match self.m_root_dir {
            NodeSplitDirection::X => {
                self.m_root_dir = NodeSplitDirection::Y;
                if point[1] < self.m_min[1] {
                    self.m_nodes[new_root as usize].set_children(new_leaf, self.m_root);
                } else {
                    self.m_nodes[new_root as usize].set_children(self.m_root, new_leaf);
                }
                if point[1] < self.m_min[1] {
                    self.m_min[1] -= self.m_max[1] - self.m_min[1];
                } else if point[1] > self.m_max[1] {
                    self.m_max[1] += self.m_max[1] - self.m_min[1];
                }
            }
            NodeSplitDirection::Y => {
                self.m_root_dir = NodeSplitDirection::X;
                if point[0] < self.m_min[0] {
                    self.m_nodes[new_root as usize].set_children(new_leaf, self.m_root);
                } else {
                    self.m_nodes[new_root as usize].set_children(self.m_root, new_leaf);
                }
                if point[0] < self.m_min[0] {
                    self.m_min[0] -= self.m_max[0] - self.m_min[0];
                } else if point[0] > self.m_max[0] {
                    self.m_max[0] += self.m_max[0] - self.m_min[0];
                }
            }
        }
        self.m_root = new_root;
    }

    /// kdtree.h 325-349, `initializeRootBox(points)`: the root leaf's points' box, padded by 1
    /// along an axis where it is flat
    fn initialize_root_box(&mut self, points: &[Vec2]) {
        let data = &self.m_nodes[self.m_root as usize].data;
        let mut mn = points[data[0] as usize];
        let mut mx = mn;
        for it in data.iter() {
            let p = points[*it as usize];
            mn = [min_f64(mn[0], p[0]), min_f64(mn[1], p[1])];
            mx = [max_f64(mx[0], p[0]), max_f64(mx[1], p[1])];
        }
        // Make sure bounding box does not have a zero size by adding padding:
        // zero-size bounding box cannot be extended properly
        let padding = 1.0f64;
        if mn[0] == mx[0] {
            mn[0] -= padding;
            mx[0] += padding;
        }
        if mn[1] == mx[1] {
            mn[1] -= padding;
            mx[1] += padding;
        }
        self.m_min = mn;
        self.m_max = mx;
        self.m_is_root_box_initialized = true;
    }

    /// The size of the search stack (`m_tasksStack.size()`), for tests.
    pub fn stack_len(&self) -> usize {
        self.m_tasks_stack.borrow().len()
    }

    /// The nodes, the root, the box and its direction, for tests that compare the whole state.
    pub fn raw_state(&self) -> (u32, &[Node], NodeSplitDirection, Vec2, Vec2, bool) {
        (self.m_root, &self.m_nodes, self.m_root_dir, self.m_min, self.m_max, self.m_is_root_box_initialized)
    }
}

/// kdtree.h 393-421, `cdt::locator_kdtree_t<double, 32, 32, 32>` (the defaults)
#[derive(Debug, Clone, Default)]
pub struct locator_kdtree_t {
    m_tree: kdtree_t_<32, 32, 32>,
}

impl locator_kdtree_t {
    /// kdtree.h 397-410, `initialize(points)`: a tree over the points' box, every point inserted
    pub fn initialize(&mut self, points: &[Vec2]) {
        let mut mn = points[0];
        let mut mx = mn;
        for it in points.iter() {
            mn = [min_f64(mn[0], it[0]), min_f64(mn[1], it[1])];
            mx = [max_f64(mx[0], it[0]), max_f64(mx[1], it[1])];
        }
        self.m_tree = kdtree_t_::with_box(mn, mx);
        for i in 0..points.len() as u32 {
            self.m_tree.insert(i, points);
        }
    }
    /// kdtree.h 412-415, `add_point(i, points)`
    pub fn add_point(&mut self, i: u32, points: &[Vec2]) {
        self.m_tree.insert(i, points);
    }
    /// kdtree.h 417-421, `nearPoint(pos, points)`
    pub fn near_point(&self, pos: &Vec2, points: &[Vec2]) -> u32 {
        self.m_tree.nearest(pos, points).1
    }
    /// the tree, for tests
    pub fn tree(&self) -> &kdtree_t_<32, 32, 32> {
        &self.m_tree
    }
}
