//! mcut's include/mcut/internal/bvh.h and source/bvh.cpp with `USE_OIBVH` (bvh.h 34, as the engine
//! builds it): the implicit ("ostensibly implicit") bounding volume hierarchy over Morton-sorted
//! face boxes, and the breadth-first traversal of two of them that gives preproc.cpp its candidate
//! face pairs.
//!
//! libmcut.a is built with `MCUT_WITH_COMPUTE_HELPER_THREADPOOL=1`, so `build_oibvh` runs its loops
//! through tpool.h's `parallel_for`. MeshBoolean.cpp creates its context with `mcCreateContext`,
//! which gives the shared compute pool no helper thread (mcut.cpp 46-48): `get_scheduling_parameters`
//! (tpool.h 345-380) then makes one block, the whole range, which the calling thread runs
//! (tpool.h 448-458). The loops below are that one block, in order.

use std::collections::{BTreeMap, VecDeque};

use crate::hmesh::{face_descriptor_t, fd_t, hmesh_t};
use crate::math::{bounding_box_t, intersect_bounding_boxes, Vec3};

/// bvh.h 44-49, `node_pair_t` (a node of the collision tree: implicit indices in the two BVHs)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct node_pair_t {
    /// node-A ID (implicit index)
    pub m_left: i32,
    /// node-B ID (implicit index)
    pub m_right: i32,
}

/// bvh.cpp 72-79, `clz(x)`: `__builtin_clz`, which clang lowers to arm64's `clz` (32 for 0)
pub fn clz(x: u32) -> u32 {
    x.leading_zeros()
}

/// bvh.cpp 82-93, `next_power_of_two(x)`
pub fn next_power_of_two(x: i32) -> i32 {
    let mut x = x.wrapping_sub(1);
    x |= x >> 1;
    x |= x >> 2;
    x |= x >> 4;
    x |= x >> 8;
    x |= x >> 16;
    x.wrapping_add(1)
}

/// bvh.cpp 95-99, `is_power_of_two(x)`
pub fn is_power_of_two(x: i32) -> bool {
    (x != 0) && (x & x.wrapping_sub(1)) == 0
}

/// bvh.cpp 101-105, `ilog2(x)`: `sizeof(unsigned int) * CHAR_BIT - clz(x) - 1` in `size_t`, then int
pub fn ilog2(x: u32) -> i32 {
    (32u64.wrapping_sub(clz(x) as u64).wrapping_sub(1)) as i32
}

/// bvh.cpp 107-113, `get_leaf_level_from_real_leaf_count(t)`
pub fn get_leaf_level_from_real_leaf_count(t: i32) -> i32 {
    let np2 = next_power_of_two(t);
    ilog2(np2 as u32)
}

/// bvh.cpp 115-119, `get_level_from_implicit_idx(i)`
pub fn get_level_from_implicit_idx(bvh_node_implicit_index: i32) -> i32 {
    ilog2(bvh_node_implicit_index.wrapping_add(1) as u32)
}

/// bvh.cpp 121-130, `flp2(x)`: the previous power of two
pub fn flp2(x: u32) -> u32 {
    let mut x = x;
    x |= x >> 1;
    x |= x >> 2;
    x |= x >> 4;
    x |= x >> 8;
    x |= x >> 16;
    x - (x >> 1)
}

/// bvh.cpp 132-136, `get_ostensibly_implicit_bvh_size(t)`: `2t - 1 + popcount(np2(t) - t)`
pub fn get_ostensibly_implicit_bvh_size(t: i32) -> i32 {
    (2i32.wrapping_mul(t) - 1).wrapping_add((next_power_of_two(t).wrapping_sub(t) as u32).count_ones() as i32)
}

/// bvh.cpp 138-142, `get_level_leftmost_node(level)`
pub fn get_level_leftmost_node(node_level: i32) -> i32 {
    1i32.wrapping_shl(node_level as u32).wrapping_sub(1)
}

/// bvh.cpp 144-148, `get_rightmost_real_leaf(leaf_level, leaves)`
pub fn get_rightmost_real_leaf(bvh_leaf_level_index: i32, num_real_leaf_nodes_in_bvh: i32) -> i32 {
    (get_level_leftmost_node(bvh_leaf_level_index) + num_real_leaf_nodes_in_bvh) - 1
}

/// The float expression of bvh.cpp 157, 170 and 184:
/// `(int)((1.0f / (1 << d)) + ((float)i / (1 << d)) - 1)`, evaluated in float, left to right.
fn ancestor_float(i: i32, d: i32) -> i32 {
    // `1 << d` with d < 0 (a node below the leaf level asked of is_real_implicit_tree_node_id) is
    // undefined in C++; arm64's LSLV takes the amount modulo 32, as wrapping_shl does.
    let p2 = 1i32.wrapping_shl(d as u32) as f32;
    ((1.0f32 / p2) + (i as f32 / p2) - 1.0f32) as i32
}

/// bvh.cpp 150-162, `is_real_implicit_tree_node_id(node, leaves)`
pub fn is_real_implicit_tree_node_id(bvh_node_implicit_index: i32, num_real_leaf_nodes_in_bvh: i32) -> bool {
    let t = num_real_leaf_nodes_in_bvh;
    let li = get_leaf_level_from_real_leaf_count(t);
    let i = get_rightmost_real_leaf(li, t);
    let lq = get_level_from_implicit_idx(bvh_node_implicit_index);
    let p = ancestor_float(i, li - lq);
    bvh_node_implicit_index <= p || p == 0 // and p is not the root
}

/// bvh.cpp 164-174, `get_level_rightmost_real_node(rightmost_leaf, leaf_level, level)`
pub fn get_level_rightmost_real_node(rightmost_real_leaf_node_implicit_index: i32, bvh_leaf_level_index: i32, ancestor_level_index: i32) -> i32 {
    let level_dist = bvh_leaf_level_index - ancestor_level_index;
    ancestor_float(rightmost_real_leaf_node_implicit_index, level_dist)
}

/// bvh.cpp 176-185, `get_node_ancestor(node, node_level, ancestor_level)`
pub fn get_node_ancestor(node_implicit_index: i32, node_level_index: i32, ancestor_level_index: i32) -> i32 {
    let level_distance = node_level_index - ancestor_level_index;
    ancestor_float(node_implicit_index, level_distance)
}

/// bvh.cpp 187-195, `get_node_mem_index(node, leftmost_on_level, base, rightmost_real_on_level)`
pub fn get_node_mem_index(
    node_implicit_index: i32,
    leftmost_implicit_index_on_node_level: i32,
    bvh_data_base_offset: i32,
    rightmost_real_node_implicit_index_on_node_level: i32,
) -> i32 {
    bvh_data_base_offset
        + get_ostensibly_implicit_bvh_size((rightmost_real_node_implicit_index_on_node_level - leftmost_implicit_index_on_node_level) + 1)
        - 1
        - (rightmost_real_node_implicit_index_on_node_level - node_implicit_index)
}

/// bvh.cpp 197-205, `expandBits(v)`: a 10-bit integer spread over 30 bits
#[allow(non_snake_case)]
pub fn expandBits(v: u32) -> u32 {
    let mut v = v;
    v = (v.wrapping_mul(0x0001_0001)) & 0xFF00_00FF;
    v = (v.wrapping_mul(0x0000_0101)) & 0x0F00_F00F;
    v = (v.wrapping_mul(0x0000_0011)) & 0xC30C_30C3;
    v = (v.wrapping_mul(0x0000_0005)) & 0x4924_9249;
    v
}

/// bvh.cpp 207-218, `morton3D(x, y, z)` (float; `std::fmin` / `std::fmax`, which drop a NaN)
#[allow(non_snake_case)]
pub fn morton3D(x: f32, y: f32, z: f32) -> u32 {
    let x = (x * 1024.0f32).max(0.0f32).min(1023.0f32);
    let y = (y * 1024.0f32).max(0.0f32).min(1023.0f32);
    let z = (z * 1024.0f32).max(0.0f32).min(1023.0f32);
    let xx = expandBits(x as u32);
    let yy = expandBits(y as u32);
    let zz = expandBits(z as u32);
    xx.wrapping_mul(4).wrapping_add(yy.wrapping_mul(2)).wrapping_add(zz)
}

/// `std::vector::resize(n)` with default elements (existing ones are kept)
fn resize_default<T: Default + Clone>(v: &mut Vec<T>, n: usize) {
    v.resize(n, T::default());
}

/// bvh.cpp 220-579, `build_oibvh(pool, mesh, bvhAABBs, bvhLeafNodeFaces, face_bboxes, eps)`.
///
/// Each output vector is `resize`d, not cleared (bvh.cpp 233, 296, 374): boxes already in
/// `face_bboxes` are expanded further, and the root box the Morton codes are taken relative to is
/// the one already at `bvhAABBs[0]` expanded by the mesh's vertices. The face loops index the face
/// arrays by the face descriptor, so the mesh must have no removed face.
#[allow(non_snake_case)]
pub fn build_oibvh(
    mesh: &hmesh_t,
    bvhAABBs: &mut Vec<bounding_box_t>,
    bvhLeafNodeFaces: &mut Vec<fd_t>,
    face_bboxes: &mut Vec<bounding_box_t>,
    slightEnlargmentEps: f64,
) {
    let meshFaceCount = mesh.number_of_faces();
    let bvhNodeCount = get_ostensibly_implicit_bvh_size(meshFaceCount);

    // compute mesh-face bounding boxes and their centers (bvh.cpp 233-268)
    resize_default(face_bboxes, meshFaceCount as usize);
    let mut face_bbox_centers: Vec<Vec3> = vec![[0.0; 3]; meshFaceCount as usize];
    {
        let mut f = mesh.faces_begin(true);
        while f != mesh.faces_end() {
            let faceIdx = f.deref().0 as usize;
            let vertices_on_face = mesh.get_vertices_around_face(f.deref(), 0);
            for v in vertices_on_face.iter() {
                let coords = *mesh.vertex(*v);
                face_bboxes[faceIdx].expand(&coords);
            }
            let bbox = &mut face_bboxes[faceIdx];
            if slightEnlargmentEps > 0.0 {
                bbox.enlarge(slightEnlargmentEps);
            }
            let (mn, mx) = (*bbox.minimum(), *bbox.maximum());
            face_bbox_centers[f.deref().idx()] = [(mn[0] + mx[0]) / 2.0, (mn[1] + mx[1]) / 2.0, (mn[2] + mx[2]) / 2.0];
            f.inc();
        }
    }

    resize_default(bvhAABBs, bvhNodeCount as usize);
    // root bounding box (bvh.cpp 298-325: one block's local box, then expand the root with it)
    {
        let mut meshBbox_local = bounding_box_t::default();
        let mut v = mesh.vertices_begin(true);
        while v != mesh.vertices_end() {
            let coords = *mesh.vertex(v.deref());
            meshBbox_local.expand(&coords);
            v.inc();
        }
        bvhAABBs[0].expand_bbox(&meshBbox_local);
    }
    let meshBbox = bvhAABBs[0];

    // compute morton codes (bvh.cpp 329-376)
    let mut bvhLeafNodeDescriptors: Vec<(fd_t, u32)> = vec![(face_descriptor_t::default(), 0u32); meshFaceCount as usize];
    {
        let begin = mesh.faces_begin(true);
        let mut f = begin;
        while f != mesh.faces_end() {
            let faceIdx = f.deref().0 as usize;
            let face_aabb_centre = face_bbox_centers[faceIdx];
            let mn = meshBbox.minimum();
            let mx = meshBbox.maximum();
            let offset = [face_aabb_centre[0] - mn[0], face_aabb_centre[1] - mn[1], face_aabb_centre[2] - mn[2]];
            let dims = [mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]];
            let mortion_code = morton3D((offset[0] / dims[0]) as f32, (offset[1] / dims[1]) as f32, (offset[2] / dims[2]) as f32);
            let idx = f.sub(&begin) as usize; // NOTE: mesh.faces_begin() may not be the actual beginning internally
            bvhLeafNodeDescriptors[idx].0 = f.deref();
            bvhLeafNodeDescriptors[idx].1 = mortion_code;
            f.inc();
        }
    }

    // bvh.cpp 380-386: std::sort on the code alone (libc++'s order for equal codes)
    libcxx_sort::libcxx_sort(&mut bvhLeafNodeDescriptors, |a: &(fd_t, u32), b: &(fd_t, u32)| a.1 < b.1);

    resize_default(bvhLeafNodeFaces, meshFaceCount as usize);

    let leaf_level_index = get_leaf_level_from_real_leaf_count(meshFaceCount);
    let leftmost_real_node_on_leaf_level = get_level_leftmost_node(leaf_level_index);
    let rightmost_real_leaf = get_rightmost_real_leaf(leaf_level_index, meshFaceCount);
    let rightmost_real_node_on_leaf_level = get_level_rightmost_real_node(rightmost_real_leaf, leaf_level_index, leaf_level_index);

    // save leaf node info (bvh.cpp 396-436)
    for (index_on_leaf_level, it) in bvhLeafNodeDescriptors.iter().enumerate() {
        bvhLeafNodeFaces[index_on_leaf_level] = it.0;
        let implicit_idx = leftmost_real_node_on_leaf_level + index_on_leaf_level as i32;
        let memory_idx = get_node_mem_index(implicit_idx, leftmost_real_node_on_leaf_level, 0, rightmost_real_node_on_leaf_level);
        let face_bbox = face_bboxes[it.0.idx()];
        bvhAABBs[memory_idx as usize] = face_bbox;
    }

    // internal levels, bottom up (bvh.cpp 439-578)
    let mut level_index = leaf_level_index - 1;
    while level_index >= 0 {
        let rightmost_real_node_on_level = get_level_rightmost_real_node(rightmost_real_leaf, leaf_level_index, level_index);
        let leftmost_real_node_on_level = get_level_leftmost_node(level_index);
        let number_of_real_nodes_on_level = (rightmost_real_node_on_level - leftmost_real_node_on_level) + 1;

        // one block over `level_nodes_placeholder` (base_offset 0)
        for level_node_idx_iter in 0..number_of_real_nodes_on_level {
            let node_implicit_idx = leftmost_real_node_on_level + level_node_idx_iter;
            let left_child_implicit_idx = (node_implicit_idx * 2) + 1;
            let right_child_implicit_idx = (node_implicit_idx * 2) + 2;
            let is_penultimate_level = level_index == (leaf_level_index - 1);
            let rightmost_real_node_on_child_level = get_level_rightmost_real_node(rightmost_real_leaf, leaf_level_index, level_index + 1);
            let leftmost_real_node_on_child_level = get_level_leftmost_node(level_index + 1);
            let right_child_exists = right_child_implicit_idx <= rightmost_real_node_on_child_level;

            let mut node_bbox = bounding_box_t::default();
            if is_penultimate_level {
                // both children are leaves
                let left_child_index_on_level = left_child_implicit_idx - leftmost_real_node_on_child_level;
                let left_child_face = bvhLeafNodeFaces[left_child_index_on_level as usize];
                node_bbox.expand_bbox(&face_bboxes[left_child_face.idx()]);
                if right_child_exists {
                    let right_child_index_on_level = right_child_implicit_idx - leftmost_real_node_on_child_level;
                    let right_child_face = bvhLeafNodeFaces[right_child_index_on_level as usize];
                    node_bbox.expand_bbox(&face_bboxes[right_child_face.idx()]);
                }
            } else {
                // remaining internal node levels
                let left_child_memory_idx = get_node_mem_index(left_child_implicit_idx, leftmost_real_node_on_child_level, 0, rightmost_real_node_on_child_level);
                let left_child_bbox = bvhAABBs[left_child_memory_idx as usize];
                node_bbox.expand_bbox(&left_child_bbox);
                if right_child_exists {
                    let right_child_memory_idx = get_node_mem_index(right_child_implicit_idx, leftmost_real_node_on_child_level, 0, rightmost_real_node_on_child_level);
                    let right_child_bbox = bvhAABBs[right_child_memory_idx as usize];
                    node_bbox.expand_bbox(&right_child_bbox);
                }
            }

            let node_memory_idx = get_node_mem_index(node_implicit_idx, leftmost_real_node_on_level, 0, rightmost_real_node_on_level);
            bvhAABBs[node_memory_idx as usize] = node_bbox;
        }
        level_index -= 1;
    }
}

/// bvh.cpp 581-726, `intersectOIBVHs(map, srcAABBs, srcLeafFaces, cutAABBs, cutLeafFaces)`: a
/// breadth-first walk of the pairs of overlapping nodes; each pair of overlapping leaves adds the
/// cut-mesh face (offset by the source mesh's face count) to the source face's list and the source
/// face to the offset cut face's list.
#[allow(non_snake_case)]
pub fn intersectOIBVHs(
    ps_face_to_potentially_intersecting_others: &mut BTreeMap<fd_t, Vec<fd_t>>,
    srcMeshBvhAABBs: &[bounding_box_t],
    srcMeshBvhLeafNodeFaces: &[fd_t],
    cutMeshBvhAABBs: &[bounding_box_t],
    cutMeshBvhLeafNodeFaces: &[fd_t],
) {
    let mut traversalQueue: VecDeque<node_pair_t> = VecDeque::new();
    traversalQueue.push_back(node_pair_t { m_left: 0, m_right: 0 }); // left = sm BVH; right = cm BVH

    let numSrcMeshFaces = srcMeshBvhLeafNodeFaces.len() as i32;
    let numCutMeshFaces = cutMeshBvhLeafNodeFaces.len() as i32;

    let sm_bvh_leaf_level_idx = get_leaf_level_from_real_leaf_count(numSrcMeshFaces);
    let cs_bvh_leaf_level_idx = get_leaf_level_from_real_leaf_count(numCutMeshFaces);

    let sm_bvh_rightmost_real_leaf = get_rightmost_real_leaf(sm_bvh_leaf_level_idx, numSrcMeshFaces);
    let cs_bvh_rightmost_real_leaf = get_rightmost_real_leaf(cs_bvh_leaf_level_idx, numCutMeshFaces);

    loop {
        let ct_front_node = *traversalQueue.front().expect("non-empty queue");

        let sm_bvh_node_implicit_idx = ct_front_node.m_left;
        let sm_bvh_node_level_idx = get_level_from_implicit_idx(sm_bvh_node_implicit_idx);
        let sm_bvh_node_is_leaf = sm_bvh_node_level_idx == sm_bvh_leaf_level_idx;
        let sm_bvh_node_level_leftmost_node = get_level_leftmost_node(sm_bvh_node_level_idx);
        let mut sm_node_face = hmesh_t::null_face();
        let sm_bvh_node_level_rightmost_node = get_level_rightmost_real_node(sm_bvh_rightmost_real_leaf, sm_bvh_leaf_level_idx, sm_bvh_node_level_idx);
        let sm_bvh_node_mem_idx = get_node_mem_index(sm_bvh_node_implicit_idx, sm_bvh_node_level_leftmost_node, 0, sm_bvh_node_level_rightmost_node);
        let sm_bvh_node_bbox = srcMeshBvhAABBs[sm_bvh_node_mem_idx as usize];
        if sm_bvh_node_is_leaf {
            let sm_bvh_node_idx_on_level = sm_bvh_node_implicit_idx - sm_bvh_node_level_leftmost_node;
            sm_node_face = srcMeshBvhLeafNodeFaces[sm_bvh_node_idx_on_level as usize];
        }

        let cs_bvh_node_implicit_idx = ct_front_node.m_right;
        let cs_bvh_node_level_idx = get_level_from_implicit_idx(cs_bvh_node_implicit_idx);
        let cs_bvh_node_level_leftmost_node = get_level_leftmost_node(cs_bvh_node_level_idx);
        let cs_bvh_node_is_leaf = cs_bvh_node_level_idx == cs_bvh_leaf_level_idx;
        let mut cs_node_face = hmesh_t::null_face();
        let cs_bvh_node_level_rightmost_node = get_level_rightmost_real_node(cs_bvh_rightmost_real_leaf, cs_bvh_leaf_level_idx, cs_bvh_node_level_idx);
        let cs_bvh_node_mem_idx = get_node_mem_index(cs_bvh_node_implicit_idx, cs_bvh_node_level_leftmost_node, 0, cs_bvh_node_level_rightmost_node);
        let cs_bvh_node_bbox = cutMeshBvhAABBs[cs_bvh_node_mem_idx as usize];
        if cs_bvh_node_is_leaf {
            let cs_bvh_node_idx_on_level = cs_bvh_node_implicit_idx - cs_bvh_node_level_leftmost_node;
            cs_node_face = cutMeshBvhLeafNodeFaces[cs_bvh_node_idx_on_level as usize];
        }

        let haveOverlap = intersect_bounding_boxes(&sm_bvh_node_bbox, &cs_bvh_node_bbox);

        if haveOverlap {
            if cs_bvh_node_is_leaf && sm_bvh_node_is_leaf {
                let cs_node_face_offsetted = face_descriptor_t(cs_node_face.0.wrapping_add(numSrcMeshFaces as u32));
                ps_face_to_potentially_intersecting_others.entry(sm_node_face).or_default().push(cs_node_face_offsetted);
                ps_face_to_potentially_intersecting_others.entry(cs_node_face_offsetted).or_default().push(sm_node_face);
            } else if sm_bvh_node_is_leaf && !cs_bvh_node_is_leaf {
                let cs_bvh_node_left_child_implicit_idx = (cs_bvh_node_implicit_idx * 2) + 1;
                let cs_bvh_node_right_child_implicit_idx = (cs_bvh_node_implicit_idx * 2) + 2;
                let rightmost_real_node_on_child_level = get_level_rightmost_real_node(cs_bvh_rightmost_real_leaf, cs_bvh_leaf_level_idx, cs_bvh_node_level_idx + 1);
                let right_child_is_real = cs_bvh_node_right_child_implicit_idx <= rightmost_real_node_on_child_level;
                traversalQueue.push_back(node_pair_t { m_left: sm_bvh_node_implicit_idx, m_right: cs_bvh_node_left_child_implicit_idx });
                if right_child_is_real {
                    traversalQueue.push_back(node_pair_t { m_left: sm_bvh_node_implicit_idx, m_right: cs_bvh_node_right_child_implicit_idx });
                }
            } else if !sm_bvh_node_is_leaf && cs_bvh_node_is_leaf {
                let sm_bvh_node_left_child_implicit_idx = (sm_bvh_node_implicit_idx * 2) + 1;
                let sm_bvh_node_right_child_implicit_idx = (sm_bvh_node_implicit_idx * 2) + 2;
                let rightmost_real_node_on_child_level = get_level_rightmost_real_node(sm_bvh_rightmost_real_leaf, sm_bvh_leaf_level_idx, sm_bvh_node_level_idx + 1);
                let right_child_is_real = sm_bvh_node_right_child_implicit_idx <= rightmost_real_node_on_child_level;
                traversalQueue.push_back(node_pair_t { m_left: sm_bvh_node_left_child_implicit_idx, m_right: cs_bvh_node_implicit_idx });
                if right_child_is_real {
                    traversalQueue.push_back(node_pair_t { m_left: sm_bvh_node_right_child_implicit_idx, m_right: cs_bvh_node_implicit_idx });
                }
            } else {
                // both nodes are internal
                let sm_bvh_node_left_child_implicit_idx = (sm_bvh_node_implicit_idx * 2) + 1;
                let sm_bvh_node_right_child_implicit_idx = (sm_bvh_node_implicit_idx * 2) + 2;
                let cs_bvh_node_left_child_implicit_idx = (cs_bvh_node_implicit_idx * 2) + 1;
                let cs_bvh_node_right_child_implicit_idx = (cs_bvh_node_implicit_idx * 2) + 2;

                let sm_rightmost_real_node_on_child_level = get_level_rightmost_real_node(sm_bvh_rightmost_real_leaf, sm_bvh_leaf_level_idx, sm_bvh_node_level_idx + 1);
                let sm_right_child_is_real = sm_bvh_node_right_child_implicit_idx <= sm_rightmost_real_node_on_child_level;
                let cs_rightmost_real_node_on_child_level = get_level_rightmost_real_node(cs_bvh_rightmost_real_leaf, cs_bvh_leaf_level_idx, cs_bvh_node_level_idx + 1);
                let cs_right_child_is_real = cs_bvh_node_right_child_implicit_idx <= cs_rightmost_real_node_on_child_level;

                traversalQueue.push_back(node_pair_t { m_left: sm_bvh_node_left_child_implicit_idx, m_right: cs_bvh_node_left_child_implicit_idx });
                if cs_right_child_is_real {
                    traversalQueue.push_back(node_pair_t { m_left: sm_bvh_node_left_child_implicit_idx, m_right: cs_bvh_node_right_child_implicit_idx });
                }
                if sm_right_child_is_real {
                    traversalQueue.push_back(node_pair_t { m_left: sm_bvh_node_right_child_implicit_idx, m_right: cs_bvh_node_left_child_implicit_idx });
                    if cs_right_child_is_real {
                        traversalQueue.push_back(node_pair_t { m_left: sm_bvh_node_right_child_implicit_idx, m_right: cs_bvh_node_right_child_implicit_idx });
                    }
                }
            }
        }

        traversalQueue.pop_front(); // rm ct_front_node
        if traversalQueue.is_empty() {
            break;
        }
    }
}
