//! mcut's include/mcut/internal/cdt/cdt.h: the helpers around the triangulator (triangles by
//! vertex, duplicate points, edge remapping, the edge sets and maps, `check_topology`). The
//! unordered containers it returns keep libc++'s iteration order (`libcxx_hash_table`).

use std::collections::HashMap;

use crate::cdt::triangulate::triangulator_t;
use crate::cdt::utils::{edge_get_v1, edge_get_v2, edge_make, edge_t, get_x_coord_vec2d, get_y_coord_vec2d, hash_edge_t, triangle_t, NULL_NEIGHBOUR};
use crate::libcxx_hash_table::libcxx_hash_table;

/// `std::hash<cdt::edge_t>` as a `size_t`
fn hash_edge_usize(e: &edge_t) -> usize {
    hash_edge_t(e) as usize
}
use crate::math::Vec2;

/// cdt.h 46-63, `get_vertex_to_triangles_map(triangles, verticesSize)`
pub fn get_vertex_to_triangles_map(triangles: &[triangle_t], vertices_size: u32) -> Vec<Vec<u32>> {
    let mut map: Vec<Vec<u32>> = vec![Vec::new(); vertices_size as usize];
    for (i, triangle) in triangles.iter().enumerate() {
        for vertex_index in triangle.vertices.iter() {
            map[*vertex_index as usize].push(i as u32);
        }
    }
    map
}

/// cdt.h 73-76, `duplicates_info_t`
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct duplicates_info_t {
    /// vertex index mapping
    pub mapping: Vec<usize>,
    /// duplicates' indices
    pub duplicates: Vec<usize>,
}

/// cdt.h 83-112, `remove_at(first, last, ii_first, ii_last)`: removes the elements at the sorted
/// unique indices, keeping the others in order; returns the new length
pub fn remove_at<T: Clone>(v: &mut [T], indices: &[usize]) -> usize {
    let last = v.len();
    if indices.is_empty() {
        return last; // no indices-to-remove are given
    }
    let mut destination = indices[0];
    let mut ii = 0usize;
    while ii != indices.len() {
        // advance to an index after a chunk of elements-to-keep
        let mut cur = indices[ii];
        ii += 1;
        while ii != indices.len() {
            let nxt = indices[ii];
            if nxt - cur > 1 {
                break;
            }
            cur = nxt;
            ii += 1;
        }
        // move the chunk of elements-to-keep to new destination
        let source_first = indices[ii - 1] + 1;
        let source_last = if ii != indices.len() { indices[ii] } else { last };
        for k in source_first..source_last {
            v[destination + (k - source_first)] = v[k].clone();
        }
        destination += source_last - source_first;
    }
    destination
}

/// cdt.h 133-170, `find_duplicates(first, last, get_x_coord, get_y_coord)`: a point equal (by
/// value: `vec2_::operator==`, so -0 equals +0 and a NaN equals nothing) to an earlier one maps to
/// that one's new index and is listed as a duplicate. The `std::unordered_map`'s iteration order
/// is never read, so a hash map keyed by the canonical bits gives the same result.
pub fn find_duplicates(vertices: &[Vec2]) -> duplicates_info_t {
    let mut unique_verts: HashMap<(u64, u64), usize> = HashMap::new(); // position to index map
    let vertices_size = vertices.len();
    let mut di = duplicates_info_t { mapping: vec![0; vertices_size], duplicates: Vec::new() };
    let canon = |x: f64| -> u64 {
        if x == 0.0 {
            0
        } else {
            x.to_bits()
        }
    };
    let mut i_out = 0usize;
    for (i_in, v) in vertices.iter().enumerate() {
        let (x, y) = (get_x_coord_vec2d(v), get_y_coord_vec2d(v));
        if x.is_nan() || y.is_nan() {
            // never equal to a key: always inserted as new
            di.mapping[i_in] = i_out;
            i_out += 1;
            continue;
        }
        let key = (canon(x), canon(y));
        if let Some(&existing) = unique_verts.get(&key) {
            di.mapping[i_in] = existing; // found a duplicate
            di.duplicates.push(i_in);
            continue;
        }
        unique_verts.insert(key, i_out);
        di.mapping[i_in] = i_out;
        i_out += 1;
    }
    di
}

/// cdt.h 181-193, `remove_duplicates(vertices, duplicates)`
pub fn remove_duplicates_at<T: Clone>(vertices: &mut Vec<T>, duplicates: &[usize]) {
    let n = remove_at(vertices, duplicates);
    vertices.truncate(n);
}

/// cdt.h 202-213, `remove_duplicates(vertices)`
pub fn remove_duplicates(vertices: &mut Vec<Vec2>) -> duplicates_info_t {
    let di = find_duplicates(vertices);
    remove_duplicates_at(vertices, &di.duplicates);
    di
}

/// cdt.h 234-273, `remap_edges(edges, mapping)`
pub fn remap_edges(edges: &mut [edge_t], mapping: &[usize]) {
    for e in edges.iter_mut() {
        *e = edge_make(mapping[edge_get_v1(e) as usize] as u32, mapping[edge_get_v2(e) as usize] as u32);
    }
}

/// cdt.h 304-358, `remove_duplicates_and_remap_edges(vertices, edges)`
pub fn remove_duplicates_and_remap_edges(vertices: &mut Vec<Vec2>, edges: &mut [edge_t]) -> duplicates_info_t {
    let di = find_duplicates(vertices);
    remove_duplicates_at(vertices, &di.duplicates);
    remap_edges(edges, &di.mapping);
    di
}

/// cdt.h 361-372, `extract_edges_from_triangles(triangles)`: each triangle's three edges, in a
/// `std::unordered_set<edge_t>`
pub fn extract_edges_from_triangles(triangles: &[triangle_t]) -> libcxx_hash_table<edge_t, ()> {
    let mut edges = libcxx_hash_table::<edge_t, ()>::new(hash_edge_usize);
    for t in triangles {
        edges.insert(&edge_t::new(t.vertices[0], t.vertices[1]), ());
        edges.insert(&edge_t::new(t.vertices[1], t.vertices[2]), ());
        edges.insert(&edge_t::new(t.vertices[2], t.vertices[0]), ());
    }
    edges
}

/// cdt.h 379-397, `edge_to_pieces_mapping(pieceToOriginals)`: the inverse map, built in the
/// source's iteration order
pub fn edge_to_pieces_mapping(piece_to_originals: &libcxx_hash_table<edge_t, Vec<edge_t>>) -> libcxx_hash_table<edge_t, Vec<edge_t>> {
    let mut original_to_pieces = libcxx_hash_table::<edge_t, Vec<edge_t>>::new(hash_edge_usize);
    for (piece, originals) in piece_to_originals.items() {
        for orig in originals.iter() {
            original_to_pieces.entry(orig).push(piece);
        }
    }
    original_to_pieces
}

/// cdt.h 406-478, `get_edge_to_split_vertices_map(edgeToPieces, vertices)`: for each original
/// edge, the vertices splitting it ordered along its longer coordinate (libc++'s `std::sort` on the
/// coordinate, then `std::unique` on the (vertex, coordinate) pairs, the two ends dropped)
pub fn get_edge_to_split_vertices_map(edge_to_pieces: &libcxx_hash_table<edge_t, Vec<edge_t>>, vertices: &[Vec2]) -> libcxx_hash_table<edge_t, Vec<u32>> {
    let mut edge_to_split_verts = libcxx_hash_table::<edge_t, Vec<u32>>::new(hash_edge_usize);
    for (e, pieces) in edge_to_pieces.items() {
        let d_x = vertices[e.v2() as usize][0] - vertices[e.v1() as usize][0];
        let d_y = vertices[e.v2() as usize][1] - vertices[e.v1() as usize][1];
        let is_x = d_x.abs() >= d_y.abs(); // X-coord longer
        let is_ascending = if is_x { d_x >= 0.0 } else { d_y >= 0.0 }; // Longer coordinate ascends
        let mut split_verts: Vec<(u32, f64)> = Vec::with_capacity(pieces.len() + 1);
        for it in pieces.iter() {
            for v in [it.v1(), it.v2()] {
                let c = if is_x { vertices[v as usize][0] } else { vertices[v as usize][1] };
                split_verts.push((v, if is_ascending { c } else { -c }));
            }
        }
        // sort by longest coordinate
        libcxx_sort::libcxx_sort(&mut split_verts, |a: &(u32, f64), b: &(u32, f64)| a.1 < b.1);
        // remove duplicates
        split_verts.dedup();
        let mut val: Vec<u32> = Vec::with_capacity(split_verts.len());
        if split_verts.len() >= 2 {
            for it in split_verts[1..split_verts.len() - 1].iter() {
                val.push(it.0);
            }
        }
        edge_to_split_verts.insert(&e, val);
    }
    edge_to_split_verts
}

/// cdt.h 511-553, `check_topology(cdt)`: every vertex's triangles hold it, neighbour links are
/// mutual, every triangle is in its vertices' lists (the lists rebuilt when finalised)
pub fn check_topology(cdt: &triangulator_t) -> bool {
    let vert_tris: Vec<Vec<u32>> = if cdt.is_finalized() { get_vertex_to_triangles_map(&cdt.triangles, cdt.vertices.len() as u32) } else { cdt.vert_tris.clone() };
    for i_v in 0..cdt.vertices.len() as u32 {
        for it in vert_tris[i_v as usize].iter() {
            if !cdt.triangles[*it as usize].vertices.contains(&i_v) {
                return false;
            }
        }
    }
    for (i_t, t) in cdt.triangles.iter().enumerate() {
        for it in t.neighbors.iter() {
            if *it == NULL_NEIGHBOUR {
                continue;
            }
            if !cdt.triangles[*it as usize].neighbors.contains(&(i_t as u32)) {
                return false;
            }
        }
    }
    for (i_t, t) in cdt.triangles.iter().enumerate() {
        for it in t.vertices.iter() {
            if !vert_tris[*it as usize].contains(&(i_t as u32)) {
                return false;
            }
        }
    }
    true
}
