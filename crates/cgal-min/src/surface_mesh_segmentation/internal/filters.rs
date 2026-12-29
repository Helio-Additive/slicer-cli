//! CGAL 5.4 Surface_mesh_segmentation/internal/Filters.h: smoothing of per-face values over a
//! window of neighbouring faces (`Bilateral_filtering`, `Median_filtering`) and the two neighbour
//! selectors, on cgal-min's `Surface_mesh` with the values in a vector indexed by face.

use std::collections::{BTreeMap, VecDeque};

use crate::surface_mesh::{SM_Face_index, Surface_mesh};

/// Filters.h 229-277, `Neighbor_selector_by_edge`: the faces within `max_level` edge steps, with
/// their level, breadth first (a face keeps the level it was first reached with)
pub fn neighbor_selector_by_edge(polyhedron: &Surface_mesh, facet: SM_Face_index, max_level: usize, neighbors: &mut BTreeMap<SM_Face_index, usize>) {
    let mut facet_queue: VecDeque<(SM_Face_index, usize)> = VecDeque::new();
    facet_queue.push_back((facet, 0));
    neighbors.entry(facet).or_insert(0);
    if max_level == 0 {
        return;
    }
    while let Some(&pair) = facet_queue.front() {
        let start = polyhedron.halfedge(pair.0);
        let mut h = start;
        loop {
            let of = polyhedron.face(polyhedron.opposite(h));
            if of != Surface_mesh::null_face() {
                let new_pair = (of, pair.1 + 1);
                let inserted = if neighbors.contains_key(&of) {
                    false
                } else {
                    neighbors.insert(of, new_pair.1);
                    true
                };
                if inserted && new_pair.1 < max_level {
                    facet_queue.push_back(new_pair);
                }
            }
            h = polyhedron.next(h);
            if h == start {
                break;
            }
        }
        facet_queue.pop_front();
    }
}

/// Filters.h 280-332, `Neighbor_selector_by_vertex`: the faces within `max_level` vertex steps.
/// As in CGAL, it tests the face of each halfedge around a vertex but inserts the face across it
/// (a border would put the null face in the map, which CGAL then reads as a value: only closed
/// meshes are meaningful here).
pub fn neighbor_selector_by_vertex(polyhedron: &Surface_mesh, facet: SM_Face_index, max_level: usize, neighbors: &mut BTreeMap<SM_Face_index, usize>) {
    let mut facet_queue: VecDeque<(SM_Face_index, usize)> = VecDeque::new();
    facet_queue.push_back((facet, 0));
    neighbors.entry(facet).or_insert(0);
    if max_level == 0 {
        return;
    }
    while let Some(&pair) = facet_queue.front() {
        let facet_front = pair.0;
        let first = polyhedron.halfedge(facet_front);
        let mut edge = first;
        loop {
            // for each vertex loop on incoming edges
            for vh in polyhedron.halfedges_around_target(edge) {
                if polyhedron.face(vh) != Surface_mesh::null_face() {
                    let nf = polyhedron.face(polyhedron.opposite(vh));
                    let new_pair = (nf, pair.1 + 1);
                    let inserted = if neighbors.contains_key(&nf) {
                        false
                    } else {
                        neighbors.insert(nf, new_pair.1);
                        true
                    };
                    if inserted && new_pair.1 < max_level {
                        facet_queue.push_back(new_pair);
                    }
                }
            }
            edge = polyhedron.next(edge);
            if edge == first {
                break;
            }
        }
        facet_queue.pop_front();
    }
}

/// Filters.h 132-135, `Bilateral_filtering::gaussian_function(value, deviation)`
fn gaussian_function(value: f64, deviation: f64) -> f64 {
    let q = value / deviation;
    (-0.5 * (q * q)).exp()
}

/// Filters.h 42-136, `Bilateral_filtering<Polyhedron, Neighbor_selector_by_edge>::operator()(mesh,
/// window_size, values, spatial_parameter, range_parameter)`: each face's value replaced by the
/// average of its window weighted by a spatial Gaussian (of the level) and a range Gaussian (of the
/// value difference; 1.5 times the window's deviation by default, the value kept when that is 0).
/// As in CGAL, a given spatial parameter is ignored in favour of the range parameter.
pub fn bilateral_filtering(mesh: &Surface_mesh, window_size: usize, values: &mut [f64], spatial_parameter: Option<f64>, range_parameter: Option<f64>) {
    let spatial_parameter_actual = match spatial_parameter {
        None => window_size as f64 / 2.0,
        Some(_) => range_parameter.expect("Filters.h 72 reads the range parameter here"),
    };
    let mut smoothed_values: Vec<f64> = Vec::with_capacity(mesh.number_of_faces() as usize);
    for facet in mesh.faces() {
        let mut neighbors: BTreeMap<SM_Face_index, usize> = BTreeMap::new();
        neighbor_selector_by_edge(mesh, facet, window_size, &mut neighbors); // gather neighbors in the window
        let current_sdf_value = values[facet.idx() as usize];
        let range_parameter_actual;
        match range_parameter {
            None => {
                let mut deviation = 0.0f64;
                for (f, _) in neighbors.iter() {
                    let d = values[f.idx() as usize] - current_sdf_value;
                    deviation += d * d; // CGAL::square, a call: not fused with the sum
                }
                deviation = (deviation / neighbors.len() as f64).sqrt();
                if deviation == 0.0 {
                    smoothed_values.push(current_sdf_value);
                    continue;
                }
                range_parameter_actual = 1.5 * deviation;
            }
            Some(r) => range_parameter_actual = r,
        }
        let mut total_sdf_value = 0.0f64;
        let mut total_weight = 0.0f64;
        for (f, level) in neighbors.iter() {
            let spatial_weight = gaussian_function(*level as f64, spatial_parameter_actual);
            let range_weight = gaussian_function(values[f.idx() as usize] - current_sdf_value, range_parameter_actual);
            let weight = spatial_weight * range_weight;
            // total_sdf_value += get(values, f) * weight: fused
            total_sdf_value = values[f.idx() as usize].mul_add(weight, total_sdf_value);
            total_weight += weight;
        }
        smoothed_values.push(total_sdf_value / total_weight);
    }
    for (facet, v) in mesh.faces().zip(smoothed_values.iter()) {
        values[facet.idx() as usize] = *v;
    }
}

/// Filters.h 138-190, `Median_filtering<Polyhedron, Neighbor_selector_by_vertex>::operator()(mesh,
/// window_size, values)`: the median of each face's window (libc++'s `nth_element`; for an even
/// count the mean of it and the largest value below it). As in CGAL 5.4 the write-back loop never
/// advances its iterator, so every face receives the first face's median.
pub fn median_filtering(mesh: &Surface_mesh, window_size: usize, values: &mut [f64]) {
    let mut smoothed_values: Vec<f64> = Vec::with_capacity(mesh.number_of_faces() as usize);
    for facet in mesh.faces() {
        let mut neighbors: BTreeMap<SM_Face_index, usize> = BTreeMap::new();
        neighbor_selector_by_vertex(mesh, facet, window_size, &mut neighbors);
        let mut neighbor_values: Vec<f64> = neighbors.keys().map(|f| values[f.idx() as usize]).collect();
        let half_neighbor_count = neighbor_values.len() / 2;
        let len = neighbor_values.len();
        crate::libcxx_nth_element::libcxx_nth_element(&mut neighbor_values, 0, half_neighbor_count, len, &mut |a: &f64, b: &f64| a < b);
        let mut median_sdf = neighbor_values[half_neighbor_count];
        if neighbor_values.len() % 2 == 0 {
            // std::max_element: the first of the largest
            let mut m = neighbor_values[0];
            for v in neighbor_values[1..half_neighbor_count].iter() {
                if m < *v {
                    m = *v;
                }
            }
            median_sdf += m;
            median_sdf /= 2.0;
        }
        smoothed_values.push(median_sdf);
    }
    if let Some(first) = smoothed_values.first().copied() {
        for facet in mesh.faces() {
            values[facet.idx() as usize] = first;
        }
    }
}
