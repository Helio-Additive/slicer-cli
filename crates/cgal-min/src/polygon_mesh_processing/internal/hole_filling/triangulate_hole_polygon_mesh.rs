//! CGAL/Polygon_mesh_processing/internal/Hole_filling/Triangulate_hole_polygon_mesh.h (CGAL 5.4):
//! `Tracer_polyhedron` (the patch of the lookup table added to the mesh) and
//! `triangulate_hole_polygon_mesh` with `use_cdt == false` (the default of every libslic3r call),
//! with or without the Delaunay search space.

use std::collections::BTreeMap;

use crate::boost::graph::euler_operations as euler;
use crate::polygon_mesh_processing::internal::hole_filling::triangulate_hole_polyline::{
    triangulate_hole_polyline, Is_valid_existing_edges_and_degenerate_triangle, Lookup_table, Tracer, Weight_calculator, Weight_min_max_dihedral_and_area,
};
use crate::surface_mesh::{Point_3, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

/// Triangulate_hole_polygon_mesh.h:32-87 `Tracer_polyhedron<PolygonMesh, OutputIterator>`: adds
/// the faces of the patch to the mesh, in the order of the recursion, and appends each to `out`
pub struct Tracer_polyhedron<'a> {
    pub out: &'a mut Vec<SM_Face_index>,
    pub pmesh: &'a mut Surface_mesh,
    pub p: &'a [SM_Halfedge_index],
}

impl Tracer_polyhedron<'_> {
    /// Triangulate_hole_polygon_mesh.h:43-85 `operator()(lambda, i, k, last)`
    pub fn call(&mut self, lambda: &Lookup_table<i32>, i: i32, k: i32, last: bool) -> SM_Halfedge_index {
        if i + 1 == k {
            return self.p[(i + 1) as usize];
        }

        let mut h: SM_Halfedge_index;
        if i + 2 == k {
            if last {
                h = self.p[(i + 1) as usize];
                euler::fill_hole(h, self.pmesh);
            } else {
                let a = self.pmesh.prev(self.p[(i + 1) as usize]);
                h = euler::add_face_to_border(a, self.p[(i + 2) as usize], self.pmesh);
            }

            self.out.push(self.pmesh.face(h));
            self.pmesh.opposite(h)
        } else {
            let la = *lambda.get(i, k);
            h = self.call(lambda, i, la, false);
            let g = self.call(lambda, la, k, false);

            if last {
                h = g;
                euler::fill_hole(g, self.pmesh);
            } else {
                let a = self.pmesh.prev(h);
                h = euler::add_face_to_border(a, g, self.pmesh);
            }

            self.out.push(self.pmesh.face(h));
            self.pmesh.opposite(h)
        }
    }
}

impl Tracer for Tracer_polyhedron<'_> {
    fn trace(&mut self, lambda: &Lookup_table<i32>, i: i32, k: i32) {
        self.call(lambda, i, k, true);
    }
}

/// Triangulate_hole_polygon_mesh.h:90-198 `triangulate_hole_polygon_mesh(pmesh, border_halfedge,
/// out, vpmap, use_delaunay_triangulation, k, use_cdt, max_squared_distance)` with
/// `use_delaunay_triangulation == false` and `use_cdt == false`: the hole's points `P`, the third
/// points `Q` of its border edges' faces, the edges between boundary vertices that are not
/// neighbours on the boundary, then the patch over the whole search space. Returns the weight of
/// the patch (`NOT_VALID()` with no output when a boundary vertex repeats or no patch is valid);
/// the new faces are appended to `out`.
pub fn triangulate_hole_polygon_mesh_all_space(pmesh: &mut Surface_mesh, border_halfedge: SM_Halfedge_index, out: &mut Vec<SM_Face_index>) -> Weight_min_max_dihedral_and_area {
    triangulate_hole_polygon_mesh(pmesh, border_halfedge, out, false, None)
}

/// Triangulate_hole_polygon_mesh.h:90-198 `triangulate_hole_polygon_mesh(pmesh, border_halfedge,
/// out, vpmap, use_delaunay_triangulation, k, use_cdt, max_squared_distance)` with `use_cdt ==
/// false`: as `triangulate_hole_polygon_mesh_all_space`, the patch searched by
/// `triangulate_hole_polyline(P, Q, tracer, WC, use_delaunay_triangulation)` (the Delaunay search
/// space first when asked, the whole space when it finds nothing). `cell_block_address_ranks`: the
/// allocator's order of the Delaunay triangulation's cell blocks (`None`: increasing addresses).
pub fn triangulate_hole_polygon_mesh(
    pmesh: &mut Surface_mesh,
    border_halfedge: SM_Halfedge_index,
    out: &mut Vec<SM_Face_index>,
    use_delaunay_triangulation: bool,
    cell_block_address_ranks: Option<Vec<usize>>,
) -> Weight_min_max_dihedral_and_area {
    let mut p: Vec<Point_3> = Vec::new();
    let mut q: Vec<Point_3> = Vec::new();
    let mut p_edges: Vec<SM_Halfedge_index> = Vec::new();
    let mut vertex_map: BTreeMap<SM_Vertex_index, i32> = BTreeMap::new();

    let mut id: i32 = 0;
    for circ in pmesh.halfedges_around_face(border_halfedge) {
        p.push(pmesh.point(pmesh.target(circ)));
        q.push(pmesh.point(pmesh.target(pmesh.next(pmesh.opposite(pmesh.next(circ))))));
        p_edges.push(circ);
        let t = pmesh.target(circ);
        let inserted = if let std::collections::btree_map::Entry::Vacant(v) = vertex_map.entry(t) {
            v.insert(id);
            true
        } else {
            false
        };
        id += 1;
        if !inserted {
            // CGAL_warning_msg(false, "Returning no output. Non-manifold vertex is found on boundary!")
            return Weight_min_max_dihedral_and_area::not_valid();
        }
    }

    // existing_edges contains neighborhood information between boundary vertices
    // more precisely if v_i is neighbor to any other vertex than v_(i-1) and v_(i+1),
    // this edge is put into existing_edges
    let mut existing_edges: Vec<(i32, i32)> = Vec::new();
    for (&v, &v_it_id) in vertex_map.iter() {
        let v_it_prev = if v_it_id == 0 { id - 1 } else { v_it_id - 1 };
        let v_it_next = if v_it_id == id - 1 { 0 } else { v_it_id + 1 };

        for circ_vertex in pmesh.halfedges_around_target(pmesh.halfedge_v(v)) {
            if let Some(&v_it_neigh_id) = vertex_map.get(&pmesh.source(circ_vertex)) {
                //other endpoint found in the map
                if v_it_neigh_id != v_it_prev && v_it_neigh_id != v_it_next {
                    //there is an edge incident to v_it, which is not next or previous
                    //from vertex_map (checked by comparing IDs)
                    if v_it_id < v_it_neigh_id {
                        // to include each edge only once
                        existing_edges.push((v_it_id, v_it_neigh_id));
                    }
                }
            }
        }
    }

    let is_valid = Is_valid_existing_edges_and_degenerate_triangle::new(existing_edges);
    let wc = Weight_calculator { is_valid };

    // fill hole using polyline function, with custom tracer for PolygonMesh
    let mut tracer = Tracer_polyhedron { out, pmesh, p: &p_edges };

    triangulate_hole_polyline(&p, &q, &mut tracer, &wc, use_delaunay_triangulation, cell_block_address_ranks)
}
