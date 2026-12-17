//! CGAL 5.4's `Corefinement::Intersection_of_triangle_meshes` run as the corefinement runs it
//! (`functor(Emptyset_iterator(), true, true)`) against cgal-min's on the vectors of
//! tests/data/intersection_of_triangle_meshes/gen.cpp: every call the class makes to its visitor,
//! in order (new nodes with their ids, types, halfedges and flags, the coplanar node count, the
//! graph with each node's degree and neighbours, the polylines' starts and nodes), then each node's
//! approximation bounds and `nodes[i]`, all bit-equal. The box vectors' address order of each
//! filter call is taken from the generator (the module's FIDELITY-NOTE).

use std::io::Read;

use cgal_min::polygon_mesh_processing::internal::corefinement::intersection_impl::{Graph_node, Intersection_of_triangle_meshes, Node_visitor};
use cgal_min::polygon_mesh_processing::internal::corefinement::intersection_nodes::Intersection_nodes;
use cgal_min::polygon_mesh_processing::internal::corefinement::intersection_type::Intersection_type;
use cgal_min::polygon_mesh_processing::polygon_soup_to_polygon_mesh::polygon_soup_to_polygon_mesh;
use cgal_min::surface_mesh::{Point_3, SM_Halfedge_index, Surface_mesh};

#[derive(Default)]
struct Rec_visitor {
    out: Vec<String>,
}

impl Rec_visitor {
    fn push(&mut self, s: String) {
        self.out.extend(s.split(' ').map(|t| t.to_string()));
    }
}

impl Node_visitor for Rec_visitor {
    fn new_node_added(&mut self, _tms: [&Surface_mesh; 2], node_id: usize, type_: Intersection_type, h_1: SM_Halfedge_index, h_2: SM_Halfedge_index, tm_of_h_1: usize, tm_of_h_2: usize, is_target_coplanar: bool, is_source_coplanar: bool) {
        self.push(format!("n {} {} {} {} {} {} {} {}", node_id, type_ as i32, h_1.idx(), h_2.idx(), tm_of_h_1, tm_of_h_2, is_target_coplanar as i32, is_source_coplanar as i32));
    }
    fn annotate_graph(&mut self, _tms: [&Surface_mesh; 2], graph: &mut Vec<Graph_node>) {
        let mut s = format!("g {}", graph.len());
        for n in graph.iter() {
            s += &format!(" {} {}", n.degree, n.neighbors.len());
            for j in &n.neighbors {
                s += &format!(" {j}");
            }
        }
        self.push(s);
    }
    fn set_number_of_intersection_points_from_coplanar_faces(&mut self, n: usize) {
        self.push(format!("c {n}"));
    }
    fn start_new_polyline(&mut self, i: usize, j: usize) {
        self.push(format!("s {i} {j}"));
    }
    fn add_node_to_polyline(&mut self, j: usize) {
        self.push(format!("a {j}"));
    }
    fn input_have_coplanar_faces(&mut self) {
        self.push("h".to_string());
    }
    fn finalize(&mut self, nodes: &mut Intersection_nodes, _tm1: &Surface_mesh, _tm2: &Surface_mesh) {
        let mut s = format!("f {}", nodes.size());
        for i in 0..nodes.size() {
            let a = nodes.exact_node(i).approx();
            for c in &a {
                s += &format!(" {:x} {:x}", c.inf().to_bits(), c.sup().to_bits());
            }
        }
        for i in 0..nodes.size() {
            let p = nodes.get(i);
            s += &format!(" {:x} {:x} {:x}", p[0].to_bits(), p[1].to_bits(), p[2].to_bits());
        }
        self.push(s);
    }
}

#[test]
fn intersection_of_triangle_meshes_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/intersection_of_triangle_meshes/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut nodes, mut coplanar_cases, mut polylines, mut si) = (0usize, 0usize, 0usize, 0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("case"));
        let case: usize = t.next().unwrap().parse().unwrap();
        let tm1_lt_tm2 = t.next() == Some("1");
        let mut meshes = Vec::new();
        for _ in 0..2 {
            let np: usize = t.next().unwrap().parse().unwrap();
            let points: Vec<Point_3> = (0..np)
                .map(|_| {
                    let mut c = [0.0; 3];
                    for x in c.iter_mut() {
                        *x = f64::from_bits(u64::from_str_radix(t.next().unwrap(), 16).unwrap());
                    }
                    c
                })
                .collect();
            let nf: usize = t.next().unwrap().parse().unwrap();
            let polygons: Vec<Vec<usize>> = (0..nf)
                .map(|_| {
                    let n: usize = t.next().unwrap().parse().unwrap();
                    (0..n).map(|_| t.next().unwrap().parse().unwrap()).collect()
                })
                .collect();
            let mut m = Surface_mesh::new();
            polygon_soup_to_polygon_mesh(&points, &polygons, &mut m);
            meshes.push(m);
        }
        assert_eq!(t.next(), Some("boxes"));
        let o1 = t.next() == Some("1");
        let o2 = t.next() == Some("1");
        let want: Vec<&str> = t.collect();
        assert_eq!(want.last(), Some(&"end"));
        let want = &want[..want.len() - 1];

        let mut functor = Intersection_of_triangle_meshes::new(&meshes[0], &meshes[1], tm1_lt_tm2, Rec_visitor::default());
        functor.face_boxes_below_edge_boxes = [o1, o2];
        let res = functor.run(true, true);
        let mut got = std::mem::take(&mut functor.visitor.out);
        if res.is_err() {
            got.push("si".to_string());
            si += 1;
        }
        for (j, w) in want.iter().enumerate() {
            assert!(j < got.len(), "case {case}: the port stops at token {j} of {} (want {w})", want.len());
            assert_eq!(got[j], *w, "case {case}: token {j} (context {:?})", &want[j.saturating_sub(8)..j.min(want.len())]);
        }
        assert_eq!(got.len(), want.len(), "case {case}: token count");
        cases += 1;
        nodes += functor.nodes.size();
        coplanar_cases += (!functor.coplanar_faces.is_empty()) as usize;
        polylines += got.iter().filter(|s| *s == "s").count();
    }
    assert_eq!(cases, 480);
    eprintln!("intersection_of_triangle_meshes: {cases} mesh pairs ({coplanar_cases} with coplanar faces, {si} self-intersecting), {nodes} nodes, {polylines} polylines: every visitor call and node equal");
}
