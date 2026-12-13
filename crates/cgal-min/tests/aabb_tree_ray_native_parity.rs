//! CGAL 5.4's `AABB_tree<AABB_traits<Epick, AABB_face_graph_triangle_primitive<Surface_mesh>>>` as
//! CutSurface.cpp 2766-2769 and 2863-2901 use it, against cgal-min's `aabb_tree::Tree`: the tree
//! over the faces of a mesh and `number_of_intersected_primitives(Ray_3)`.
//! tests/data/aabb_tree_ray/gen.cpp builds one, two and three triangles (the tree's small cases),
//! boxes on whole coordinates, octahedra, wavy open grids and rotated UV spheres, and counts the
//! faces met by rays between random points, through and from vertices, through the middles of
//! edges and the centroids of faces, parallel to an axis along whole coordinates (in the planes of
//! a box's faces and along its edges) and far from the mesh. The port's count of every ray must
//! be CGAL's.

use std::io::Read;

use cgal_min::aabb_tree::{do_intersect_ray_3_bbox_3, Tree};
use cgal_min::surface_mesh::{Point_3, SM_Vertex_index, Surface_mesh};

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn aabb_tree_ray_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/aabb_tree_ray/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().collect();
    let (mut meshes, mut rays, mut hits, mut most) = (0usize, 0usize, 0usize, 0usize);
    let mut small = [0usize; 4];
    let mut i = 0usize;
    while i < lines.len() {
        let head: Vec<&str> = lines[i].split(' ').collect();
        assert_eq!(head[0], "M", "line {i}");
        let nv: usize = head[1].parse().unwrap();
        let nf: usize = head[2].parse().unwrap();
        i += 1;
        let mut mesh = Surface_mesh::new();
        let mut vi: Vec<SM_Vertex_index> = Vec::new();
        for _ in 0..nv {
            let t: Vec<&str> = lines[i].split(' ').collect();
            assert_eq!(t[0], "V");
            vi.push(mesh.add_vertex([hd(t[1]), hd(t[2]), hd(t[3])]));
            i += 1;
        }
        for _ in 0..nf {
            let t: Vec<usize> = lines[i].split(' ').skip(1).map(|t| t.parse().unwrap()).collect();
            mesh.add_face(vi[t[0]], vi[t[1]], vi[t[2]]);
            i += 1;
        }
        assert_eq!(mesh.number_of_faces() as usize, nf, "mesh {meshes}: faces");
        if nf < 4 {
            small[nf] += 1;
        }
        // CutSurface.cpp 2867-2869: `Tree tree; tree.insert(faces(model)...); tree.build();`
        let mut tree = Tree::new(&mesh);
        tree.build(&mesh);
        let mut ray = 0usize;
        while i < lines.len() && lines[i].starts_with("R ") {
            let t: Vec<&str> = lines[i].split(' ').collect();
            let a: Point_3 = [hd(t[1]), hd(t[2]), hd(t[3])];
            let b: Point_3 = [hd(t[4]), hd(t[5]), hd(t[6])];
            let want: usize = t[7].parse().unwrap();
            let got = tree.number_of_intersected_primitives(&mesh, &a, &b);
            assert_eq!(got, want, "mesh {meshes} ({nf} faces), ray {ray}: {a:?} -> {b:?}");
            rays += 1;
            hits += (want > 0) as usize;
            most = most.max(want);
            ray += 1;
            i += 1;
        }
        meshes += 1;
    }
    assert!(meshes >= 280 && rays >= 16000 && hits >= 8000 && small[1] >= 30 && small[2] >= 30 && small[3] >= 30, "{meshes} {rays} {hits} {small:?}");
    println!("aabb_tree_ray_native_parity: {meshes} meshes, {rays} rays equal ({hits} with a hit, at most {most} faces; {} / {} / {} meshes of one / two / three faces)", small[1], small[2], small[3]);
}

/// The box test of the traversal by itself: a ray that starts inside, touches a corner, runs along
/// a face, misses, or points away.
#[test]
fn test_do_intersect_ray_3_bbox_3() {
    let b = [0.0, 0.0, 0.0, 1.0, 2.0, 3.0];
    assert!(do_intersect_ray_3_bbox_3(&[0.5, 0.5, 0.5], &[9.0, 9.0, 9.0], &b));
    assert!(do_intersect_ray_3_bbox_3(&[-1.0, -1.0, -1.0], &[0.0, 0.0, 0.0], &b)); // through a corner
    assert!(do_intersect_ray_3_bbox_3(&[-1.0, 2.0, 3.0], &[0.0, 2.0, 3.0], &b)); // along an edge
    assert!(!do_intersect_ray_3_bbox_3(&[-1.0, 2.5, 3.0], &[0.0, 2.5, 3.0], &b)); // beside it
    assert!(!do_intersect_ray_3_bbox_3(&[-1.0, 1.0, 1.0], &[-2.0, 1.0, 1.0], &b)); // away
    assert!(do_intersect_ray_3_bbox_3(&[2.0, 1.0, 1.0], &[1.0, 1.0, 1.0], &b)); // towards a face
    assert!(!do_intersect_ray_3_bbox_3(&[2.0, 1.0, 4.0], &[1.5, 1.0, 4.5], &b));
}
