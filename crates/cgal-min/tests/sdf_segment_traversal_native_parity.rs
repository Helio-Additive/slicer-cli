//! CGAL 5.4's `AABB_tree::traversal` of `SDF_calculation`'s tree for segments, with the node test
//! of Surface_mesh_segmentation's traits (`AABB_traits_SDF`, the fast box test): the faces
//! reached, in the order of the traversal, against CGAL on the height fields and segments of
//! tests/data/sdf_segment_traversal/gen.cpp.

use std::io::Read;

use cgal_min::surface_mesh::Surface_mesh;
use cgal_min::surface_mesh_segmentation::internal::sdf_calculation::SDF_calculation;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn sdf_segment_traversal_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sdf_segment_traversal/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut n_meshes, mut n_queries, mut n_reached, mut n_empty) = (0usize, 0usize, 0usize, 0usize);
    while let Some(line) = lines.next() {
        let t: Vec<&str> = line.split(' ').collect();
        assert_eq!(t[0], "M");
        let nv: usize = t[1].parse().unwrap();
        let nf: usize = t[2].parse().unwrap();
        let mut mesh = Surface_mesh::new();
        let vs: Vec<_> = (0..nv).map(|k| mesh.add_vertex([hexf(t[3 + 3 * k]), hexf(t[4 + 3 * k]), hexf(t[5 + 3 * k])])).collect();
        let o = 3 + 3 * nv;
        for k in 0..nf {
            mesh.add_face(vs[t[o + 3 * k].parse::<usize>().unwrap()], vs[t[o + 3 * k + 1].parse::<usize>().unwrap()], vs[t[o + 3 * k + 2].parse::<usize>().unwrap()]);
        }
        let nq: usize = t[o + 3 * nf].parse().unwrap();
        let mut sdf = SDF_calculation::new(&mesh, false, true);
        for q in 0..nq {
            let ql = lines.next().expect("query line");
            let qt: Vec<&str> = ql.split(' ').collect();
            assert_eq!(qt[0], "Q");
            let source = [hexf(qt[1]), hexf(qt[2]), hexf(qt[3])];
            let target = [hexf(qt[4]), hexf(qt[5]), hexf(qt[6])];
            let count: usize = qt[7].parse().unwrap();
            let want: Vec<usize> = qt[8..].iter().map(|s| s.parse().unwrap()).collect();
            assert_eq!(want.len(), count);
            let mut got: Vec<usize> = Vec::new();
            sdf.tree.traversal_segment_sdf(&mesh, &source, &target, &mut |f| got.push(f.0 as usize));
            assert_eq!(got, want, "mesh {n_meshes} ({nf} faces) segment {q}");
            n_reached += count;
            n_empty += (count == 0) as usize;
            n_queries += 1;
        }
        n_meshes += 1;
    }
    eprintln!("sdf_segment_traversal_native_parity: {n_meshes} meshes, {n_queries} segments ({n_empty} reaching no face), {n_reached} faces reached, all in CGAL's order");
    assert_eq!((n_meshes, n_queries), (80, 3200));
    assert!(n_empty > 0 && n_reached > 10000);
}
