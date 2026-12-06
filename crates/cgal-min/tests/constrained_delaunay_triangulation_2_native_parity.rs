//! CGAL 5.4's `Constrained_Delaunay_triangulation_2<Epick, Tds, Exact_predicates_tag>` against
//! cgal-min's port, built as Triangulation.cpp 108-134 builds it (spatial_sort of (point, index)
//! pairs, `insert(p, hint)` with the previous vertex's face, `info = index`, `insert_constraint` of
//! every half edge): every face of `finite_face_handles()` in iteration order, its three vertex
//! infos and its three constraint flags, on the vectors `tests/data/constrained_delaunay_triangulation_2/gen.cpp`
//! printed (mode `cdt`): star polygons, polygons with holes, rectangles with collinear points on
//! their sides, grids (collinear and cocircular points) with constraints through grid vertices,
//! collinear sets, one to three points, repeated points, coordinates one unit apart; and random
//! crossing constraints (CGAL's `intersect` with `Exact_predicates_tag`), compared by points.

use std::io::Read;

use cgal_min::constrained_delaunay_triangulation_2::Constrained_Delaunay_triangulation_2;
use cgal_min::exact_predicates_inexact_constructions_kernel::Point_2;
use cgal_min::spatial_sort::spatial_sort;
use cgal_min::triangulation_data_structure_2::{Vertex_handle, NULL_HANDLE};

/// Triangulation.cpp 108-134 on cgal-min.
fn build(points: &[(i64, i64)], edges: &[(u32, u32)]) -> Constrained_Delaunay_triangulation_2 {
    let mut cdt = Constrained_Delaunay_triangulation_2::new();
    let mut vertices_handle: Vec<Vertex_handle> = vec![NULL_HANDLE; points.len()];
    let mut cdt_points: Vec<(Point_2, usize)> = points.iter().enumerate().map(|(ord, p)| (Point_2::new(p.0 as f64, p.1 as f64), ord)).collect();
    spatial_sort(&mut cdt_points, |p: &(Point_2, usize)| p.0);
    let mut f = NULL_HANDLE;
    for p in &cdt_points {
        let handle = cdt.insert(p.0, f);
        cdt.vm(handle).info = p.1 as u32;
        vertices_handle[p.1] = handle;
        f = cdt.v(handle).face();
    }
    for e in edges {
        cdt.insert_constraint(vertices_handle[e.0 as usize], vertices_handle[e.1 as usize]);
    }
    cdt
}

#[test]
fn constrained_delaunay_triangulation_2_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/constrained_delaunay_triangulation_2/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines().peekable();
    let (mut cases, mut faces_total, mut crossing, mut crossing_faces) = (0usize, 0usize, 0usize, 0usize);
    while let Some(line) = lines.next() {
        let t: Vec<&str> = line.split(' ').collect();
        assert_eq!(t[0], "case");
        let np: usize = t[1].parse().unwrap();
        let ne: usize = t[2].parse().unwrap();
        let mut points = Vec::with_capacity(np);
        for _ in 0..np {
            let l: Vec<i64> = lines.next().unwrap().split(' ').skip(1).map(|x| x.parse().unwrap()).collect();
            points.push((l[0], l[1]));
        }
        let mut edges = Vec::with_capacity(ne);
        for _ in 0..ne {
            let l: Vec<u32> = lines.next().unwrap().split(' ').skip(1).map(|x| x.parse().unwrap()).collect();
            edges.push((l[0], l[1]));
        }
        let head: Vec<&str> = lines.next().unwrap().split(' ').collect();
        if head[0] == "crossing" {
            // Constraints that cross: CGAL's intersect inserted vertices (with an uninitialised
            // info), so the faces are compared by their vertices' points and the constraint flags.
            let nf: usize = head[1].parse().unwrap();
            let dim: i32 = head[2].parse().unwrap();
            let nv: usize = head[3].parse().unwrap();
            let want: Vec<Vec<u64>> = (0..nf)
                .map(|_| {
                    let l: Vec<&str> = lines.next().unwrap().split(' ').skip(1).collect();
                    let mut r: Vec<u64> = l[..6].iter().map(|x| u64::from_str_radix(x, 16).unwrap()).collect();
                    r.extend(l[6..9].iter().map(|x| x.parse::<u64>().unwrap()));
                    r
                })
                .collect();
            let cdt = build(&points, &edges);
            assert_eq!(cdt.dimension(), dim, "crossing case {crossing}: dimension");
            assert_eq!(cdt.number_of_vertices(), nv, "crossing case {crossing}: vertices");
            let got: Vec<Vec<u64>> = cdt
                .finite_face_handles()
                .into_iter()
                .map(|fh| {
                    let f = cdt.f(fh);
                    let mut r = Vec::with_capacity(9);
                    for k in 0..3 {
                        let p = cdt.pt(f.vertex(k));
                        r.push(p.x.to_bits());
                        r.push(p.y.to_bits());
                    }
                    for k in 0..3 {
                        r.push(f.is_constrained(k) as u64);
                    }
                    r
                })
                .collect();
            assert_eq!(got, want, "crossing case {crossing} ({np} points, {ne} edges): faces");
            crossing += 1;
            crossing_faces += nf;
            continue;
        }
        assert_eq!(head[0], "faces");
        let nf: usize = head[1].parse().unwrap();
        let dim: i32 = head[2].parse().unwrap();
        let mut want = Vec::with_capacity(nf);
        for _ in 0..nf {
            let l: Vec<u32> = lines.next().unwrap().split(' ').skip(1).map(|x| x.parse().unwrap()).collect();
            want.push(l);
        }
        let cdt = build(&points, &edges);
        assert_eq!(cdt.dimension(), dim, "case {cases}: dimension");
        let got: Vec<Vec<u32>> = cdt
            .finite_face_handles()
            .into_iter()
            .map(|fh| {
                let f = cdt.f(fh);
                vec![cdt.v(f.vertex(0)).info, cdt.v(f.vertex(1)).info, cdt.v(f.vertex(2)).info, f.is_constrained(0) as u32, f.is_constrained(1) as u32, f.is_constrained(2) as u32]
            })
            .collect();
        assert_eq!(got, want, "case {cases} ({np} points, {ne} edges): faces");
        cases += 1;
        faces_total += nf;
    }
    eprintln!("Constrained_Delaunay_triangulation_2: {cases} cases, {faces_total} faces equal; {crossing} cases with crossing constraints, {crossing_faces} faces equal");
    assert!(cases >= 200 && crossing >= 30);
}
