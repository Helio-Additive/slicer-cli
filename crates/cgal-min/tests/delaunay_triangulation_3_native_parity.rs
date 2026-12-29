//! CGAL 5.4's `Delaunay_triangulation_3` as `Triangulate_hole_polyline_DT` builds it (range
//! insertion of (point, index) pairs) against cgal-min's: the whole TDS state after the insertion
//! (dimension; per vertex its info and cell; per cell its vertices and neighbors, all in the
//! containers' order), the finite edges in `Finite_edges_iterator` order and, in dimension 3, each
//! edge's facet circulator for one turn. Vectors from tests/data/delaunay_triangulation_3/gen.cpp.

use std::collections::HashMap;
use std::io::Read;

use cgal_min::delaunay_triangulation_3::Delaunay_triangulation_3;
use cgal_min::exact_predicates_inexact_constructions_kernel::Point_3;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn delaunay_triangulation_3_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/delaunay_triangulation_3/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines().peekable();

    let (mut cases, mut by_dim, mut edges_checked, mut facets_checked) = (0usize, [0usize; 5], 0usize, 0usize);
    while let Some(line) = lines.next() {
        let mut it = line.split_whitespace();
        assert_eq!(it.next(), Some("case"));
        let case: usize = it.next().unwrap().parse().unwrap();
        let n: usize = it.next().unwrap().parse().unwrap();
        let mut pts: Vec<Point_3> = Vec::with_capacity(n);
        for _ in 0..n {
            let l = lines.next().unwrap();
            let f: Vec<&str> = l.split_whitespace().collect();
            assert_eq!(f[0], "p");
            pts.push([hexf(f[1]), hexf(f[2]), hexf(f[3])]);
        }

        let mut dt = Delaunay_triangulation_3::new();
        let values: Vec<(Point_3, i32)> = pts.iter().enumerate().map(|(i, p)| (*p, i as i32)).collect();
        dt.insert_with_info(&values);
        let inf = dt.tr.infinite_vertex();
        dt.tr.tds.vertices[inf].info = -1;

        let dim: i32 = lines.next().unwrap().split_whitespace().nth(1).unwrap().parse().unwrap();
        assert_eq!(dt.dimension(), dim, "case {case}: dimension");
        by_dim[(dim + 1) as usize] += 1;

        let tds = &dt.tr.tds;
        let vslots: Vec<usize> = tds.vertices.iter().collect();
        let cslots: Vec<usize> = tds.cells.iter().collect();
        let vpos: HashMap<usize, i64> = vslots.iter().enumerate().map(|(k, &s)| (s, k as i64)).collect();
        let cpos: HashMap<usize, i64> = cslots.iter().enumerate().map(|(k, &s)| (s, k as i64)).collect();
        let vp = |v: usize| if v == usize::MAX { -1 } else { vpos[&v] };
        let cp = |c: usize| if c == usize::MAX { -1 } else { cpos[&c] };

        let nv: usize = lines.next().unwrap().split_whitespace().nth(1).unwrap().parse().unwrap();
        assert_eq!(vslots.len(), nv, "case {case}: number of vertices");
        for &s in &vslots {
            let f: Vec<i64> = lines.next().unwrap().split_whitespace().skip(1).map(|x| x.parse().unwrap()).collect();
            let v = &tds.vertices[s];
            assert_eq!((v.info as i64, cp(v.cell)), (f[0], f[1]), "case {case}: vertex {}", vp(s));
        }

        let nc: usize = lines.next().unwrap().split_whitespace().nth(1).unwrap().parse().unwrap();
        assert_eq!(cslots.len(), nc, "case {case}: number of cells");
        let mut cpp_rank: Vec<usize> = Vec::with_capacity(nc);
        for &s in &cslots {
            let f: Vec<i64> = lines.next().unwrap().split_whitespace().skip(1).map(|x| x.parse().unwrap()).collect();
            let c = &tds.cells[s];
            let got: Vec<i64> = c.v.iter().map(|&v| vp(v)).chain(c.n.iter().map(|&n| cp(n))).collect();
            assert_eq!(got, f[..8].to_vec(), "case {case}: cell {}", cp(s));
            cpp_rank.push(f[8] as usize);
        }

        // the blocks' address ranks from the cells' (a block ranks by its first cell's address;
        // blocks without a cell after all others)
        let nblocks = tds.cells.blocks().len();
        let mut block_min: Vec<usize> = vec![usize::MAX; nblocks];
        for (k, &s) in cslots.iter().enumerate() {
            let b = tds.cells.block_index(s);
            block_min[b] = block_min[b].min(cpp_rank[k]);
        }
        let mut order: Vec<usize> = (0..nblocks).collect();
        order.sort_by_key(|&b| (block_min[b], b));
        let mut ranks = vec![0usize; nblocks];
        for (r, &b) in order.iter().enumerate() {
            ranks[b] = r;
        }
        // the cells' address order must be consistent with blocks of increasing slots
        for (k, &s) in cslots.iter().enumerate() {
            for (k2, &s2) in cslots.iter().enumerate() {
                let rust_less = {
                    let (ba, bb) = (tds.cells.block_index(s), tds.cells.block_index(s2));
                    if ba == bb {
                        s < s2
                    } else {
                        ranks[ba] < ranks[bb]
                    }
                };
                assert_eq!(rust_less, cpp_rank[k] < cpp_rank[k2], "case {case}: cell address order");
            }
        }
        dt.tr.tds.cell_block_address_ranks = Some(ranks);
        let tds = &dt.tr.tds;

        let ne: usize = lines.next().unwrap().split_whitespace().nth(1).unwrap().parse().unwrap();
        let edges = if dim >= 1 { dt.tr.finite_edges() } else { Vec::new() };
        assert_eq!(edges.len(), ne, "case {case}: number of finite edges");
        for e in edges {
            let l = lines.next().unwrap();
            let mut f = l.split_whitespace();
            assert_eq!(f.next(), Some("e"));
            let ec: i64 = f.next().unwrap().parse().unwrap();
            let ei: i32 = f.next().unwrap().parse().unwrap();
            let ej: i32 = f.next().unwrap().parse().unwrap();
            assert_eq!((cp(e.0), e.1, e.2), (ec, ei, ej), "case {case}: finite edge");
            edges_checked += 1;
            if dim == 3 {
                let expected: Vec<&str> = f.collect();
                let mut fc = dt.tr.incident_facets(e);
                let start = fc.pos;
                let mut got: Vec<String> = Vec::new();
                loop {
                    let fct = fc.get(tds);
                    got.push(format!("{}:{}", cp(fct.0), fct.1));
                    fc.increment(tds);
                    if fc.pos == start {
                        break;
                    }
                }
                assert_eq!(got, expected, "case {case}: facet circulator of edge {:?}", (ec, ei, ej));
                facets_checked += got.len();
            }
        }
        cases += 1;
        let _ = lines.peek();
    }
    eprintln!("delaunay_triangulation_3: {cases} cases (by dimension -1..3: {by_dim:?}), {edges_checked} finite edges, {facets_checked} circulated facets equal");
    assert!(cases >= 400);
}
