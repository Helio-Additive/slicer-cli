//! qhull-min poly2_r.rs `qh_createsimplex` against qhull 2020.2 as the engine links it (tests/data/simplex/gen.cpp,
//! libqhullstatic_r): 2,000 simplices of dimension 2 to 4 on dim+1 new vertices in a random order (0 to 3 facets made
//! and dropped first): every facet of the list (id, toporient, newfacet, simplicial, vertices in order, the neighbor
//! set's maxsize, size slot and facets in order), the vertex list (ids, newfacet), qh.newfacet_list,
//! qh.newvertex_list, num_facets, num_vertices and the temporary stack's size equal.
use qhull_min::libqhull_r::QhT;
use qhull_min::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
use qhull_min::poly2_r::{qh_createsimplex, qh_newvertex};
use qhull_min::poly_r::qh_newfacet;
use qhull_min::qset_r::{qh_setappend, qh_setsize, qh_settemp, qh_settempfree};
use std::io::Read;

#[test]
fn createsimplex_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/simplex/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|x| x.parse().unwrap()).collect();
        let (dim, skipped) = (t[0] as usize, t[1] as usize);
        let ids = &t[2..3 + dim];
        let offs = &t[3 + dim..4 + 2 * dim];
        let mut qh = QhT::qh_zero();
        qh.hull_dim = dim as i32;
        qh.tracefacet_id = u32::MAX;
        qh.tracevertex_id = u32::MAX;
        qh_meminitbuffers(&mut qh.qhmem, 0, 8, 18, 0x10000, 0x20000);
        for sz in [48, 32, 72, 120] {
            qh_memsize(&mut qh.qhmem, sz);
        }
        let i = 16 + (dim as i32 - 1) * 8;
        qh_memsize(&mut qh.qhmem, i);
        qh_memsize(&mut qh.qhmem, dim as i32 * 8);
        qh_memsize(&mut qh.qhmem, i + 8);
        qh_memsetup(&mut qh.qhmem);
        let tail = qh_newfacet(&mut qh);
        qh.facet_list = tail;
        qh.newfacet_list = tail;
        qh.facet_tail = tail;
        let vtail = qh_newvertex(&mut qh, None);
        qh.vertex_list = vtail;
        qh.newvertex_list = vtail;
        qh.vertex_tail = vtail;
        for _ in 0..skipped {
            qh_newfacet(&mut qh);
        }
        // the vertices in creation order (ids 1..=dim+1), then the set in the line's order
        let mut by_id = std::collections::BTreeMap::new();
        let mut order: Vec<(i64, i64)> = ids.iter().zip(offs.iter()).map(|(&a, &b)| (a, b)).collect();
        order.sort();
        for (id, off) in order {
            let v = qh_newvertex(&mut qh, Some(off as usize));
            assert_eq!(qh.vertices[v].id as i64, id);
            by_id.insert(id, v);
        }
        let mut vertices = Some(qh_settemp(&mut qh.qhmem, dim as i32 + 1));
        for id in ids {
            qh_setappend(&mut qh.qhmem, &mut vertices, by_id[id]);
        }
        qh_createsimplex(&mut qh, vertices.as_ref().unwrap());
        let mut got = String::new();
        let mut f = qh.facet_list;
        while f != 0 {
            let fx = &qh.facets[f];
            got += &format!(" {} {} {} {} |", fx.id, fx.toporient as i32, fx.newfacet as i32, fx.simplicial as i32);
            if let Some(vs) = &fx.vertices {
                for v in vs.elements() {
                    got += &format!(" {}", qh.vertices[v].id);
                }
            }
            got += " |";
            let nb = fx.neighbors.as_ref().unwrap();
            got += &format!(" {} {}", nb.maxsize, nb.e[nb.maxsize as usize] as i32);
            for n in nb.elements() {
                got += &format!(" {}", qh.facets[n].id);
            }
            got += " ;";
            f = fx.next;
        }
        got += " #";
        let mut v = qh.vertex_list;
        while v != 0 {
            got += &format!(" {} {}", qh.vertices[v].id, qh.vertices[v].newfacet as i32);
            v = qh.vertices[v].next;
        }
        got += &format!(
            " # {} {} {} {} {}",
            qh.facets[qh.newfacet_list].id,
            qh.vertices[qh.newvertex_list].id,
            qh.num_facets,
            qh.num_vertices,
            qh_setsize(qh.qhmem.tempstack.as_ref())
        );
        qh_settempfree(&mut qh.qhmem, &mut vertices);
        cases += 1;
        if got != rhs {
            bad += 1;
            first.get_or_insert(format!("line {}: got {got} want {rhs}", ln + 1));
        }
    }
    eprintln!("createsimplex: {cases} simplices, {bad} differ");
    assert_eq!(cases, 2000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
