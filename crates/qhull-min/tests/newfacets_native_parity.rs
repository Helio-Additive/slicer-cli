//! qhull-min poly2_r.rs `qh_makenewfacets` (with poly_r.rs `qh_makenew_simplicial`, `qh_makenew_nonsimplicial`,
//! `qh_makenewfacet`, `qh_facetintersect`) against qhull 2020.2 as the engine links it (tests/data/newfacets/gen.cpp,
//! libqhullstatic_r), after qh_nextfurthest and qh_findhorizon on the initial hull, on 1,500 point sets of dimension 2
//! to 5: every facet (visible, newfacet, toporient, mergehorizon, f.replace / f.samecycle, vertices and neighbors in
//! set order), the vertex list, qh.newfacet_list, newvertex_list, NEWfacets, the counts and visit_id equal.
use qhull_min::geom2_r::{qh_detroundoff, qh_maxmin};
use qhull_min::global_r::qh_initqhull_buffers;
use qhull_min::libqhull_r::{qh_findhorizon, qh_nextfurthest, qh_partitionall};
use qhull_min::libqhull_r::{QhT, QH_ASCENTRUM, REAL_MAX, REAL_MIN};
use qhull_min::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
use qhull_min::poly2_r::{qh_initialhull, qh_initialvertices, qh_makenewfacets, qh_newvertex};
use qhull_min::poly_r::qh_newfacet;
use qhull_min::qset_r::qh_settempfree;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn makenewfacets_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/newfacets/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let (dim, n): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
        let merging = t[3] == "1";
        let mut qh = QhT::qh_zero();
        qh.hull_dim = dim as i32;
        qh.input_dim = dim as i32;
        qh.normal_size = dim as i32 * 8;
        qh.JOGGLEmax = REAL_MAX;
        qh.premerge_cos = REAL_MAX;
        qh.postmerge_cos = REAL_MAX;
        qh.MINvisible = REAL_MAX;
        qh.MAXcoplanar = REAL_MAX;
        qh.MINdenom_1 = if 1.0 / REAL_MAX < REAL_MIN { REAL_MIN } else { 1.0 / REAL_MAX }; // fmax_
        qh.TRACEdist = REAL_MAX;
        qh.tracefacet_id = u32::MAX;
        qh.tracevertex_id = u32::MAX;
        qh.MERGING = merging;
        qh.PREmerge = merging;
        qh.ZEROcentrum = merging;
        qh.CENTERtype = if merging { QH_ASCENTRUM } else { 0 };
        qh.FORCEoutput = t[4] == "1";
        qh.NOnarrow = t[5] == "1";
        qh.KEEPcoplanar = t[6] == "1";
        qh.KEEPinside = t[7] == "1";
        qh.BESToutside = t[8] == "1";
        qh.PICKfurthest = t[9] == "1";
        qh.RANDOMoutside = t[10] == "1";
        qh.VIRTUALmemory = t[11] == "1";
        qh.last_random = t[12].parse().unwrap();
        qh.num_points = n as i32;
        qh.first_point = 0;
        qh_meminitbuffers(&mut qh.qhmem, 0, 8, 18, 0x10000, 0x20000);
        for sz in [48, 32, 72, 120] {
            qh_memsize(&mut qh.qhmem, sz);
        }
        let i = 16 + (dim as i32 - 1) * 8;
        qh_memsize(&mut qh.qhmem, i);
        qh_memsize(&mut qh.qhmem, dim as i32 * 8);
        qh_memsize(&mut qh.qhmem, i + 8);
        qh_memsetup(&mut qh.qhmem);
        qh_initqhull_buffers(&mut qh);
        let coords: Vec<f64> = (0..n * dim).map(|k| hd(t[13 + k])).collect();
        let tail = qh_newfacet(&mut qh);
        qh.facet_list = tail;
        qh.newfacet_list = tail;
        qh.facet_tail = tail;
        let vtail = qh_newvertex(&mut qh, None);
        qh.vertex_list = vtail;
        qh.newvertex_list = vtail;
        qh.vertex_tail = vtail;
        let mut maxpoints = qh_maxmin(&mut qh, &coords, 0, n, dim);
        qh_detroundoff(&mut qh);
        let vertices = qh_initialvertices(&mut qh, &coords, dim, &mut maxpoints, 0, n).expect("no restart");
        qh_initialhull(&mut qh, &coords, &vertices).expect("no restart");
        qh_partitionall(&mut qh, &coords, &vertices, 0, n).expect("no restart");
        let fid = |qh: &QhT, f: usize| -> i64 { if f == 0 { -1 } else { qh.facets[f].id as i64 } };
        let mut got = String::new();
        match qh_nextfurthest(&mut qh, &coords) {
            Some((furthest, visible)) => {
                qh_findhorizon(&mut qh, &coords, furthest, visible).expect("no restart");
                let apex = qh_makenewfacets(&mut qh, furthest);
                got += &format!(" {} {}", furthest / dim, qh.vertices[apex].id);
            }
            None => got += " none",
        }
        got += " #";
        let mut f = qh.facet_list;
        while f != 0 && qh.facets[f].next != 0 {
            let fx = &qh.facets[f];
            got += &format!(" {} {} {} {} {} {} |", fx.id, fx.visible as i32, fx.newfacet as i32, fx.toporient as i32, fx.mergehorizon as i32, fid(&qh, fx.f as usize));
            for v in fx.vertices.as_ref().unwrap().elements() {
                got += &format!(" {}", qh.vertices[v].id);
            }
            got += " |";
            let nb = fx.neighbors.as_ref().unwrap();
            for k in 0..qhull_min::qset_r::qh_setsize(Some(nb)) as usize {
                got += &format!(" {}", fid(&qh, nb.e[k]));
            }
            got += " ;";
            f = fx.next;
        }
        got += " #";
        let mut v = qh.vertex_list;
        while v != 0 && qh.vertices[v].next != 0 {
            got += &format!(" {} {}", qh.vertices[v].id, qh.vertices[v].newfacet as i32);
            v = qh.vertices[v].next;
        }
        let nv = if qh.newvertex_list == 0 { -1 } else { qh.vertices[qh.newvertex_list].id as i64 };
        got += &format!(" # {} {} {} {} {} {}", fid(&qh, qh.newfacet_list), nv, qh.NEWfacets as i32, qh.num_facets, qh.num_vertices, qh.visit_id);
        let mut vertices = Some(vertices);
        qh_settempfree(&mut qh.qhmem, &mut vertices);
        let mut maxpoints = Some(maxpoints);
        qh_settempfree(&mut qh.qhmem, &mut maxpoints);
        cases += 1;
        if got != rhs {
            bad += 1;
            if first.is_none() {
                let (g, w): (Vec<&str>, Vec<&str>) = (got.split_whitespace().collect(), rhs.split_whitespace().collect());
                let k = g.iter().zip(w.iter()).position(|(a, b)| a != b).unwrap_or(g.len().min(w.len()));
                eprintln!("line {}: first differing token {k}: got {:?} want {:?}", ln + 1, g.get(k), w.get(k));
            }
            first.get_or_insert(format!("line {}: got{got}\nwant{rhs}", ln + 1));
        }
    }
    eprintln!("makenewfacets: {cases} point sets, {bad} differ");
    assert_eq!(cases, 1500);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
