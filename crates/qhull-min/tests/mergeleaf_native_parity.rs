//! qhull-min poly_r.rs `qh_matchnewfacets` (with `qh_matchneighbor`, `qh_gethash`, `qh_matchvertices`,
//! poly2_r.rs `qh_newhashtable`, `qh_addhash`) against qhull 2020.2 as the engine links it
//! (tests/data/matchnew/gen.cpp, libqhullstatic_r), after qh_makenewfacets on the initial hull, on 1,500 point sets of
//! dimension 2 to 5: every facet's neighbors (set order), the dupridge flags, the returned distance and visit_id equal.
//! None of the cases has a duplicate ridge (where qhull's match order would follow its heap addresses), so
//! `qh_matchdupridge` is not reached.
use qhull_min::geom2_r::{qh_detroundoff, qh_maxmin};
use qhull_min::global_r::qh_initqhull_buffers;
use qhull_min::libqhull_r::{qh_findhorizon, qh_nextfurthest, qh_partitionall};
use qhull_min::libqhull_r::{QhT, QH_ASCENTRUM, REAL_MAX, REAL_MIN};
use qhull_min::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
use qhull_min::poly2_r::{qh_initialhull, qh_initialvertices, qh_makenewfacets, qh_newvertex};
use qhull_min::geom2_r::qh_detmaxoutside;
use qhull_min::libqhull_r::qh_partitionvisible;
use qhull_min::merge_r::{qh_freemergesets, qh_initmergesets, qh_makeridges, qh_test_degen_neighbors, qh_test_redundant_neighbors, qh_updatetested, qh_willdelete};
use qhull_min::poly2_r::{qh_pointid, qh_resetlists, qh_vertexneighbors};
use qhull_min::qset_r::{qh_setappend, qh_setdelnth, qh_setsize, qh_settruncate};
use qhull_min::poly_r::{qh_deletevisible, qh_makenewplanes, qh_matchnewfacets, qh_update_vertexneighbors_cone};
use qhull_min::poly_r::qh_newfacet;
use qhull_min::qset_r::qh_settempfree;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn merge_leaf_functions_match_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/mergeleaf/vectors.txt.gz")).expect("vectors");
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
        qh.PREmerge = false;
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
        let vn = t[13] == "1";
        let iters = 1_000_000usize;
        let coords: Vec<f64> = (0..n * dim).map(|k| hd(t[15 + k])).collect();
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
        if vn {
            qh_vertexneighbors(&mut qh);
        }
        qh.facet_next = qh.facet_list;
        let mut got = String::new();
        let mut it = 0usize;
        while it < iters {
            let Some((furthest, facet)) = qh_nextfurthest(&mut qh, &coords) else { break };
            it += 1;
            qh.num_outside -= 1;
            qh.maxoutdone = false;
            qh_detmaxoutside(&mut qh);
            qh.furthest_id = qh_pointid(&qh, Some(furthest));
            qh_findhorizon(&mut qh, &coords, furthest, facet).expect("no restart");
            qh.first_newfacet = qh.facet_id;
            qh.NEWtentative = false;
            let _apex = qh_makenewfacets(&mut qh, furthest);
            qh_matchnewfacets(&mut qh, &coords).expect("no restart");
            qh_makenewplanes(&mut qh, &coords).expect("no restart");
            qh_update_vertexneighbors_cone(&mut qh);
            qh.findbestnew = qh.BESToutside;
            let _numpoints = qh_partitionvisible(&mut qh, &coords, false).expect("no restart");
            qh.findbestnew = false;
            qh.findbest_notsharp = false;
            qh_deletevisible(&mut qh);
            qh.NEWfacets = false;
            qh_resetlists(&mut qh, true, true);
        }
        let dim1 = qh.hull_dim;
        let facets_of = |qh: &QhT| -> Vec<usize> {
            let mut v = Vec::new();
            let mut f = qh.facet_list;
            while f != 0 && qh.facets[f].next != 0 {
                v.push(f);
                f = qh.facets[f].next;
            }
            v
        };
        let first_of = |s: &Option<qhull_min::qset_r::SetT>| -> usize { s.as_ref().map_or(0, |s| s.e[0]) };
        qh_initmergesets(&mut qh);
        for f in facets_of(&qh) {
            if qh.facets[f].id % 7 == 0 {
                let n = qh_setsize(qh.facets[f].neighbors.as_ref());
                qh_setdelnth(qh.facets[f].neighbors.as_mut().unwrap(), n - 1);
            }
        }
        for f in facets_of(&qh) {
            if qh.facets[f].id % 5 != 1 || qh.facets[f].id % 7 == 0 {
                continue;
            }
            let nb = first_of(&qh.facets[f].neighbors);
            if nb == 0 || qh.facets[nb].id % 7 == 0 {
                continue;
            }
            qh_settruncate(qh.facets[nb].vertices.as_mut().unwrap(), 0);
            for k in 0..(dim1 - 1) as usize {
                let v = qh.facets[f].vertices.as_ref().unwrap().e[k];
                let mut vs = qh.facets[nb].vertices.take();
                qh_setappend(&mut qh.qhmem, &mut vs, v);
                qh.facets[nb].vertices = vs;
            }
        }
        for f in facets_of(&qh) {
            qh_test_redundant_neighbors(&mut qh, f);
        }
        for f in facets_of(&qh) {
            qh_test_degen_neighbors(&mut qh, f);
        }
        got += &format!(" {} {} D", it, qh.vertex_visit);
        for m in qh.degen_mergeset.as_ref().map(|s| s.elements()).unwrap_or_default() {
            let mx = &qh.merges[m];
            got += &format!(" {} {} {}", mx.mergetype, fid(&qh, mx.facet1), fid(&qh, mx.facet2));
        }
        got += &format!(" F {} #", qh_setsize(qh.facet_mergeset.as_ref()));
        for f in facets_of(&qh) {
            got += &format!(" {} {} {}", qh.facets[f].id, qh.facets[f].degenerate as i32, qh.facets[f].redundant as i32);
        }
        for f in facets_of(&qh) {
            if qh.facets[f].id % 2 == 0 && qh_setsize(qh.facets[f].vertices.as_ref()) == dim1 && qh_setsize(qh.facets[f].neighbors.as_ref()) == dim1 {
                qh_makeridges(&mut qh, f);
                if qh.facets[f].center.is_none() {
                    let c = qhull_min::geom_r::qh_getcentrum(&mut qh, &coords, f);
                    qh.facets[f].center = Some(std::rc::Rc::new(c));
                }
            }
            qh.facets[f].keepcentrum = qh.facets[f].id % 3 == 0;
            qh.facets[f].tested = true;
        }
        for f in facets_of(&qh) {
            for r in qh.facets[f].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
                qh.ridges[r].tested = true;
            }
        }
        for f in facets_of(&qh) {
            if qh.facets[f].id % 4 != 0 {
                continue;
            }
            let nb = first_of(&qh.facets[f].neighbors);
            if nb != 0 {
                qh_updatetested(&mut qh, nb, f);
            }
        }
        got += " #";
        for f in facets_of(&qh) {
            let fx = &qh.facets[f];
            got += &format!(" {} {} {} {} r", fx.id, fx.tested as i32, fx.keepcentrum as i32, fx.center.is_some() as i32);
            for r in fx.ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
                got += &format!(" {}:{}", qh.ridges[r].id, qh.ridges[r].tested as i32);
            }
            got += " ;";
        }
        qh.visible_list = qh.facet_list;
        qh.newfacet_list = 0;
        let mut f = qh.facet_list;
        while f != 0 && qh.facets[f].next != 0 {
            let next = qh.facets[f].next;
            if !qh.facets[f].visible && qh.facets[f].id % 9 == 0 {
                let nb = first_of(&qh.facets[f].neighbors);
                qh_willdelete(&mut qh, f, nb);
            }
            f = next;
        }
        got += &format!(" # {}", qh.num_visible);
        for f in facets_of(&qh) {
            let fx = &qh.facets[f];
            let rep = if fx.visible { fid(&qh, fx.f as usize) } else { -2 };
            got += &format!(" {} {} {} {} {}", fx.id, fx.visible as i32, rep, qh_setsize(fx.neighbors.as_ref()), (first_of(&fx.neighbors) != 0) as i32);
        }
        got += &format!(" {} {}", fid(&qh, qh.facet_list), fid(&qh, qh.visible_list));
        qh_settruncate(qh.facet_mergeset.as_mut().unwrap(), 0);
        qh_settruncate(qh.degen_mergeset.as_mut().unwrap(), 0);
        qh_settruncate(qh.vertex_mergeset.as_mut().unwrap(), 0);
        qh_freemergesets(&mut qh);
        got += &format!(" # {} {}", qh.visit_id, qh.facet_id);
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
    eprintln!("merge leaf functions: {cases} point sets, {bad} differ");
    assert_eq!(cases, 1500);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
