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
use qhull_min::poly2_r::{qh_pointid, qh_resetlists, qh_vertexneighbors};
use qhull_min::poly_r::{qh_deletevisible, qh_makenewplanes, qh_matchnewfacets, qh_update_vertexneighbors_cone};
use qhull_min::poly_r::qh_newfacet;
use qhull_min::qset_r::qh_settempfree;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn addpoint_cone_steps_match_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/addcone/vectors.txt.gz")).expect("vectors");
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
        let iters: usize = t[14].parse().unwrap();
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
        let pid = |p: usize| -> i32 { (p / dim) as i32 };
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
            let apex = qh_makenewfacets(&mut qh, furthest);
            qh_matchnewfacets(&mut qh, &coords).expect("no restart");
            qh_makenewplanes(&mut qh, &coords).expect("no restart");
            qh_update_vertexneighbors_cone(&mut qh);
            qh.findbestnew = qh.BESToutside;
            let numpoints = qh_partitionvisible(&mut qh, &coords, false).expect("no restart");
            qh.findbestnew = false;
            qh.findbest_notsharp = false;
            let ndel = qhull_min::qset_r::qh_setsize(qh.del_vertices.as_ref());
            qh_deletevisible(&mut qh);
            qh.NEWfacets = false;
            got += &format!(" {} {} {} {}", pid(furthest), qh.vertices[apex].id, numpoints, ndel);
            qh_resetlists(&mut qh, true, true);
        }
        got += &format!(" # {} {} {} {} {}", it, qh.num_facets, qh.num_vertices, qh.num_visible, qh.num_outside);
        for v in [qh.max_outside, qh.min_vertex, qh.max_vertex] {
            got += &format!(" {:016x}", v.to_bits());
        }
        got += " #";
        let elems = |s: &Option<qhull_min::qset_r::SetT>| -> Vec<usize> { s.as_ref().map(|s| s.elements()).unwrap_or_default() };
        let mut f = qh.facet_list;
        while f != 0 && qh.facets[f].next != 0 {
            let fx = &qh.facets[f];
            got += &format!(" {} {} {} {} {} {}", fx.id, fx.visible as i32, fx.newfacet as i32, fx.toporient as i32, fx.simplicial as i32, fx.flipped as i32);
            for k in 0..dim {
                got += &format!(" {:016x}", fx.normal[k].to_bits());
            }
            got += &format!(" {:016x} {:016x} n", fx.offset.to_bits(), fx.furthestdist.to_bits());
            for nb in elems(&fx.neighbors) {
                got += &format!(" {}", fid(&qh, nb));
            }
            got += " v";
            for v in elems(&fx.vertices) {
                got += &format!(" {}", qh.vertices[v].id);
            }
            got += " o";
            for p in elems(&fx.outsideset) {
                got += &format!(" {}", pid(p - 1));
            }
            got += " c";
            for p in elems(&fx.coplanarset) {
                got += &format!(" {}", pid(p - 1));
            }
            got += " ;";
            f = fx.next;
        }
        got += " #";
        let mut v = qh.vertex_list;
        while v != 0 && qh.vertices[v].next != 0 {
            let vx = &qh.vertices[v];
            got += &format!(" {} {} {} {} {}", vx.id, qh_pointid(&qh, vx.point), vx.deleted as i32, vx.partitioned as i32, vx.newfacet as i32);
            for nb in elems(&vx.neighbors) {
                got += &format!(" {}", fid(&qh, nb));
            }
            got += " ;";
            v = vx.next;
        }
        got += &format!(" # {} {} {}", qh.visit_id, qh.facet_id, qhull_min::qset_r::qh_setsize(qh.del_vertices.as_ref()));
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
    eprintln!("addpoint cone steps: {cases} point sets, {bad} differ");
    assert_eq!(cases, 1500);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
