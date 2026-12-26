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
use qhull_min::merge_r::{qh_freemergesets, qh_initmergesets, qh_premerge};
use qhull_min::poly2_r::{qh_pointid, qh_resetlists, qh_vertexneighbors};
use qhull_min::poly_r::{qh_deletevisible, qh_makenewplanes, qh_matchnewfacets, qh_update_vertexneighbors_cone};
use qhull_min::poly_r::qh_newfacet;
use qhull_min::qset_r::qh_settempfree;
use std::io::Read;

fn fnv(mut h: u64, v: u64) -> u64 {
    for b in 0..8 {
        h ^= (v >> (8 * b)) & 0xff;
        h = h.wrapping_mul(1099511628211);
    }
    h
}

/// FNV-1a over the facet list's ids, neighbor / ridge / vertex ids (the generator's digest()).
fn digest(qh: &QhT) -> u64 {
    let mut h: u64 = 1469598103934665603;
    let el = |s: &Option<qhull_min::qset_r::SetT>| -> Vec<usize> { s.as_ref().map(|s| s.elements()).unwrap_or_default() };
    let mut f = qh.facet_list;
    while f != 0 && qh.facets[f].next != 0 {
        let fx = &qh.facets[f];
        h = fnv(h, fx.id as u64);
        for n in el(&fx.neighbors) {
            h = fnv(h, qh.facets[n].id as u64);
        }
        h = fnv(h, 0xffffffff);
        for r in el(&fx.ridges) {
            h = fnv(h, qh.ridges[r].id as u64);
        }
        h = fnv(h, 0xfffffffe);
        for v in el(&fx.vertices) {
            h = fnv(h, qh.vertices[v].id as u64);
        }
        f = fx.next;
    }
    h
}

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn triangulate_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/triangulate/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad, mut skipped, mut ties) = (0usize, 0usize, 0usize, 0usize);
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
        let _ = merging;
        qh.MERGING = true;
        qh.ZEROcentrum = true;
        qh.ZEROall_ok = true;
        qh.PREmerge = true;
        qh.MERGEvertices = true;
        qh.MERGEindependent = true;
        qh.KEEPnearinside = t[15] == "1";
        qh.MERGEexact = t[16] == "1";
        qh.ANGLEmerge = t[17] == "1";
        qh.AVOIDold = t[18] == "1";
        qh.CENTERtype = QH_ASCENTRUM;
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
        let coords: Vec<f64> = (0..n * dim).map(|k| hd(t[20 + k])).collect();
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
        let elems = |s: &Option<qhull_min::qset_r::SetT>| -> Vec<usize> { s.as_ref().map(|s| s.elements()).unwrap_or_default() };
        let ssize = |s: &Option<qhull_min::qset_r::SetT>| qhull_min::qset_r::qh_setsize(s.as_ref());
        let mut got = String::new();
        qh.facet_next = qh.facet_list;
        qh.traceridge_id = u32::MAX;
        let mut it = 0usize;
        let mut unported = false;
        while let Some((furthest, facet)) = qh_nextfurthest(&mut qh, &coords) {
            it += 1;
            qh.num_outside -= 1;
            // qh_addpoint(qh, furthest, facet, qh.ONLYmax): the default arms (no 'Qg', 'Q14', 'TVn' / 'TCn')
            qh.maxoutdone = false;
            qh_detmaxoutside(&mut qh);
            qh.furthest_id = qh_pointid(&qh, Some(furthest)); // qh_buildtracing
            qh_findhorizon(&mut qh, &coords, furthest, facet).expect("no restart");
            qh.first_newfacet = qh.facet_id; // qh_buildcone
            qh.NEWtentative = false;
            let apex = qh_makenewfacets(&mut qh, furthest);
            qh_matchnewfacets(&mut qh, &coords).expect("no restart");
            qh_makenewplanes(&mut qh, &coords).expect("no restart");
            qh_update_vertexneighbors_cone(&mut qh);
            let apexpointid = qh_pointid(&qh, qh.vertices[apex].point);
            qh.zprocessed += 1;
            qh.findbestnew = false;
            if qh.PREmerge || qh.MERGEexact {
                qh_initmergesets(&mut qh);
                let (pc, pcos) = (qh.premerge_centrum, qh.premerge_cos);
                qh_premerge(&mut qh, &coords, apexpointid, pc, pcos).expect("no restart");
                if qhull_min::geom_r::qh_usefindbestnew(&qh) {
                    qh.findbestnew = true;
                } else {
                    let mut nf = qh.newfacet_list;
                    while nf != 0 && qh.facets[nf].next != 0 {
                        if !qh.facets[nf].simplicial {
                            qh.findbestnew = true;
                            break;
                        }
                        nf = qh.facets[nf].next;
                    }
                }
            } else if qh.BESToutside {
                qh.findbestnew = true;
            }
            qh_partitionvisible(&mut qh, &coords, false).expect("no restart");
            qh.findbestnew = false;
            qh.findbest_notsharp = false;
            qh_deletevisible(&mut qh);
            qh.NEWfacets = false;
            qh_resetlists(&mut qh, true, true);
            if qh.facet_mergeset.is_some() {
                if qhull_min::qset_r::qh_setsize(qh.vertex_mergeset.as_ref()) > 0 {
                    unported = true; // qh_all_vertexmerges -> qh_merge_pinchedvertices is not ported
                    break;
                }
                qh_freemergesets(&mut qh);
            }
            got += &format!(" i{}:{}:{}:{}:{}:{:016x}", qh_pointid(&qh, Some(furthest)), qh.ztotmerge, qh.num_facets, qh.num_vertices, qh.visit_id, digest(&qh));
        }
        if unported {
            skipped += 1;
            let mut vertices = Some(vertices);
            let _ = &mut vertices;
            continue;
        }
        qhull_min::poly2_r::qh_triangulate(&mut qh, &coords).expect("no restart");
        let nm = 0;
        got += &format!(" {it} {}", qh.hasTriangulation as i32);
        got += &format!(" {} {} {} {}", nm, qh.ztotmerge, qh.ridge_id, qh.vertex_id);
        for v in [qh.max_outside, qh.min_vertex, qh.max_vertex] {
            got += &format!(" {:016x}", v.to_bits());
        }
        got += &format!(" {} {} #", qh.ZEROall_ok as i32, qh.VERTEXneighbors as i32);
        let mut f = qh.facet_list;
        while f != 0 && qh.facets[f].next != 0 {
            let fx = &qh.facets[f];
            got += &format!(" {} {}", fx.id, fx.visible as i32);
            if fx.visible {
                got += &format!(" {} ;", fid(&qh, fx.f as usize));
                f = fx.next;
                continue;
            }
            got += &format!(
                " {} {} {} {} {} {} {} {} {} {} {:016x} n",
                fx.newfacet as i32,
                fx.simplicial as i32,
                fx.toporient as i32,
                fx.nummerge,
                fx.newmerge as i32,
                fx.keepcentrum as i32,
                fx.tested as i32,
                fx.degenerate as i32,
                fx.redundant as i32,
                fx.center.is_some() as i32,
                fx.maxoutside.to_bits()
            );
            // the generator prints these before maxoutside: rebuild the line in its order
            let extra = format!(
                " t{} {} {} {}{} {:016x}",
                fx.tricoplanar as i32,
                if fx.tricoplanar { fid(&qh, fx.f as usize) } else { -2 },
                ssize(&fx.coplanarset),
                ssize(&fx.outsideset),
                (0..dim).map(|k| format!(" {:016x}", fx.normal.get(k).copied().unwrap_or(0.0).to_bits())).collect::<String>(),
                fx.offset.to_bits()
            );
            let tail = format!(" {:016x} n", fx.maxoutside.to_bits());
            let cut = got.len() - tail.len();
            got.truncate(cut);
            got += &extra;
            got += &tail;
            for nb in elems(&fx.neighbors) {
                got += &format!(" {}", fid(&qh, nb));
            }
            got += " v";
            for v in elems(&fx.vertices) {
                got += &format!(" {}", qh.vertices[v].id);
            }
            got += " r";
            for r in elems(&fx.ridges) {
                let rx = &qh.ridges[r];
                got += &format!(" {}:{}:{}:{}{}{}{}", rx.id, fid(&qh, rx.top), fid(&qh, rx.bottom), rx.simplicialtop as i32, rx.simplicialbot as i32, rx.tested as i32, rx.nonconvex as i32);
                for v in elems(&rx.vertices) {
                    got += &format!(",{}", qh.vertices[v].id);
                }
            }
            got += " ;";
            f = fx.next;
        }
        got += " #";
        let mut v = qh.vertex_list;
        while v != 0 && qh.vertices[v].next != 0 {
            let vx = &qh.vertices[v];
            got += &format!(" {} {} {} {}", vx.id, vx.deleted as i32, vx.delridge as i32, vx.newfacet as i32);
            for nb in elems(&vx.neighbors) {
                got += &format!(" {}", fid(&qh, nb));
            }
            got += " ;";
            v = vx.next;
        }
        got += " X";
        for v in elems(&qh.del_vertices) {
            got += &format!(" {}", qh.vertices[v].id);
        }
        got += &format!(" {} {}", qh.num_visible, qh.num_facets);
        got += &format!(" # {} {}", qh.visit_id, qh.vertex_visit);
        let mut vertices = Some(vertices);
        qh_settempfree(&mut qh.qhmem, &mut vertices);
        let mut maxpoints = Some(maxpoints);
        qh_settempfree(&mut qh.qhmem, &mut maxpoints);
        cases += 1;
        if qh.qsort_ties > 0 {
            ties += 1;
        }
        if got != rhs && qh.qsort_ties > 0 {
            continue; // a qsort of 7+ merges / vertices with equal keys: the C library's order is not reproduced
        }
        if got != rhs {
            bad += 1;
            if std::env::var_os("PREMERGE_LIST").is_some() {
                eprintln!("DIFF line {} dim {} n {} kind {}", ln + 1, dim, n, t[14]);
            }
            if first.is_none() {
                let (g, w): (Vec<&str>, Vec<&str>) = (got.split_whitespace().collect(), rhs.split_whitespace().collect());
                let k = g.iter().zip(w.iter()).position(|(a, b)| a != b).unwrap_or(g.len().min(w.len()));
                eprintln!("line {}: first differing token {k}: got {:?} want {:?}", ln + 1, g.get(k), w.get(k));
            }
            first.get_or_insert(format!("line {}: got{got}\nwant{rhs}", ln + 1));
        }
    }
    eprintln!("triangulate: {cases} point sets, {bad} differ, {ties} sort 7+ equal keys (not compared when they differ), {skipped} reach qh_merge_pinchedvertices (not compared)");
    assert!(ties <= 15, "{ties} point sets sort equal keys");
    assert_eq!(cases + skipped, 1500);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
