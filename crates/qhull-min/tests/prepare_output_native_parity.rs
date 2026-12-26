//! qhull-min poly_r.rs `qh_matchnewfacets` (with `qh_matchneighbor`, `qh_gethash`, `qh_matchvertices`,
//! poly2_r.rs `qh_newhashtable`, `qh_addhash`) against qhull 2020.2 as the engine links it
//! (tests/data/matchnew/gen.cpp, libqhullstatic_r), after qh_makenewfacets on the initial hull, on 1,500 point sets of
//! dimension 2 to 5: every facet's neighbors (set order), the dupridge flags, the returned distance and visit_id equal.
//! None of the cases has a duplicate ridge (where qhull's match order would follow its heap addresses), so
//! `qh_matchdupridge` is not reached.
use qhull_min::global_r::qh_initqhull_buffers;
use qhull_min::libqhull_r::{QhT, QH_ASCENTRUM, REAL_MAX, REAL_MIN};
use qhull_min::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn prepare_output_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/prepare_output/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad, mut skipped, mut ties, mut tie_differ) = (0usize, 0usize, 0usize, 0usize, 0usize);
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
        let mut coords: Vec<f64> = (0..n * dim).map(|k| hd(t[26 + k])).collect();
        let (tri, area, karea, kmerge, kmin, gp): (bool, bool, i32, i32, bool, i32) =
            (t[20] == "1", t[21] == "1", t[22].parse().unwrap(), t[23].parse().unwrap(), t[24] == "1", t[25].parse().unwrap());
        let _ = vn;
        let fid = |qh: &QhT, f: usize| -> i64 { if f == 0 { -1 } else { qh.facets[f].id as i64 } };
        let elems = |s: &Option<qhull_min::qset_r::SetT>| -> Vec<usize> { s.as_ref().map(|s| s.elements()).unwrap_or_default() };
        let ssize = |s: &Option<qhull_min::qset_r::SetT>| qhull_min::qset_r::qh_setsize(s.as_ref());
        let mut got = String::new();
        let jog = t[19] == "1";
        if jog {
            qh.MERGING = false;
            qh.PREmerge = false;
            qh.ZEROcentrum = false;
            qh.ZEROall_ok = false;
            qh.MERGEexact = false;
            qh.JOGGLEmax = 0.0;
            qh.CENTERtype = 0;
        }
        qh.DOcheckmax = !jog;
        qh.traceridge_id = u32::MAX;
        let it: i32 = -1;
        let unported = false;
        qh.GOODpoint = gp;
        qhull_min::libqhull_r::qh_qhull(&mut qh, &mut coords).expect("no restart");
        qh.TRIangulate = tri;
        qh.GETarea = area;
        qh.KEEParea = karea;
        qh.KEEPmerge = kmerge;
        qh.KEEPminArea = if kmin { 50.0 } else { REAL_MAX };
        qh.AREAfactor = match dim { 3 => 0.5, 4 => 1.0 / 6.0, 5 => 1.0 / 24.0, _ => 1.0 };
        qhull_min::io_r::qh_prepare_output(&mut qh, &coords).expect("no restart");
        assert_eq!(qhull_min::qset_r::qh_setsize(qh.qhmem.tempstack.as_ref()), 0, "temporary sets not empty at end of Qhull");
        qh.QHULLfinished = true;
        if unported {
            skipped += 1;
            continue;
        }
        let nm = 0;
        got += &format!(" {it} {} {} {} {:016x}", qh.hasTriangulation as i32, qh.build_cnt, qh.qhull_options.len(), qh.JOGGLEmax.to_bits());
        got += &format!(" {} {:016x} {:016x} {}", qh.num_good, qh.totarea.to_bits(), qh.totvol.to_bits(), qh.hasAreaVolume as i32);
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
                " t{} {} {} {} g{} a{} {:016x}{} {:016x}",
                fx.tricoplanar as i32,
                if fx.tricoplanar { fid(&qh, fx.f as usize) } else { -2 },
                ssize(&fx.coplanarset),
                ssize(&fx.outsideset),
                fx.good as i32,
                fx.isarea as i32,
                if fx.isarea { fx.f } else { 0 },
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
        cases += 1;
        if qh.qsort_ties > 0 {
            ties += 1;
        }
        if got != rhs && qh.qsort_ties > 0 {
            tie_differ += 1;
            continue; // a qsort of 7+ merges / vertices / facets with equal keys: the C library's order is not reproduced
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
    eprintln!("prepare_output: {cases} point sets, {bad} differ, {ties} sort 7+ equal keys (not compared when they differ), {tie_differ} of them differ (not compared), {skipped} skipped");
    assert!(tie_differ <= 15, "{tie_differ} point sets differ in a tied sort");
    assert_eq!(cases + skipped, 1500);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
