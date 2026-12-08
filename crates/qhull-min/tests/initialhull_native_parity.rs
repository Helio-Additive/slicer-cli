//! qhull-min poly2_r.rs `qh_initialhull` (with `qh_resetlists`, `qh_checkpolygon`, `qh_checklists`,
//! `qh_checkfacet`, `qh_checkvertex`, `qh_checkconvex`, `qh_pointid`) against qhull 2020.2 as the engine links it
//! (tests/data/initialhull/gen.cpp, libqhullstatic_r), run as qh_initbuild runs it (qh_maxmin, qh_detroundoff,
//! qh_initialvertices, qh_initialhull) on 1,500 full-dimensional point sets of dimension 2 to 5, with "Qt"'s default
//! premerge or without merging, 'Po' and 'Q10' sometimes: every facet (id, orientation, flags, normal, offset,
//! vertices, neighbors, centrum), every vertex (newfacet, visitid, seen), the interior point, the lists, the visit
//! counters, Zprocessed, max_outside, Wnewvertexmax, DISTround, the counts and qh.qhull_options equal.
use qhull_min::geom2_r::{qh_detroundoff, qh_maxmin};
use qhull_min::libqhull_r::{QhT, QH_ASCENTRUM, REAL_MAX, REAL_MIN};
use qhull_min::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
use qhull_min::poly2_r::{qh_initialhull, qh_initialvertices, qh_newvertex};
use qhull_min::poly_r::qh_newfacet;
use qhull_min::qset_r::qh_settempfree;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn bd(v: f64) -> String {
    format!(" {:016x}", v.to_bits())
}

#[test]
fn initialhull_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/initialhull/vectors.txt.gz")).expect("vectors");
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
        qh.normal_size = dim as i32 * 8;
        qh.NEARzero = vec![0.0; dim];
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
        let coords: Vec<f64> = (0..n * dim).map(|k| hd(t[6 + k])).collect();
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
        let fid = |qh: &QhT, f: usize| -> i64 { if f == 0 { -1 } else { qh.facets[f].id as i64 } };
        let mut got = String::new();
        let mut f = qh.facet_list;
        while f != 0 && qh.facets[f].next != 0 {
            let fx = &qh.facets[f];
            got += &format!(" {} {} {} {}", fx.id, fx.toporient as i32, fx.flipped as i32, fx.newfacet as i32);
            for v in &fx.normal {
                got += &bd(*v);
            }
            got += &bd(fx.offset);
            got += " |";
            for v in fx.vertices.as_ref().unwrap().elements() {
                got += &format!(" {}", qh.vertices[v].id);
            }
            got += " |";
            for nb in fx.neighbors.as_ref().unwrap().elements() {
                got += &format!(" {}", qh.facets[nb].id);
            }
            got += " |";
            match &fx.center {
                Some(c) => {
                    for v in c.iter() {
                        got += &bd(*v);
                    }
                }
                None => got += " -",
            }
            got += " ;";
            f = fx.next;
        }
        got += " #";
        let mut v = qh.vertex_list;
        while v != 0 && qh.vertices[v].next != 0 {
            let vx = &qh.vertices[v];
            got += &format!(" {} {} {} {}", vx.id, vx.newfacet as i32, vx.visitid, vx.seen as i32);
            v = vx.next;
        }
        got += " #";
        for x in &qh.interior_point {
            got += &bd(*x);
        }
        got += &format!(
            " | {} {} {} {} {} {} {}",
            fid(&qh, qh.facet_next),
            fid(&qh, qh.newfacet_list),
            fid(&qh, qh.visible_list),
            qh.NARROWhull as i32,
            qh.vertex_visit,
            qh.visit_id,
            qh.zprocessed
        );
        got += &(bd(qh.max_outside) + &bd(qh.wnewvertexmax) + &bd(qh.DISTround));
        got += &format!(" {} {} ", qh.num_facets, qh.num_vertices);
        got += &qh.qhull_options.bytes().map(|b| format!("{b:02x}")).collect::<String>();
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
    eprintln!("initialhull: {cases} hulls, {bad} differ");
    assert_eq!(cases, 1500);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
