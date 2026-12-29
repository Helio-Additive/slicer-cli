//! qhull-min poly_r.rs (qh_appendfacet, qh_appendvertex, qh_newfacet, qh_newridge, qh_removefacet,
//! qh_removevertex) and poly2_r.rs (qh_newvertex, qh_prependfacet) against qhull 2020.2 as the engine links it
//! (tests/data/poly/gen.cpp, libqhullstatic_r): 300 cases of 10 to 69 random list operations (hull dimension 2 to 4,
//! the memory sizes of qh_initqhull_mem, the sentinels of qh_initbuild); after every operation the result, the facet
//! list (ids and previous links), qh.newfacet_list / facet_next / visible_list, num_facets, the vertex list (ids,
//! previous links, newfacet, point), qh.newvertex_list and num_vertices equal.
use qhull_min::libqhull_r::{FacetId, QhT};
use qhull_min::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
use qhull_min::poly2_r::{qh_newvertex, qh_prependfacet};
use qhull_min::poly_r::{qh_appendfacet, qh_appendvertex, qh_newfacet, qh_newridge, qh_removefacet, qh_removevertex};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn fid(qh: &QhT, f: FacetId) -> i64 {
    if f == 0 {
        -1
    } else {
        qh.facets[f].id as i64
    }
}

fn vid(qh: &QhT, v: usize) -> i64 {
    if v == 0 {
        -1
    } else {
        qh.vertices[v].id as i64
    }
}

fn state(qh: &QhT) -> String {
    let mut s = String::from(" | F");
    let mut f = qh.facet_list;
    while f != 0 {
        s += &format!(" {} {}", fid(qh, f), fid(qh, qh.facets[f].previous));
        f = qh.facets[f].next;
    }
    s += &format!(" | {} {} {} {} | V", fid(qh, qh.newfacet_list), fid(qh, qh.facet_next), fid(qh, qh.visible_list), qh.num_facets);
    let mut v = qh.vertex_list;
    while v != 0 {
        let vx = &qh.vertices[v];
        s += &format!(" {} {} {} {}", vid(qh, v), vid(qh, vx.previous), vx.newfacet as i32, vx.point.map_or(-1, |p| p as i64));
        v = vx.next;
    }
    s += &format!(" | {} {}", vid(qh, qh.newvertex_list), qh.num_vertices);
    s
}

#[test]
fn poly_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/poly/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut qh = QhT::qh_zero();
    let mut local: FacetId = 0;
    let (mut cases, mut ops, mut bad) = (0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        if let Some(rest) = row.strip_prefix("C ") {
            let t: Vec<&str> = rest.split_ascii_whitespace().collect();
            qh = QhT::qh_zero();
            qh.hull_dim = t[0].parse().unwrap();
            let normal_size = qh.hull_dim * 8;
            qh.DISTround = hd(t[1]);
            qh.MINoutside = hd(t[2]);
            qh.FORCEoutput = t[3] == "1";
            qh.APPROXhull = t[4] == "1";
            qh.tracefacet_id = u32::MAX;
            qh.tracevertex_id = u32::MAX;
            // qh_initqhull_mem for a hull with merging: vertexT 48, ridgeT 32, mergeT 72, facetT 120 bytes
            qh_meminitbuffers(&mut qh.qhmem, 0, 8, 18, 0x10000, 0x20000);
            for sz in [48, 32, 72, 120] {
                qh_memsize(&mut qh.qhmem, sz);
            }
            let i = 16 + (qh.hull_dim - 1) * 8;
            qh_memsize(&mut qh.qhmem, i);
            qh_memsize(&mut qh.qhmem, normal_size);
            qh_memsize(&mut qh.qhmem, i + 8);
            qh_memsetup(&mut qh.qhmem);
            // qh_initbuild's lists
            qh.facet_id = 0;
            qh.vertex_id = 0;
            qh.ridge_id = 0;
            let tail = qh_newfacet(&mut qh);
            qh.facet_list = tail;
            qh.newfacet_list = tail;
            qh.facet_tail = tail;
            qh.num_facets = 0;
            qh.num_vertices = 0;
            qh.num_visible = 0;
            let vtail = qh_newvertex(&mut qh, None);
            qh.vertex_list = vtail;
            qh.newvertex_list = vtail;
            qh.vertex_tail = vtail;
            local = 0;
            cases += 1;
            continue;
        }
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let a: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let by_id = |id: &str| -> usize { id.parse::<usize>().unwrap() + 3 }; // facet ids from 0; slots 0-2 are NULL and the two sentinels
        let by_vid = |id: &str| -> usize { id.parse::<usize>().unwrap() + 1 }; // vertex ids from 0; slot 0 is NULL
        let mut res = String::new();
        match a[0] {
            "skip" => {}
            "appendfacet" => {
                let f = qh_newfacet(&mut qh);
                qh_appendfacet(&mut qh, f);
                let fx = &qh.facets[f];
                res = format!(
                    " {} {} {:016x} {} {} {}",
                    fx.id,
                    fx.neighbors.as_ref().unwrap().maxsize,
                    fx.maxoutside.to_bits(),
                    fx.simplicial as i32,
                    fx.good as i32,
                    fx.newfacet as i32
                );
            }
            "prependfacet" => {
                let which: i32 = a[1].parse().unwrap();
                let f = qh_newfacet(&mut qh);
                // a list pointer of qh is copied in and back (the C call aliases it)
                let mut l = match which {
                    0 => qh.facet_list,
                    1 => qh.visible_list,
                    2 => qh.newfacet_list,
                    _ => local,
                };
                qh_prependfacet(&mut qh, f, &mut l);
                match which {
                    0 => qh.facet_list = l,
                    1 => qh.visible_list = l,
                    2 => qh.newfacet_list = l,
                    _ => local = l,
                }
                res = format!(" {} {}", fid(&qh, f), fid(&qh, local));
            }
            "removefacet" => {
                let f = by_id(a[1]);
                if f == local {
                    local = 0;
                }
                qh_removefacet(&mut qh, f);
            }
            "setfacetptr" => {
                let f = by_id(a[2]);
                match a[1] {
                    "0" => qh.newfacet_list = f,
                    "1" => qh.facet_next = f,
                    _ => qh.visible_list = f,
                }
            }
            "appendvertex" => {
                let p: i64 = a[1].parse().unwrap();
                let v = qh_newvertex(&mut qh, if p < 0 { None } else { Some(p as usize) });
                qh_appendvertex(&mut qh, v);
                res = format!(" {}", vid(&qh, v));
            }
            "removevertex" => {
                qh_removevertex(&mut qh, by_vid(a[1]));
                // then, in one of two cases, qh.newvertex_list is moved (printed after the "=")
                if let Some(rest) = rhs.strip_prefix(" newvertexlist ") {
                    let id = rest.split_ascii_whitespace().next().unwrap();
                    qh.newvertex_list = by_vid(id);
                    res = format!(" newvertexlist {id}");
                }
            }
            "newridge" => {
                let r = qh_newridge(&mut qh);
                res = format!(" {}", qh.ridges[r].id);
            }
            other => panic!("line {}: unknown op {other}", ln + 1),
        }
        let got = format!("{res}{}", state(&qh));
        ops += 1;
        if got != rhs {
            bad += 1;
            first.get_or_insert(format!("line {} ({lhs}): got {got} want {rhs}", ln + 1));
        }
    }
    eprintln!("poly: {cases} cases, {ops} operations, {bad} differ");
    assert_eq!(cases, 300);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
