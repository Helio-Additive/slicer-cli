//! mcut's `cdt::triangulator_t<double>::insert_edges` and `conform_to_edges` (IGNORE, as frontend.cpp
//! builds the triangulator, and RESOLVE; with and without a minimum distance) after `insert_vertices`, against the engine's compiler instantiating triangulate.h
//! (tests/data/cdt_insert_edges/gen.cpp): every triangle, every vertex's triangle list, the fixed
//! edges, the overlap counts and the piece-to-originals map (in libc++'s iteration order); the same after `erase_outer_triangles`
//! after `eraseSuperTriangle` and after `erase_outer_triangles_and_holes` on copies.

use std::io::Read;

use mcut_min::cdt::cdt::{check_topology, edge_to_pieces_mapping, extract_edges_from_triangles, get_edge_to_split_vertices_map};
use mcut_min::cdt::triangulate::*;
use mcut_min::cdt::utils::edge_t;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn dump(tag: &str, tri: &triangulator_t) -> Vec<String> {
    let mut want = vec![format!("{} {} {} {}", tag, tri.vertices.len(), tri.triangles.len(), tri.vert_tris.len())];
    for p in &tri.vertices {
        want.push(format!("RV {:x} {:x}", p[0].to_bits(), p[1].to_bits()));
    }
        for tr in &tri.triangles {
            want.push(format!("RT {} {} {} {} {} {}", tr.vertices[0], tr.vertices[1], tr.vertices[2], tr.neighbors[0], tr.neighbors[1], tr.neighbors[2]));
        }
        for l in &tri.vert_tris {
            let mut s = format!("RA {}", l.len());
            for x in l {
                s += &format!(" {}", x);
            }
            want.push(s);
        }
        let mut s = format!("RF {} {}", tri.fixed_edges.bucket_count(), tri.fixed_edges.len());
    for e in tri.fixed_edges.keys() {
        s += &format!(" {} {}", e.v1(), e.v2());
    }
    want.push(s);
    let mut s = format!("RO {} {}", tri.overlap_count.bucket_count(), tri.overlap_count.len());
    for (k, v) in tri.overlap_count.items() {
        s += &format!(" {} {} {}", k.v1(), k.v2(), v);
    }
    want.push(s);
    let mut s = format!("RP {} {}", tri.piece_to_originals.bucket_count(), tri.piece_to_originals.len());
    for (k, v) in tri.piece_to_originals.items() {
        s += &format!(" {} {} {}", k.v1(), k.v2(), v.len());
        for e in &v {
            s += &format!(" {} {}", e.v1(), e.v2());
        }
    }
    want.push(s);
    want
}

#[test]
fn cdt_insert_edges_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/cdt_insert_edges/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().collect();
    let (mut cases, mut tris, mut overlaps, mut pieces) = (0usize, 0usize, 0usize, 0usize);
    let mut modes = [0usize; 4];
    let mut li = 0usize;
    while li < lines.len() {
        let t: Vec<&str> = lines[li].split(' ').collect();
        assert_eq!(t[0], "C");
        let mode: u32 = t[2].parse().unwrap();
        let mind = hexf(t[3]);
        let np: usize = t[4].parse().unwrap();
        let pts: Vec<[f64; 2]> = (0..np).map(|k| [hexf(t[5 + 2 * k]), hexf(t[6 + 2 * k])]).collect();
        let ne: usize = t[5 + 2 * np].parse().unwrap();
        let edges: Vec<edge_t> = (0..ne).map(|k| edge_t::new(t[6 + 2 * np + 2 * k].parse().unwrap(), t[7 + 2 * np + 2 * k].parse().unwrap())).collect();
        li += 1;
        let strategy = if mode == 1 || mode == 3 { action_on_intersecting_constraint_edges_t::RESOLVE } else { action_on_intersecting_constraint_edges_t::IGNORE };
        let mut tri = triangulator_t::with_options(vertex_insertion_order_t::AS_GIVEN, strategy, mind);
        let res = tri.insert_vertices(&pts).and_then(|_| if mode <= 1 { tri.insert_edges(&edges) } else { tri.conform_to_edges(&edges) });
        modes[mode as usize] += 1;
        if let Err(e) = res {
            assert_eq!(format!("E {}", e), lines[li], "case {cases}");
            li += 1;
            cases += 1;
            continue;
        }
        let mut want = dump("R", &tri);
        want.push(format!("TP {}", check_topology(&tri) as i32));
        let e2p = edge_to_pieces_mapping(&tri.piece_to_originals);
        let mut s = format!("EP {} {}", e2p.bucket_count(), e2p.len());
        for (k, v) in e2p.items() {
            s += &format!(" {} {} {}", k.v1(), k.v2(), v.len());
            for e in &v {
                s += &format!(" {} {}", e.v1(), e.v2());
            }
        }
        want.push(s);
        let e2s = get_edge_to_split_vertices_map(&e2p, &tri.vertices);
        let mut s = format!("ES {} {}", e2s.bucket_count(), e2s.len());
        for (k, v) in e2s.items() {
            s += &format!(" {} {} {}", k.v1(), k.v2(), v.len());
            for x in &v {
                s += &format!(" {}", x);
            }
        }
        want.push(s);
        let oc_len = tri.overlap_count.len();
        let po_len = tri.piece_to_originals.len();
        let mut t2 = tri.copy_construct(); // `triangulator_t t2 = tri;`
        t2.erase_outer_triangles();
        want.extend(dump("X", &t2));
        want.push(format!("TP {}", check_topology(&t2) as i32));
        let ex = extract_edges_from_triangles(&t2.triangles);
        let mut s = format!("EX {} {}", ex.bucket_count(), ex.len());
        for e in ex.keys() {
            s += &format!(" {} {}", e.v1(), e.v2());
        }
        want.push(s);
        let mut t3 = tri.copy_construct();
        t3.erase_super_triangle();
        want.extend(dump("Y", &t3));
        want.push(format!("TP {}", check_topology(&t3) as i32));
        let mut t4 = tri.copy_construct();
        t4.erase_outer_triangles_and_holes();
        want.extend(dump("Z", &t4));
        want.push(format!("TP {}", check_topology(&t4) as i32));
        for (j, w) in want.iter().enumerate() {
            assert_eq!(w.as_str(), lines[li + j], "case {cases} line {j}");
        }
        li += want.len();
        tris += tri.triangles.len();
        overlaps += oc_len;
        pieces += po_len;
        cases += 1;
    }
    eprintln!("cdt_insert_edges_native_parity: modes (insert IGNORE, insert RESOLVE, conform IGNORE, conform RESOLVE) {modes:?}");
    eprintln!("cdt_insert_edges_native_parity: {cases} polygons ({tris} triangles, {overlaps} overlap counts, {pieces} split pieces; each also after erase_outer_triangles, eraseSuperTriangle and erase_outer_triangles_and_holes), all equal");
    assert_eq!(cases, 700);
}
