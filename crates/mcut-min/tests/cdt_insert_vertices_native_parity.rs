//! mcut's `cdt::triangulator_t<double>::insert_vertices` (and the super-triangle, walking search,
//! splits and Delaunay flips under it) against the engine's compiler instantiating triangulate.h
//! (tests/data/cdt_insert_vertices/gen.cpp): the vertices, every triangle and every vertex's
//! triangle list, or the exception.

use std::io::Read;

use mcut_min::cdt::triangulate::*;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn cdt_insert_vertices_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/cdt_insert_vertices/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().collect();
    let (mut cases, mut errors, mut tris, mut customs) = (0usize, 0usize, 0usize, 0usize);
    let mut li = 0usize;
    while li < lines.len() {
        let t: Vec<&str> = lines[li].split(' ').collect();
        assert_eq!(t[0], "C");
        let random_order = t[2] == "1";
        let custom = t[3] == "1";
        let split: usize = t[4].parse().unwrap();
        let n: usize = t[5].parse().unwrap();
        let pts: Vec<[f64; 2]> = (0..n).map(|k| [hexf(t[6 + 2 * k]), hexf(t[7 + 2 * k])]).collect();
        li += 1;
        let mut tri = triangulator_t::new(if random_order { vertex_insertion_order_t::RANDOM } else { vertex_insertion_order_t::AS_GIVEN });
        if custom {
            use mcut_min::cdt::utils::{triangle_t, NULL_NEIGHBOUR};
            tri.vertices = vec![[-20.0, -20.0], [20.0, -20.0], [20.0, 20.0], [-20.0, 20.0]];
            tri.triangles = vec![triangle_t::make([0, 1, 2], [NULL_NEIGHBOUR, NULL_NEIGHBOUR, 1]), triangle_t::make([0, 2, 3], [0, NULL_NEIGHBOUR, NULL_NEIGHBOUR])];
            tri.vert_tris = vec![vec![0, 1], vec![0], vec![0, 1], vec![1]];
            tri.initialise_with_custom_supergeometry();
            customs += 1;
        }
        let mut res = tri.insert_vertices(&pts[..split]);
        if res.is_ok() && split < n {
            res = tri.insert_vertices(&pts[split..]);
        }
        match res {
            Err(e) => {
                assert_eq!(format!("E {}", e), lines[li], "case {cases}");
                li += 1;
                errors += 1;
            }
            Ok(()) => {
                let mut want = vec![format!("R {} {}", tri.vertices.len(), tri.triangles.len())];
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
                for (j, w) in want.iter().enumerate() {
                    assert_eq!(w.as_str(), lines[li + j], "case {cases} line {j}");
                }
                li += want.len();
                tris += tri.triangles.len();
            }
        }
        cases += 1;
    }
    eprintln!("cdt_insert_vertices_native_parity: {cases} point sets ({errors} exceptions, {tris} triangles, {customs} on a custom super-geometry), all equal");
    assert_eq!(cases, 600);
}
