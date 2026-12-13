//! frontend.cpp's `triangulate_face` against the libmcut.a the engine links, on every face of the
//! meshes of tests/data/triangulate_face/gen.cpp (concave merged grid cells, closed prisms, faces
//! with a vertex repeated next to itself or across a slit, rotated): each face's triangulation equal.

use std::io::Read;

use mcut_min::frontend::triangulate_face;
use mcut_min::hmesh::*;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn triangulate_face_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/triangulate_face/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut cc = hmesh_t::new();
    let (mut meshes, mut faces, mut triangles) = (0usize, 0usize, 0usize);
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        match t[0] {
            "C" => {
                cc = hmesh_t::new();
                meshes += 1;
            }
            "V" => {
                cc.add_vertex(&[hexf(t[1]), hexf(t[2]), hexf(t[3])]);
            }
            "F" => {
                let k: usize = t[1].parse().unwrap();
                let vi: Vec<vertex_descriptor_t> = (0..k).map(|j| vertex_descriptor_t(t[2 + j].parse().unwrap())).collect();
                let fd = cc.add_face(&vi);
                assert_eq!(fd.0.to_string(), t[2 + k], "{line}");
            }
            "T" | "E" => {
                let fd = face_descriptor_t(t[1].parse().unwrap());
                let verts = cc.get_vertices_around_face(fd, 0);
                let mut tri: Vec<u32> = Vec::new();
                // the generator's context is created with flags 0: no debug message
                let mut ctx = mcut_min::frontend::context_debug_t::new(0);
                let got = match triangulate_face(&mut tri, &mut ctx, verts.len() as u32, &verts, &cc, fd) {
                    Err(e) => format!("E {} {}", fd.0, e),
                    Ok(()) => {
                        let mut s = format!("T {} {}", fd.0, tri.len());
                        for x in &tri {
                            s += &format!(" {}", x);
                        }
                        s
                    }
                };
                assert_eq!(got, line, "mesh {meshes}");
                faces += 1;
                triangles += tri.len() / 3;
            }
            other => panic!("unknown tag {other}"),
        }
    }
    eprintln!("triangulate_face_native_parity: {meshes} meshes, {faces} faces, {triangles} triangles, all equal");
    assert_eq!(meshes, 700);
}
