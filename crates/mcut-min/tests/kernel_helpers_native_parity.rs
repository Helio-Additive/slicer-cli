//! kernel.cpp's free helpers against the libmcut.a the engine links: `linear_projection_sort`,
//! `have_same_coordinate`, `mesh_is_closed`, `ps_get_ivtx_registry_entry_faces`, `is_virtual_face`,
//! `mark_seam_vertices`
//! on the inputs of tests/data/kernel_helpers/gen.cpp.

use std::io::Read;

use mcut_min::hmesh::*;
use mcut_min::kernel::*;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn kernel_helpers_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/kernel_helpers/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");

    let (mut sorts, mut meshes, mut entries, mut seams) = (0usize, 0usize, 0usize, 0usize);
    let mut m = hmesh_t::new();
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        match t[0] {
            "L" => {
                let n: usize = t[1].parse().unwrap();
                let pts: Vec<(vd_t, [f64; 3])> =
                    (0..n).map(|k| (vertex_descriptor_t(t[2 + 4 * k].parse().unwrap()), [hexf(t[3 + 4 * k]), hexf(t[4 + 4 * k]), hexf(t[5 + 4 * k])])).collect();
                let s = linear_projection_sort(&pts);
                let mut got = t[..2 + 4 * n].join(" ") + " |";
                for v in &s {
                    got += &format!(" {}", v.0);
                }
                got += &format!(" | {} {} {}", have_same_coordinate(&pts, 0) as i32, have_same_coordinate(&pts, 1) as i32, have_same_coordinate(&pts, 2) as i32);
                assert_eq!(got, line);
                sorts += 1;
            }
            "M" => {
                let nf: usize = t[2].parse().unwrap();
                m = hmesh_t::new();
                for k in 0..8u32 {
                    m.add_vertex_xyz((k & 1) as f64, ((k >> 1) & 1) as f64, ((k >> 2) & 1) as f64);
                }
                let q = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
                for f in q.iter().take(nf) {
                    let vi: Vec<vd_t> = f.iter().map(|x| vertex_descriptor_t(*x)).collect();
                    m.add_face(&vi);
                }
                let nrem: usize = t[3].parse().unwrap();
                for r in 0..nrem {
                    m.remove_face(face_descriptor_t(t[4 + r].parse().unwrap()));
                }
                let mut got = t[..4 + nrem].join(" ");
                got += &format!(" {}", mesh_is_closed(&m) as i32);
                assert_eq!(got, line);
                meshes += 1;
            }
            "E" => {
                let e = edge_descriptor_t(t[1].parse().unwrap());
                let f = face_descriptor_t(t[2].parse().unwrap());
                let fs = ps_get_ivtx_registry_entry_faces(&m, &(e, f));
                let got = format!("E {} {} {} {} {} {} {}", e.0, f.0, fs[0].0, fs[1].0, fs[2].0, is_virtual_face(fs[1]) as i32, is_virtual_face(fs[2]) as i32);
                assert_eq!(got, line);
                entries += 1;
            }
            "S" => {
                let nv: usize = t[1].parse().unwrap();
                let nf: usize = t[2].parse().unwrap();
                let mut flags: Vec<bool> = (0..nf).map(|k| t[3 + k] == "1").collect();
                let ps: i32 = t[3 + nf].parse().unwrap();
                let m1: i32 = t[4 + nf].parse().unwrap();
                let mut mesh = hmesh_t::new();
                for k in 0..nv {
                    mesh.add_vertex_xyz(k as f64, 0.0, 0.0);
                }
                mark_seam_vertices(&mut flags, &mesh, ps, m1);
                let mut got = t[..5 + nf].join(" ") + " |";
                got += &format!(" {}", flags.len());
                for b in &flags {
                    got += &format!(" {}", *b as i32);
                }
                assert_eq!(got, line);
                seams += 1;
            }
            other => panic!("unknown tag {other}"),
        }
    }
    eprintln!("kernel_helpers_native_parity: {sorts} point lists, {meshes} meshes, {entries} registry entries, {seams} seam flag vectors, all equal");
    assert_eq!(sorts, 1500);
}
