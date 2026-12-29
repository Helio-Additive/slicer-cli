//! CGAL 5.4's `sdf_values_postprocessing` and the Surface_mesh_segmentation filters
//! (`Bilateral_filtering` with its parameter variants, `Median_filtering`) against CGAL on the meshes
//! and values of tests/data/sdf_postprocessing/gen.cpp: every value bit for bit.

use std::io::Read;

use cgal_min::mesh_segmentation::sdf_values_postprocessing;
use cgal_min::surface_mesh::Surface_mesh;
use cgal_min::surface_mesh_segmentation::internal::filters::{bilateral_filtering, median_filtering};

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn vals(line: &str, tag: &str) -> Vec<f64> {
    let t: Vec<&str> = line.split(' ').collect();
    assert_eq!(t[0], tag);
    t[1..].iter().map(|s| hexf(s)).collect()
}

fn line_of(tag: &str, v: &[f64]) -> String {
    let mut s = tag.to_string();
    for x in v {
        s += &format!(" {:x}", x.to_bits());
    }
    s
}

#[test]
fn sdf_postprocessing_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sdf_postprocessing/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().collect();
    let (mut meshes, mut filters, mut faces) = (0usize, [0usize; 4], 0usize);
    let mut li = 0usize;
    while li < lines.len() {
        let c: Vec<&str> = lines[li].split(' ').collect();
        assert_eq!(c[0], "C");
        let (nv, nf): (usize, usize) = (c[2].parse().unwrap(), c[3].parse().unwrap());
        li += 1;
        let mut m = Surface_mesh::new();
        let mut vs = Vec::new();
        for _ in 0..nv {
            let t: Vec<&str> = lines[li].split(' ').collect();
            vs.push(m.add_vertex([hexf(t[1]), hexf(t[2]), hexf(t[3])]));
            li += 1;
        }
        for _ in 0..nf {
            let t: Vec<&str> = lines[li].split(' ').collect();
            let (a, b, d): (usize, usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap(), t[3].parse().unwrap());
            m.add_face(vs[a], vs[b], vs[d]);
            li += 1;
        }
        // postprocessing
        let mut v = vals(lines[li], "I");
        li += 1;
        let (mn, mx) = sdf_values_postprocessing(&m, &mut v);
        assert_eq!(format!("P {:x} {:x}", mn.to_bits(), mx.to_bits()), lines[li], "mesh {meshes}");
        li += 1;
        assert_eq!(line_of("O", &v), lines[li], "mesh {meshes} postprocessed values");
        li += 1;
        // filters
        for _ in 0..3 {
            let mut v = vals(lines[li], "I");
            li += 1;
            let w: Vec<&str> = lines[li].split(' ').collect();
            let (ws, fk): (usize, usize) = (w[1].parse().unwrap(), w[2].parse().unwrap());
            li += 1;
            match fk {
                0 => bilateral_filtering(&m, ws, &mut v, None, None),
                1 => bilateral_filtering(&m, ws, &mut v, None, Some(0.3)),
                2 => bilateral_filtering(&m, ws, &mut v, Some(1.0), Some(0.4)),
                _ => median_filtering(&m, ws, &mut v),
            }
            filters[fk] += 1;
            assert_eq!(line_of("O", &v), lines[li], "mesh {meshes} filter {fk} window {ws}");
            li += 1;
        }
        faces += nf;
        meshes += 1;
    }
    eprintln!("sdf_postprocessing_native_parity: {meshes} meshes ({faces} faces), filters (bilateral, bilateral range, bilateral spatial, median) {filters:?}, all equal");
    assert_eq!(meshes, 120);
}
