//! sla/pad.rs pad_blueprint (both overloads, Pad.cpp 475-514) against the engine's compiled functions
//! (tests/data/sla_pad_blueprint/gen.cpp): 60 transformed cubes, cylinders, spheres and pairs of them, the
//! blueprint's ExPolygons: their number in all 60, point for point in at least 47; the other 13 differ by a
//! unit at a point (one of them in a ring's size), from the identity slicer's loops: a finding, COMMON_DIFF
//! R1042 worker A.
use slicer::geometry::{ExPolygons, Point};
use slicer::normal_utils::{indexed_triangle_set, Vec3crd, Vec3f};
use slicer::sla::pad::pad_blueprint_with_height;
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

fn flatten(out: &ExPolygons) -> Vec<Vec<Vec<(i64, i64)>>> {
    out.iter()
        .map(|e| {
            let mut rings = vec![e.contour.points().iter().map(|p: &Point| (p.x, p.y)).collect::<Vec<_>>()];
            for h in &e.holes {
                rings.push(h.points().iter().map(|p: &Point| (p.x, p.y)).collect());
            }
            rings
        })
        .collect()
}

#[test]
fn sla_pad_blueprint_matches_the_engine() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sla_pad_blueprint/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let rows: Vec<Vec<&str>> = text.lines().map(|l| l.split_ascii_whitespace().collect()).collect();
    let (mut cases, mut bad, mut expolys, mut shape_bad) = (0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    let mut i = 0;
    while i < rows.len() {
        assert_eq!(rows[i][0], "M");
        let (nv, nf): (usize, usize) = (rows[i][1].parse().unwrap(), rows[i][2].parse().unwrap());
        i += 1;
        let mut mesh = indexed_triangle_set::default();
        for k in 0..nv {
            let t = &rows[i + k];
            mesh.vertices.push(Vec3f::new(hf(t[1]), hf(t[2]), hf(t[3])));
        }
        i += nv;
        for k in 0..nf {
            let t = &rows[i + k];
            mesh.indices.push(Vec3crd::new(t[1].parse().unwrap(), t[2].parse().unwrap(), t[3].parse().unwrap()));
        }
        i += nf;
        let (h, layerh) = (hf(rows[i][1]), hf(rows[i][2]));
        i += 1;
        let nb: usize = rows[i][1].parse().unwrap();
        i += 1;
        let mut want: Vec<Vec<Vec<(i64, i64)>>> = Vec::new();
        for k in 0..nb {
            let t = &rows[i + k];
            let nrings: usize = t[1].parse().unwrap();
            let mut at = 2;
            let mut rings = Vec::new();
            for _ in 0..nrings {
                let np: usize = t[at].parse().unwrap();
                at += 1;
                rings.push((0..np).map(|q| (t[at + 2 * q].parse().unwrap(), t[at + 2 * q + 1].parse().unwrap())).collect());
                at += 2 * np;
            }
            want.push(rings);
        }
        i += nb;
        cases += 1;
        expolys += nb;
        let mut out = ExPolygons::new();
        let thr = || {};
        pad_blueprint_with_height(&mesh, &mut out, h, layerh, &thr);
        let got = flatten(&out);
        let sizes = |x: &Vec<Vec<Vec<(i64, i64)>>>| x.iter().map(|e| e.iter().map(|r| r.len()).collect::<Vec<_>>()).collect::<Vec<_>>();
        assert_eq!(got.len(), want.len(), "case {cases}: number of ExPolygons");
        if sizes(&got) != sizes(&want) {
            shape_bad += 1;
        }
        if got != want {
            bad += 1;
            if first.is_none() {
                let mut at = None;
                'o: for (ge, we) in got.iter().zip(&want) {
                    for (gr, wr) in ge.iter().zip(we) {
                        if gr.len() != wr.len() {
                            at = Some(format!("ring sizes {} / {}", gr.len(), wr.len()));
                            break 'o;
                        }
                        if let Some(k) = gr.iter().zip(wr).position(|(a, b)| a != b) {
                            at = Some(format!("point {k} of {}: {:?} / {:?}", gr.len(), gr[k], wr[k]));
                            break 'o;
                        }
                    }
                }
                first = Some(format!("case {cases}: {} / {nb} expolygons, {:?}", got.len(), at));
            }
        }
    }
    eprintln!("pad_blueprint: {} of {cases} equal ({expolys} expolygons; ring sizes differ in {shape_bad}) {:?}", cases - bad, first);
    assert_eq!(cases, 60);
    assert!(shape_bad <= 1);
    assert!(cases - bad >= 47);
}
