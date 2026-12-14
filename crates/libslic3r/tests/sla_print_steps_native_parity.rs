//! sla_print_steps.rs against the pin's SLAPrintSteps.cpp compiled with the engine's flags
//! (tests/data/sla_print_steps/gen.cpp): OBJ_STEP_LABELS / PRINT_STEP_LABELS, FaceHash::to_chars / hash /
//! facekey / FaceHash() / find, and remove_unconnected_vertices.
use libslic3r::normal_utils::{indexed_triangle_set, Vec3crd, Vec3f};
use libslic3r::sla_print_steps::{obj_step_labels, print_step_labels, remove_unconnected_vertices, FaceHash};
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn sla_print_steps_match_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sla_print_steps/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let rows: Vec<&str> = text.lines().collect();
    let (mut labels, mut hashes, mut keys, mut finds, mut found, mut meshes) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut bad: Vec<String> = Vec::new();
    let read_vertices = |rows: &[&str], at: usize, n: usize| -> Vec<Vec3f> {
        (0..n)
            .map(|k| {
                let t: Vec<&str> = rows[at + k].split_ascii_whitespace().collect();
                assert_eq!(t[0], "V");
                Vec3f::new(hf(t[1]), hf(t[2]), hf(t[3]))
            })
            .collect()
    };
    let mut i = 0;
    while i < rows.len() {
        let t: Vec<&str> = rows[i].split_ascii_whitespace().collect();
        match t[0] {
            "L" => {
                labels += 1;
                let idx: usize = t[2].parse().unwrap();
                let want = t[3..].join(" ");
                let got = if t[1] == "O" { obj_step_labels(idx) } else { print_step_labels(idx) };
                if got != want {
                    bad.push(format!("label {} {idx}: {got:?} / {want:?}", t[1]));
                }
                i += 1;
            }
            "C" => {
                hashes += 1;
                let v = [t[1].parse::<i64>().unwrap(), t[2].parse::<i64>().unwrap(), t[3].parse::<i64>().unwrap()];
                let want = t.get(4).copied().unwrap_or("");
                if FaceHash::hash(&v) != want {
                    bad.push(format!("hash {v:?}: {} / {want}", FaceHash::hash(&v)));
                }
                i += 1;
            }
            "M" => {
                meshes += 1;
                let (nv, nf): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
                let mut a = indexed_triangle_set::default();
                a.vertices = read_vertices(&rows, i + 1, nv);
                i += 1 + nv;
                for k in 0..nf {
                    let f: Vec<&str> = rows[i + k].split_ascii_whitespace().collect();
                    assert_eq!(f[0], "F");
                    let face = Vec3crd::new(f[1].parse().unwrap(), f[2].parse().unwrap(), f[3].parse().unwrap());
                    keys += 1;
                    let want = f.get(4).copied().unwrap_or("");
                    let got = FaceHash::facekey(&face, &a.vertices);
                    if got != want && bad.len() < 20 {
                        bad.push(format!("facekey mesh {meshes} face {k}: {got} / {want}"));
                    }
                    a.indices.push(face);
                }
                i += nf;
                let n: Vec<&str> = rows[i].split_ascii_whitespace().collect();
                assert_eq!(n[0], "N");
                let (bv, bf): (usize, usize) = (n[1].parse().unwrap(), n[2].parse().unwrap());
                let b_vertices = read_vertices(&rows, i + 1, bv);
                i += 1 + bv;
                let fh = FaceHash::new(&a);
                for k in 0..bf {
                    let g: Vec<&str> = rows[i + k].split_ascii_whitespace().collect();
                    assert_eq!(g[0], "G");
                    let face = Vec3crd::new(g[1].parse().unwrap(), g[2].parse().unwrap(), g[3].parse().unwrap());
                    finds += 1;
                    let want = g[4] == "1";
                    found += want as usize;
                    if fh.find(&FaceHash::facekey(&face, &b_vertices)) != want {
                        bad.push(format!("find mesh {meshes} face {k}"));
                    }
                }
                i += bf;
                let r: Vec<&str> = rows[i].split_ascii_whitespace().collect();
                assert_eq!(r[0], "R");
                let (rv, rf): (usize, usize) = (r[1].parse().unwrap(), r[2].parse().unwrap());
                let want_v = read_vertices(&rows, i + 1, rv);
                i += 1 + rv;
                let want_f: Vec<Vec3crd> = (0..rf)
                    .map(|k| {
                        let f: Vec<&str> = rows[i + k].split_ascii_whitespace().collect();
                        Vec3crd::new(f[1].parse().unwrap(), f[2].parse().unwrap(), f[3].parse().unwrap())
                    })
                    .collect();
                i += rf;
                let got = remove_unconnected_vertices(&a);
                let same_v = got.vertices.len() == want_v.len()
                    && got.vertices.iter().zip(&want_v).all(|(p, q)| (0..3).all(|c| p[c].to_bits() == q[c].to_bits()));
                if !same_v || got.indices != want_f {
                    bad.push(format!("remove_unconnected_vertices mesh {meshes}"));
                }
            }
            other => panic!("unexpected row {other}"),
        }
    }
    eprintln!(
        "labels {labels}, hash {hashes}, facekey {keys} faces in {meshes} meshes, find {finds} ({found} found), \
         remove_unconnected_vertices {meshes} meshes; {} differences {:?}",
        bad.len(),
        &bad[..bad.len().min(5)]
    );
    assert_eq!((labels, hashes, meshes), (9, 2000, 200));
    assert!(found > 0 && found < finds);
    assert!(bad.is_empty());
}
