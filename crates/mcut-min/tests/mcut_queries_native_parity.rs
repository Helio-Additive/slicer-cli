//! mcGetConnectedComponentData's remaining queries (frontend.cpp 1797-3367: VERTEX_FLOAT,
//! DISPATCH_PERTURBATION_VECTOR, FACE, FACE_SIZE, FACE_ADJACENT_FACE, FACE_ADJACENT_FACE_SIZE,
//! EDGE, SEAM_VERTEX, with ORIGIN, FRAGMENT_SEAL_TYPE and an unknown flag) and
//! mcReleaseConnectedComponents (mcut.cpp 833-865, frontend.cpp 3431-3460) against the libmcut.a
//! the engine links: tests/data/mcut_queries/gen.cpp dispatches 120 mesh pairs through the public
//! API and queries every component (size, then data into buffers pre-filled with 0xA5, whole,
//! partial and invalid byte counts, the size caches filled by either query), then releases
//! components one, by a list with an unknown handle in it, and all. The port runs the same calls
//! through mcut-min's entry points and must print the generator's lines: every McResult, every
//! size and every buffer word.

use std::fmt::Write as _;
use std::io::Read;

use mcut_min::frontend::dispatch_mesh_t;
use mcut_min::mcut::*;
use mcut_min::preproc::vertex_array_t;

fn f64_of(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn u32s(l: &str) -> Vec<u32> {
    l.split(' ').skip(2).filter(|t| !t.is_empty()).map(|t| t.parse().unwrap()).collect()
}

struct Mesh {
    v: Vec<f64>,
    sizes: Vec<u32>,
    idx: Vec<u32>,
}

fn read_mesh(lines: &[&str], i: &mut usize) -> Mesh {
    let nv: usize = lines[*i].split(' ').nth(1).unwrap().parse().unwrap();
    *i += 1;
    let mut v = Vec::with_capacity(nv * 3);
    for _ in 0..nv {
        for x in lines[*i].split(' ').skip(1) {
            v.push(f64_of(x));
        }
        *i += 1;
    }
    let sizes = u32s(lines[*i]);
    *i += 1;
    let idx = u32s(lines[*i]);
    *i += 1;
    Mesh { v, sizes, idx }
}

struct Run {
    ctx: McContext,
    out: String,
}

impl Run {
    /// the generator's `hash_words`
    fn hash_words(&mut self, tag: &str, w: &[u32]) {
        let mut h: u64 = 1469598103934665603;
        for x in w {
            for c in format!("{x:08x}\n").bytes() {
                h = (h ^ c as u64).wrapping_mul(1099511628211);
            }
        }
        writeln!(self.out, "S# {tag} {h:016x} {}", w.len()).unwrap();
    }
    fn qsize(&mut self, tag: &str, cc: McConnectedComponent, flag: McFlags) -> usize {
        let mut nb: McSize = 0;
        let r = mcGetConnectedComponentData(self.ctx, cc, flag, 0, None, Some(&mut nb));
        writeln!(self.out, "Z {tag} {} {nb}", r as i32).unwrap();
        if r == MC_NO_ERROR {
            nb
        } else {
            0
        }
    }
    fn qdata(&mut self, tag: &str, cc: McConnectedComponent, flag: McFlags, bytes: usize, buf_bytes: usize) {
        let words = std::cmp::max(1, buf_bytes.div_ceil(4));
        let mut buf = vec![0xA5u8; words * 4];
        let r = mcGetConnectedComponentData(self.ctx, cc, flag, bytes, Some(&mut buf), None);
        writeln!(self.out, "Q {tag} {} {bytes} {buf_bytes}", r as i32).unwrap();
        let w: Vec<u32> = buf.chunks(4).map(|c| u32::from_ne_bytes([c[0], c[1], c[2], c[3]])).collect();
        self.hash_words(tag, &w);
    }
    fn count_all(&mut self, tag: &str) {
        let mut n: u32 = 0;
        let r = mcGetConnectedComponents(self.ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, 0, None, Some(&mut n));
        writeln!(self.out, "RL {tag} {} {n}", r as i32).unwrap();
    }
}

/// gen.cpp `run_case` through the port's entry points
fn run_case(c: usize, flags: McFlags, a: &Mesh, b: &Mesh) -> String {
    let mut run = Run { ctx: McContext(MC_NULL_HANDLE), out: String::new() };
    let mut ctx = McContext(MC_NULL_HANDLE);
    let err = mcCreateContext(Some(&mut ctx), 0);
    assert_eq!(err, MC_NO_ERROR);
    run.ctx = ctx;
    let src = dispatch_mesh_t {
        p_mesh_vertices: Some(vertex_array_t::Double(&a.v)),
        p_mesh_face_indices: Some(&a.idx),
        p_mesh_face_sizes: Some(&a.sizes),
        num_mesh_vertices: (a.v.len() / 3) as u32,
        num_mesh_faces: a.sizes.len() as u32,
    };
    let cut = dispatch_mesh_t {
        p_mesh_vertices: Some(vertex_array_t::Double(&b.v)),
        p_mesh_face_indices: Some(&b.idx),
        p_mesh_face_sizes: Some(&b.sizes),
        num_mesh_vertices: (b.v.len() / 3) as u32,
        num_mesh_faces: b.sizes.len() as u32,
    };
    let err = mcDispatch(ctx, flags, &src, &cut);
    let mut ncc: u32 = 0;
    if err == MC_NO_ERROR {
        mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, 0, None, Some(&mut ncc));
    }
    writeln!(run.out, "E {} {ncc}", err as i32).unwrap();
    let mut ccs = vec![McConnectedComponent(MC_NULL_HANDLE); ncc as usize];
    if ncc > 0 {
        mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, ncc, Some(&mut ccs), None);
    }
    for (k, &cc) in ccs.iter().enumerate() {
        let mut ty = [0u8; 4];
        mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_TYPE, 4, Some(&mut ty), None);
        writeln!(run.out, "K {k} {}", u32::from_ne_bytes(ty)).unwrap();
        let order = (c + k) % 3;
        let nb = run.qsize("vf", cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT);
        run.qdata("vf", cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT, nb, nb);
        if nb >= 24 {
            run.qdata("vf_part", cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT, nb - 12, nb);
        }
        run.qdata("vf_odd", cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT, 4, nb + 4);
        run.qdata("vf_oob", cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT, nb + 12, nb + 12);
        let nb = run.qsize("pv", cc, MC_CONNECTED_COMPONENT_DATA_DISPATCH_PERTURBATION_VECTOR);
        run.qdata("pv", cc, MC_CONNECTED_COMPONENT_DATA_DISPATCH_PERTURBATION_VECTOR, nb, nb);
        run.qdata("pv_odd", cc, MC_CONNECTED_COMPONENT_DATA_DISPATCH_PERTURBATION_VECTOR, 8, 24);
        let nfs = run.qsize("fs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_SIZE);
        let nf = run.qsize("f", cc, MC_CONNECTED_COMPONENT_DATA_FACE);
        if order == 0 {
            run.qdata("fs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_SIZE, nfs, nfs);
            run.qdata("f", cc, MC_CONNECTED_COMPONENT_DATA_FACE, nf, nf);
        } else {
            if order == 2 && nf >= 8 {
                run.qdata("f_part", cc, MC_CONNECTED_COMPONENT_DATA_FACE, nf / 2 / 4 * 4, nf);
            }
            run.qdata("f", cc, MC_CONNECTED_COMPONENT_DATA_FACE, nf, nf);
            run.qdata("fs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_SIZE, nfs, nfs);
        }
        if nfs >= 8 {
            run.qdata("fs_part", cc, MC_CONNECTED_COMPONENT_DATA_FACE_SIZE, nfs - 4, nfs);
        }
        run.qdata("fs_oob", cc, MC_CONNECTED_COMPONENT_DATA_FACE_SIZE, nfs + 4, nfs + 4);
        run.qdata("f_odd", cc, MC_CONNECTED_COMPONENT_DATA_FACE, 2, nf);
        let nas = run.qsize("afs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE);
        let na = run.qsize("af", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE);
        if order != 1 {
            run.qdata("afs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE, nas, nas);
            run.qdata("af", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE, na, na);
        } else {
            run.qdata("af", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE, na, na);
            run.qdata("afs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE, nas, nas);
        }
        run.qdata("afs_oob", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE, nas + 4, nas + 4);
        run.qdata("af_odd", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE, 6, na + 8);
        let nb = run.qsize("e", cc, MC_CONNECTED_COMPONENT_DATA_EDGE);
        run.qdata("e", cc, MC_CONNECTED_COMPONENT_DATA_EDGE, nb, nb);
        if nb >= 16 {
            run.qdata("e_part", cc, MC_CONNECTED_COMPONENT_DATA_EDGE, nb / 2 / 8 * 8, nb);
        }
        run.qdata("e_odd", cc, MC_CONNECTED_COMPONENT_DATA_EDGE, 4, nb + 4);
        run.qdata("e_oob", cc, MC_CONNECTED_COMPONENT_DATA_EDGE, nb + 8, nb + 8);
        let nb = run.qsize("sv", cc, MC_CONNECTED_COMPONENT_DATA_SEAM_VERTEX);
        run.qdata("sv", cc, MC_CONNECTED_COMPONENT_DATA_SEAM_VERTEX, nb, nb);
        if nb >= 8 {
            run.qdata("sv_part", cc, MC_CONNECTED_COMPONENT_DATA_SEAM_VERTEX, nb / 2 / 4 * 4, nb);
        }
        run.qdata("sv_oob", cc, MC_CONNECTED_COMPONENT_DATA_SEAM_VERTEX, nb + 4, nb + 4);
        run.qdata("or", cc, MC_CONNECTED_COMPONENT_DATA_ORIGIN, 4, 4);
        run.qdata("st", cc, MC_CONNECTED_COMPONENT_DATA_FRAGMENT_SEAL_TYPE, 4, 4);
        run.qdata("bad", cc, 0x7fffffff, 4, 4);
    }
    // the release calls
    if ncc >= 1 {
        let r = mcReleaseConnectedComponents(ctx, 1, Some(&ccs[0..1]));
        writeln!(run.out, "RL one {}", r as i32).unwrap();
        run.count_all("after_one");
        run.qdata("released", ccs[0], MC_CONNECTED_COMPONENT_DATA_TYPE, 4, 4);
        let r = mcReleaseConnectedComponents(ctx, 1, Some(&ccs[0..1]));
        writeln!(run.out, "RL again {}", r as i32).unwrap();
    }
    if ncc >= 3 {
        let list = [ccs[1], ccs[0], ccs[2]]; // ccs[0] is released already
        let r = mcReleaseConnectedComponents(ctx, 3, Some(&list));
        writeln!(run.out, "RL list {}", r as i32).unwrap();
        run.count_all("after_list");
        run.qdata("kept", ccs[2], MC_CONNECTED_COMPONENT_DATA_TYPE, 4, 4);
    }
    let r = mcReleaseConnectedComponents(ctx, 2, None);
    writeln!(run.out, "RL nullptr {}", r as i32).unwrap();
    if ncc >= 1 {
        let r = mcReleaseConnectedComponents(ctx, 0, Some(&ccs[0..1]));
        writeln!(run.out, "RL nocount {}", r as i32).unwrap();
    }
    let r = mcReleaseConnectedComponents(ctx, 0, None);
    writeln!(run.out, "RL all {}", r as i32).unwrap();
    run.count_all("after_all");
    let r = mcReleaseConnectedComponents(McContext(MC_NULL_HANDLE), 0, None);
    writeln!(run.out, "RL nullctx {}", r as i32).unwrap();
    let r = mcReleaseContext(ctx);
    writeln!(run.out, "RL context {}", r as i32).unwrap();
    let r = mcReleaseConnectedComponents(ctx, 0, None);
    writeln!(run.out, "RL deadctx {}", r as i32).unwrap();
    run.out
}

#[test]
fn mcut_queries_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/mcut_queries/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    // mcut's banner and kernel prints go to the same stdout
    let lines: Vec<&str> = text.lines().filter(|l| !l.starts_with("NOTE: MCUT") && !l.starts_with("[mcut-kernel]")).collect();
    let contexts_before = mcut_min::frontend::context_count();
    let (mut cases, mut components, mut queries) = (0usize, 0usize, 0usize);
    let mut i = 0usize;
    while i < lines.len() {
        let head: Vec<&str> = lines[i].split(' ').collect();
        assert_eq!(head[0], "C", "line {i}: {}", lines[i]);
        let c: usize = head[1].parse().unwrap();
        let flags: McFlags = head[2].parse().unwrap();
        i += 1;
        let a = read_mesh(&lines, &mut i);
        let b = read_mesh(&lines, &mut i);
        let start = i;
        while !lines[i].starts_with("D ") {
            i += 1;
        }
        let want: Vec<&str> = lines[start..i].to_vec();
        i += 1;
        let got_text = run_case(c, flags, &a, &b);
        let got: Vec<&str> = got_text.lines().collect();
        for (k, (g, w)) in got.iter().zip(want.iter()).enumerate() {
            assert_eq!(g, w, "case {c}, line {k}");
        }
        assert_eq!(got.len(), want.len(), "case {c}");
        cases += 1;
        components += got.iter().filter(|l| l.starts_with("K ")).count();
        queries += got.iter().filter(|l| l.starts_with("Q ") || l.starts_with("Z ")).count();
    }
    assert_eq!(mcut_min::frontend::context_count(), contexts_before);
    eprintln!("mcut_queries_native_parity: {cases} cases, {components} components, {queries} queries equal");
    assert_eq!(cases, 120);
}
