//! mcut's entry points (mcut.cpp) end to end against the libmcut.a the engine links: every case of
//! tests/data/kernel_dispatch/gen.cpp is driven through mcut-min's `mcCreateContext`,
//! `mcDispatch`, `mcGetConnectedComponents` (count of the fragments, count and list of all
//! components) and `mcGetConnectedComponentData` (VERTEX_DOUBLE and FACE_TRIANGULATION, size
//! then data; TYPE; PATCH_LOCATION of fragments and patches; FRAGMENT_LOCATION of fragments; for
//! cases 200-259 VERTEX_MAP, FACE_MAP and FACE_TRIANGULATION_MAP into zeroed buffers) and
//! `mcReleaseContext`, exactly as the generator calls the library, and the lines it prints ("FR",
//! "FL", the hashed vertices, triangles and maps, "FM", "E" with mcDispatch's McResult and the
//! fragment count) must be the generator's.

use std::fmt::Write as _;
use std::io::Read;

use mcut_min::frontend::dispatch_mesh_t;
use mcut_min::mcut::*;
use mcut_min::preproc::vertex_array_t;

fn hx(d: f64) -> String {
    format!("{:x}", d.to_bits())
}

fn f64_of(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn dump_vec(out: &mut String, tag: &str, v: &[u32]) {
    write!(out, "{} {}", tag, v.len()).unwrap();
    for x in v {
        write!(out, " {x}").unwrap();
    }
    out.push('\n');
}

fn u32s(l: &str, skip: usize) -> Vec<u32> {
    l.split(' ').skip(skip).filter(|t| !t.is_empty()).map(|t| t.parse().unwrap()).collect()
}

/// the generator's KD_HASHED: FNV-1a of the block's text and its line count
fn hashed(out: &mut String, tag: &str, f: impl FnOnce(&mut String)) {
    if std::env::var_os("KD_FULL").is_some() {
        f(out);
        return;
    }
    let mut text = String::new();
    f(&mut text);
    let mut h: u64 = 1469598103934665603;
    let mut lines = 0usize;
    for c in text.bytes() {
        h = (h ^ c as u64).wrapping_mul(1099511628211);
        lines += (c == b'\n') as usize;
    }
    writeln!(out, "S# {tag} {h:016x} {lines}").unwrap();
}

fn u32s_of_bytes(b: &[u8]) -> Vec<u32> {
    b.chunks(4).map(|c| u32::from_ne_bytes([c[0], c[1], c[2], c[3]])).collect()
}

/// One case through the port's entry points, printed as the generator prints it (gen.cpp 852-905)
fn run_case(c: u32, op: u32, a: &(Vec<f64>, Vec<u32>, Vec<u32>), b: &(Vec<f64>, Vec<u32>, Vec<u32>)) -> String {
    let mut out = String::new();
    let mut ctx = McContext(MC_NULL_HANDLE);
    let mut err = mcCreateContext(Some(&mut ctx), 0);
    assert_eq!(err, MC_NO_ERROR);
    let src = dispatch_mesh_t {
        p_mesh_vertices: Some(vertex_array_t::Double(&a.0)),
        p_mesh_face_indices: Some(&a.2),
        p_mesh_face_sizes: Some(&a.1),
        num_mesh_vertices: (a.0.len() / 3) as u32,
        num_mesh_faces: a.1.len() as u32,
    };
    let cut = dispatch_mesh_t {
        p_mesh_vertices: Some(vertex_array_t::Double(&b.0)),
        p_mesh_face_indices: Some(&b.2),
        p_mesh_face_sizes: Some(&b.1),
        num_mesh_vertices: (b.0.len() / 3) as u32,
        num_mesh_faces: b.1.len() as u32,
    };
    err = mcDispatch(ctx, MC_DISPATCH_VERTEX_ARRAY_DOUBLE | MC_DISPATCH_ENFORCE_GENERAL_POSITION | op, &src, &cut);
    let mut ncc: u32 = 0;
    if err == MC_NO_ERROR {
        mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_FRAGMENT, 0, None, Some(&mut ncc));
    }
    let mut nall: u32 = 0;
    if err == MC_NO_ERROR {
        mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, 0, None, Some(&mut nall));
    }
    if err == MC_NO_ERROR && nall > 0 {
        let mut ccs = vec![McConnectedComponent(MC_NULL_HANDLE); nall as usize];
        mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, nall, Some(&mut ccs), None);
        writeln!(out, "FR {nall}").unwrap();
        for &cc in ccs.iter() {
            let mut nb: McSize = 0;
            mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_DOUBLE, 0, None, Some(&mut nb));
            let mut vb = vec![0u8; nb / 8 * 8];
            mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_DOUBLE, nb, Some(&mut vb), None);
            let vs: Vec<f64> = vb.chunks(8).map(|c| f64::from_ne_bytes(c.try_into().unwrap())).collect();
            mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION, 0, None, Some(&mut nb));
            let mut tb = vec![0u8; nb / 4 * 4];
            mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION, nb, Some(&mut tb), None);
            let tris = u32s_of_bytes(&tb);
            let mut ty = [0u8; 4];
            mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_TYPE, 4, Some(&mut ty), None);
            let ty = u32::from_ne_bytes(ty);
            let mut pl = [0u8; 4];
            if ty == MC_CONNECTED_COMPONENT_TYPE_FRAGMENT || ty == MC_CONNECTED_COMPONENT_TYPE_PATCH {
                mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_PATCH_LOCATION, 4, Some(&mut pl), None);
            }
            let mut fl = [0u8; 4];
            if ty == MC_CONNECTED_COMPONENT_TYPE_FRAGMENT {
                mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_FRAGMENT_LOCATION, 4, Some(&mut fl), None);
            }
            writeln!(out, "FL {} {} {} {} {}", ty, u32::from_ne_bytes(fl), u32::from_ne_bytes(pl), vs.len(), tris.len()).unwrap();
            hashed(&mut out, "fr_vertices", |o| {
                for d in vs.iter() {
                    writeln!(o, "{}", hx(*d)).unwrap();
                }
            });
            hashed(&mut out, "fr_triangles", |o| dump_vec(o, "T", &tris));
            if c >= 200 {
                let qs = [MC_CONNECTED_COMPONENT_DATA_VERTEX_MAP, MC_CONNECTED_COMPONENT_DATA_FACE_MAP, MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION_MAP];
                let mut maps: [Vec<u32>; 3] = [Vec::new(), Vec::new(), Vec::new()];
                let mut rs = [0i32; 3];
                for q in 0..3 {
                    let mut mb: McSize = 0;
                    let mut r = mcGetConnectedComponentData(ctx, cc, qs[q], 0, None, Some(&mut mb));
                    if r == MC_NO_ERROR {
                        let mut buf = vec![0u8; mb / 4 * 4];
                        r = mcGetConnectedComponentData(ctx, cc, qs[q], mb, Some(&mut buf), None);
                        maps[q] = u32s_of_bytes(&buf);
                    }
                    rs[q] = r as i32;
                }
                writeln!(out, "FM {} {} {} {} {} {}", rs[0], rs[1], rs[2], maps[0].len(), maps[1].len(), maps[2].len()).unwrap();
                hashed(&mut out, "fr_maps", |o| {
                    dump_vec(o, "VM", &maps[0]);
                    dump_vec(o, "FM", &maps[1]);
                    dump_vec(o, "TM", &maps[2]);
                });
            }
        }
    }
    writeln!(out, "E {} {} {}", c, err as i32, ncc).unwrap();
    assert_eq!(mcReleaseContext(ctx), MC_NO_ERROR);
    out
}

#[test]
fn mcut_api_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/kernel_dispatch/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().filter(|l| !l.starts_with("NOTE: MCUT") && !l.starts_with("[mcut-kernel]")).collect();
    let contexts_before = mcut_min::frontend::context_count();
    let (mut cases, mut ok_cases, mut err_cases, mut components) = (0usize, 0usize, 0usize, 0usize);
    let mut i = 0usize;
    while i < lines.len() {
        if !lines[i].starts_with("C ") {
            i += 1;
            continue;
        }
        let c: u32 = lines[i].split(' ').nth(1).unwrap().parse().unwrap();
        let op: u32 = lines[i].split(' ').nth(2).unwrap().parse().unwrap();
        i += 1;
        if i >= lines.len() || !lines[i].starts_with("AM ") {
            continue;
        }
        let mut arrays: Vec<(Vec<f64>, Vec<u32>, Vec<u32>)> = Vec::new();
        for _ in 0..2 {
            let t: Vec<usize> = lines[i].split(' ').skip(1).map(|t| t.parse().unwrap()).collect();
            i += 1;
            let mut v = Vec::new();
            for _ in 0..t[1] {
                for x in lines[i].split(' ').skip(1) {
                    v.push(f64_of(x));
                }
                i += 1;
            }
            let sizes = u32s(lines[i], 2);
            i += 1;
            let idx = u32s(lines[i], 2);
            i += 1;
            arrays.push((v, sizes, idx));
        }
        // the pin's lines from "FR" (or "E" when there is none) through "E"
        let mut start = None;
        while !lines[i].starts_with("E ") {
            if lines[i].starts_with("FR ") && start.is_none() {
                start = Some(i);
            }
            i += 1;
        }
        let want: Vec<&str> = lines[start.unwrap_or(i)..=i].to_vec();
        let got_text = run_case(c, op, &arrays[0], &arrays[1]);
        let got: Vec<&str> = got_text.lines().collect();
        assert_eq!(got, want, "case {c}");
        cases += 1;
        components += got.iter().filter(|l| l.starts_with("FL ")).count();
        if lines[i].split(' ').nth(2) == Some("0") {
            ok_cases += 1;
        } else {
            err_cases += 1;
        }
        i += 1;
    }
    // every context released
    assert_eq!(mcut_min::frontend::context_count(), contexts_before);
    eprintln!("mcut_api_native_parity: {cases} cases through the entry points, {ok_cases} dispatched ({components} components queried), {err_cases} with the pin's failing McResult");
    assert_eq!(cases, 258);
}
