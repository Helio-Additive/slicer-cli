//! mcut's `client_input_arrays_to_hmesh`, `is_coplanar`, `check_input_mesh` (preproc.cpp) and
//! `find_connected_components` (kernel.cpp) against the libmcut.a the engine links, on the input
//! arrays of tests/data/preproc/gen.cpp: the result, the box diagonal, the whole half-edge mesh and,
//! for a mesh that converted, the check, each face's coplanarity and the components.

use std::io::Read;

use mcut_min::hmesh::*;
use mcut_min::kernel::find_connected_components;
use mcut_min::preproc::*;

fn dump(m: &hmesh_t) -> Vec<String> {
    let (vs, es, hs, fs) = m.raw_state();
    let mut out = vec![format!("S {} {} {} {}", vs.len(), es.len(), hs.len(), fs.len())];
    for v in vs {
        let mut s = format!("SV {:x} {:x} {:x} {}", v.p[0].to_bits(), v.p[1].to_bits(), v.p[2].to_bits(), v.m_halfedges.len());
        for h in &v.m_halfedges {
            s += &format!(" {}", h.0);
        }
        out.push(s);
    }
    for h in hs {
        out.push(format!("SH {} {} {} {} {} {}", h.t.0, h.f.0, h.o.0, h.n.0, h.p.0, h.e.0));
    }
    for f in fs {
        let mut s = format!("SF {}", f.m_halfedges.len());
        for h in &f.m_halfedges {
            s += &format!(" {}", h.0);
        }
        out.push(s);
    }
    out
}

fn nums<T: std::str::FromStr>(line: &str) -> Vec<T>
where
    T::Err: std::fmt::Debug,
{
    line.split(' ').skip(1).filter(|s| !s.is_empty()).map(|s| s.parse::<T>().unwrap()).collect()
}

#[test]
fn preproc_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/preproc/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().collect();

    let (mut cases, mut converted, mut checked_ok, mut multi_cc) = (0usize, 0usize, 0usize, 0usize);
    let mut li = 0usize;
    while li < lines.len() {
        let c: Vec<&str> = lines[li].split(' ').collect();
        assert_eq!(c[0], "C", "line {li}");
        let (nv, nf): (u32, u32) = (c[2].parse().unwrap(), c[3].parse().unwrap());
        let (use_sizes, use_float, perturb) = (c[4] == "1", c[5] == "1", c[6] == "1");
        li += 1;
        let vtok: Vec<&str> = lines[li].split(' ').skip(1).filter(|s| !s.is_empty()).collect();
        li += 1;
        let idx: Vec<u32> = nums(lines[li]);
        li += 1;
        let sizes: Vec<u32> = nums(lines[li]);
        li += 1;
        let mut pert = [0.0f64; 3];
        if perturb {
            let p: Vec<&str> = lines[li].split(' ').collect();
            for k in 0..3 {
                pert[k] = f64::from_bits(u64::from_str_radix(p[1 + k], 16).unwrap());
            }
            li += 1;
        }
        let vf: Vec<f32> = if use_float { vtok.iter().map(|s| f32::from_bits(u32::from_str_radix(s, 16).unwrap())).collect() } else { Vec::new() };
        let vd: Vec<f64> = if use_float { Vec::new() } else { vtok.iter().map(|s| f64::from_bits(u64::from_str_radix(s, 16).unwrap())).collect() };

        let mut m = hmesh_t::new();
        let mut diag = -1.0f64;
        // the generator's context is created with flags 0: no debug message
        let mut ctx = mcut_min::frontend::context_debug_t::new(0);
        let flags = if use_float { MC_DISPATCH_VERTEX_ARRAY_FLOAT } else { MC_DISPATCH_VERTEX_ARRAY_DOUBLE };
        let va = if use_float { vertex_array_t::Float(&vf) } else { vertex_array_t::Double(&vd) };
        let ok = client_input_arrays_to_hmesh(&mut ctx, flags, &mut m, &mut diag, va, &idx, if use_sizes { Some(&sizes) } else { None }, nv, nf, if perturb { Some(&pert) } else { None });
        assert_eq!(format!("R {} {:x}", ok as i32, diag.to_bits()), lines[li], "case {cases}");
        li += 1;
        for (j, want) in dump(&m).iter().enumerate() {
            assert_eq!(want.as_str(), lines[li], "case {cases} mesh line {j}");
            li += 1;
        }
        if ok {
            converted += 1;
            let chk = check_input_mesh(&mut ctx, &m);
            let mut s = format!("K {}", chk as i32);
            let mut f = m.faces_begin(true);
            while f != m.faces_end() {
                let mut fv = 0;
                let cpl = is_coplanar(&m, f.deref(), &mut fv);
                s += &format!(" {}:{}", cpl as i32, fv);
                f.inc();
            }
            assert_eq!(s, lines[li], "case {cases}");
            li += 1;
            if chk {
                checked_ok += 1;
            }
            let (mut fccmap, mut vc, mut fc) = (Vec::new(), Vec::new(), Vec::new());
            let n = find_connected_components(&mut fccmap, &m, &mut vc, &mut fc);
            if n > 1 {
                multi_cc += 1;
            }
            let mut s = format!("N {} |", n);
            for x in &fccmap {
                s += &format!(" {}", x);
            }
            s += " |";
            for x in &vc {
                s += &format!(" {}", x);
            }
            s += " |";
            for x in &fc {
                s += &format!(" {}", x);
            }
            assert_eq!(s, lines[li], "case {cases}");
            li += 1;
        }
        cases += 1;
    }
    eprintln!("preproc_native_parity: {cases} cases ({converted} converted, {checked_ok} passed check_input_mesh, {multi_cc} with several components), all equal");
    assert_eq!(cases, 700);
}
