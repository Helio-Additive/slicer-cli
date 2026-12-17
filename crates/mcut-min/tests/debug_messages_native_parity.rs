//! mcut's debug calls against the libmcut.a the engine links: `mcDebugMessageCallback` (mcut.cpp
//! 82-108, frontend.cpp 55-76), `mcDebugMessageControl` (mcut.cpp 149-190, frontend.cpp 176-239),
//! `mcGetDebugMessageLog` (mcut.cpp 110-147, frontend.cpp 78-134) and every message
//! `context_t::dbg_cb` (frontend.h 803-843) passes on while `mcDispatch` and the
//! FACE_TRIANGULATION query run. tests/data/debug_messages/gen.cpp runs 480 cases through the
//! public API: contexts with flags 0 (MeshBoolean.cpp 656: nothing is reported) and with MC_DEBUG,
//! the callback set, not set (the internal log), null or on a null context, MeshBoolean.cpp's
//! control call (ALL, ERROR, MEDIUM, true), everything, and drawn calls with each source, type and
//! severity alone, refused values and disabling; mesh pairs that intersect, violate general
//! position, lie apart, or have defective arrays. The port makes the same calls through mcut-min's
//! entry points and must print the generator's lines: every McResult, every callback call (source,
//! type, id, severity, length, user parameter, text) in order, and every log read.
//!
//! The "OFF" lines list the `.off` files the library's kernel writes into the working directory
//! when `kernel_input.verbose` is set (a debug context whose type bitfield has bit 1, preproc.cpp
//! 1312; kernel.cpp 150-178 `dump_mesh`, hmesh.cpp 1246-1306 `write_off`), sorted by name, each
//! with its size and the FNV-1a hash of its bytes: the port's files (written into a temporary
//! working directory of this test) must have the same names and bytes.

use std::cell::RefCell;
use std::fmt::Write as _;
use std::io::Read;

use mcut_min::frontend::dispatch_mesh_t;
use mcut_min::mcut::*;
use mcut_min::preproc::vertex_array_t;

thread_local! {
    /// the lines of the running case (the callback has no other way to reach them)
    static OUT: RefCell<String> = const { RefCell::new(String::new()) };
}

fn pr(line: String) {
    OUT.with(|o| {
        let mut o = o.borrow_mut();
        o.push_str(&line);
        o.push('\n');
    });
}

/// gen.cpp `debug_output`
fn debug_output(source: McDebugSource, type_: McDebugType, id: u32, severity: McDebugSeverity, length: usize, message: &str, user_param: usize) {
    let text = message.replace('\n', "~");
    pr(format!("M {source} {type_} {id} {severity} {length} {user_param} {text}"));
}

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

fn fnv(bytes: &[u8]) -> u64 {
    let mut h: u64 = 1469598103934665603;
    for b in bytes {
        h = (h ^ *b as u64).wrapping_mul(1099511628211);
    }
    h
}

/// gen.cpp `list_off_files(true)`: the `.off` files of the working directory, sorted by name,
/// each printed with its size and hash and then removed
fn list_off_files() {
    let mut names: Vec<String> = Vec::new();
    for e in std::fs::read_dir(".").expect("the working directory").flatten() {
        let n = e.file_name().to_string_lossy().into_owned();
        if n.len() > 4 && n.ends_with(".off") {
            names.push(n);
        }
    }
    names.sort();
    for n in names {
        let bytes = std::fs::read(&n).expect("an .off file");
        pr(format!("OFF {n} {} {:016x}", bytes.len(), fnv(&bytes)));
        std::fs::remove_file(&n).expect("remove");
    }
}

/// gen.cpp `read_log`
#[allow(clippy::too_many_arguments)]
fn read_log(tag: &str, c: McContext, count: u32, buf_size: usize, arrays: u32, with_text: bool, with_fetched: bool) {
    let n = std::cmp::max(count as usize, 1) + 1;
    let mut sources: Vec<McDebugSource> = vec![0xA5A5A5A5; n];
    let mut types: Vec<McDebugType> = vec![0xA5A5A5A5; n];
    let mut severities: Vec<McDebugSeverity> = vec![0xA5A5A5A5; n];
    let mut lengths: Vec<McSize> = vec![0xA5A5; n];
    let mut text: Vec<u8> = vec![b'#'; buf_size + 64];
    let mut fetched: u32 = 7777;
    let r = mcGetDebugMessageLog(
        c,
        count,
        buf_size,
        if arrays & 1 != 0 { Some(&mut sources) } else { None },
        if arrays & 2 != 0 { Some(&mut types) } else { None },
        if arrays & 4 != 0 { Some(&mut severities) } else { None },
        if arrays & 8 != 0 { Some(&mut lengths) } else { None },
        if with_text { Some(&mut text) } else { None },
        if with_fetched { Some(&mut fetched) } else { None },
    );
    let mut line = format!("L {tag} {} {fetched} |", r as i32);
    let shown = std::cmp::min(n, (if fetched == 7777 { 0 } else { fetched as usize }) + 1);
    for s in &sources[..shown] {
        write!(line, " {s:x}").unwrap();
    }
    line.push_str(" |");
    for s in &types[..shown] {
        write!(line, " {s:x}").unwrap();
    }
    line.push_str(" |");
    for s in &severities[..shown] {
        write!(line, " {s:x}").unwrap();
    }
    line.push_str(" |");
    for s in &lengths[..shown] {
        write!(line, " {s:x}").unwrap();
    }
    let mut end = text.len();
    while end > 0 && text[end - 1] == b'#' {
        end -= 1;
    }
    let t = String::from_utf8_lossy(&text[..end]).replace('\n', "~");
    write!(line, " | {t}").unwrap();
    pr(line);
}

struct Control {
    source: McDebugSource,
    type_: McDebugType,
    severity: McDebugSeverity,
    enabled: bool,
}

/// gen.cpp `run_case` through the port's entry points
fn run_case(context_flags: McFlags, dispatch_flags: McFlags, callback_mode: u32, user_param: usize, controls: &[Control], a: &Mesh, b: &Mesh) -> String {
    OUT.with(|o| o.borrow_mut().clear());
    let mut ctx = McContext(MC_NULL_HANDLE);
    let err = mcCreateContext(Some(&mut ctx), context_flags);
    assert_eq!(err, MC_NO_ERROR);
    match callback_mode {
        1 => pr(format!("CB {}", mcDebugMessageCallback(ctx, Some(debug_output), user_param) as i32)),
        2 => pr(format!("CB {}", mcDebugMessageCallback(ctx, None, user_param) as i32)),
        3 => pr(format!("CB {}", mcDebugMessageCallback(McContext(MC_NULL_HANDLE), Some(debug_output), user_param) as i32)),
        _ => {}
    }
    for k in controls {
        pr(format!("CT {}", mcDebugMessageControl(ctx, k.source, k.type_, k.severity, k.enabled) as i32));
    }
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
    let err = mcDispatch(ctx, dispatch_flags, &src, &cut);
    let mut ncc: u32 = 0;
    if err == MC_NO_ERROR {
        mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, 0, None, Some(&mut ncc));
    }
    pr(format!("E {} {ncc}", err as i32));
    list_off_files();
    let mut ccs = vec![McConnectedComponent(MC_NULL_HANDLE); ncc as usize];
    if ncc > 0 {
        mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, ncc, Some(&mut ccs), None);
    }
    for (k, &cc) in ccs.iter().enumerate() {
        let mut nb: McSize = 0;
        let mut r = mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION, 0, None, Some(&mut nb));
        let mut tri = vec![0xA5u8; std::cmp::max(1, nb / 4) * 4];
        if r == MC_NO_ERROR {
            r = mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION, nb, Some(&mut tri), None);
        }
        pr(format!("T {k} {} {nb} {:016x}", r as i32, fnv(&tri)));
    }
    // the internal log, read in several ways (the first read reports itself through dbg_cb)
    read_log("null", ctx, 4, 100, 15, false, true);
    read_log("all", ctx, 1000, 1 << 16, 15, true, true);
    read_log("two", ctx, 2, 1 << 16, 8, true, true);
    read_log("small", ctx, 1000, 30, 15, true, true);
    read_log("types", ctx, 3, 1 << 16, 2, true, true);
    read_log("zero", ctx, 0, 100, 15, true, true);
    read_log("nobuf", ctx, 4, 0, 15, true, true);
    read_log("nofetch", ctx, 4, 100, 15, true, false);
    read_log("nullctx", McContext(MC_NULL_HANDLE), 4, 100, 15, true, true);
    pr(format!("R {}", mcReleaseContext(ctx) as i32));
    read_log("deadctx", ctx, 4, 100, 15, true, true);
    pr(format!("CT {}", mcDebugMessageControl(ctx, MC_DEBUG_SOURCE_ALL, MC_DEBUG_TYPE_ALL, MC_DEBUG_SEVERITY_ALL, true) as i32));
    pr(format!("CB {}", mcDebugMessageCallback(ctx, Some(debug_output), 0) as i32));
    OUT.with(|o| o.borrow().clone())
}

#[test]
fn debug_messages_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/debug_messages/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().collect();
    // the kernel's .off files go to the working directory: a directory of this test's own
    let work_dir = std::env::temp_dir().join(format!("mcut_min_debug_messages_{}", std::process::id()));
    std::fs::create_dir_all(&work_dir).expect("a working directory");
    let start_dir = std::env::current_dir().expect("the current directory");
    std::env::set_current_dir(&work_dir).expect("enter the working directory");
    let mut i = 0;
    let (mut cases, mut crashed, mut messages, mut logged, mut off_lines) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let (mut plain_contexts, mut plain_messages, mut meshboolean_control_messages) = (0usize, 0usize, 0usize);
    let mut kinds: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    while i < lines.len() {
        let t: Vec<&str> = lines[i].split(' ').collect();
        if t[0] == "X" {
            // the library crashed on this case: nothing to compare
            crashed += 1;
            i += 1;
            continue;
        }
        assert_eq!(t[0], "C", "line {i}: {}", lines[i]);
        let c: usize = t[1].parse().unwrap();
        let context_flags: McFlags = t[2].parse().unwrap();
        let dispatch_flags: McFlags = t[3].parse().unwrap();
        let callback_mode: u32 = t[4].parse().unwrap();
        let user_param: usize = t[5].parse().unwrap();
        i += 1;
        let a = read_mesh(&lines, &mut i);
        let b = read_mesh(&lines, &mut i);
        let mut controls: Vec<Control> = Vec::new();
        while lines[i] != "B" {
            let t: Vec<&str> = lines[i].split(' ').collect();
            assert_eq!(t[0], "PC", "line {i}");
            controls.push(Control { source: t[1].parse().unwrap(), type_: t[2].parse().unwrap(), severity: t[3].parse().unwrap(), enabled: t[4] == "1" });
            i += 1;
        }
        i += 1;
        let end_line = format!("D {c}");
        let mut want: Vec<&str> = Vec::new();
        while lines[i] != end_line {
            off_lines += lines[i].starts_with("OFF ") as usize;
            want.push(lines[i]);
            i += 1;
        }
        i += 1;
        let got = run_case(context_flags, dispatch_flags, callback_mode, user_param, &controls, &a, &b);
        let got: Vec<&str> = got.lines().collect();
        for (k, (w, g)) in want.iter().zip(got.iter()).enumerate() {
            assert_eq!(w, g, "case {c} line {k}");
        }
        assert_eq!(want.len(), got.len(), "case {c}: number of lines");
        let case_messages = got.iter().filter(|l| l.starts_with("M ")).count();
        messages += case_messages;
        for l in got.iter().filter(|l| l.starts_with("M ")) {
            let text = l.splitn(8, ' ').nth(7).unwrap();
            let kind: String = text.chars().map(|ch| if ch.is_ascii_digit() { '#' } else { ch }).collect();
            kinds.insert(kind);
        }
        if let Some(all) = got.iter().find(|l| l.starts_with("L all ")) {
            logged += all.split(' ').nth(3).unwrap().parse::<usize>().unwrap();
        }
        if context_flags == 0 {
            plain_contexts += 1;
            plain_messages += case_messages;
        } else if callback_mode == 1 && controls.len() == 1 && controls[0].type_ == MC_DEBUG_TYPE_ERROR && controls[0].severity == MC_DEBUG_SEVERITY_MEDIUM {
            meshboolean_control_messages += case_messages;
        }
        cases += 1;
    }
    std::env::set_current_dir(&start_dir).expect("leave the working directory");
    std::fs::remove_dir_all(&work_dir).expect("remove the working directory");
    assert_eq!(mcut_min::frontend::context_count(), 0, "every context released");
    assert!(off_lines >= 990, "{off_lines} .off files");
    // a context created with flags 0, as MeshBoolean.cpp's, reports nothing
    assert_eq!(plain_messages, 0);
    assert!(cases >= 470 && messages >= 900 && logged >= 300 && kinds.len() >= 20, "{cases} cases, {messages} messages, {logged} logged, {} kinds", kinds.len());
    eprintln!(
        "debug_messages_native_parity: {cases} cases equal ({crashed} library crashes not run), {messages} callback messages of {} kinds, {logged} messages read from the internal log; {plain_contexts} contexts with flags 0 reported nothing; MeshBoolean.cpp's control call on a debug context passed {meshboolean_control_messages} messages; {off_lines} .off files of the verbose kernel equal (names and bytes)",
        kinds.len()
    );
}
