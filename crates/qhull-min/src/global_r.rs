//! global_r.c (qhull 2020.2): `qh_option`, which records an option and its value in qh.qhull_options.
use crate::libqhull_r::{QhT, RealT};

/// `qh_OPTIONline` (user_r.h 93): max length of an option line 'FO'.
pub const QH_OPTIONLINE: i32 = 80;
/// `sizeof(qh->qhull_options)`
pub const QHULL_OPTIONS_SIZE: usize = 512;

/// C's `printf("%W.Pg", v)` (no flags): P significant digits, the shorter of %e and %f, trailing zeros removed,
/// right-aligned in W characters; the decimal conversion correctly rounded, as the C library does.
pub fn c_format_g(v: RealT, width: usize, precision: usize) -> String {
    let p = if precision == 0 { 1 } else { precision };
    let body = if v.is_nan() {
        if v.is_sign_negative() { "-nan".to_string() } else { "nan".to_string() }
    } else if v.is_infinite() {
        if v < 0.0 { "-inf".to_string() } else { "inf".to_string() }
    } else if v == 0.0 {
        if v.is_sign_negative() { "-0".to_string() } else { "0".to_string() }
    } else {
        // the exponent X of the value rounded to P significant digits
        let e = format!("{:.*e}", p - 1, v);
        let (mant, exp) = e.split_once('e').expect("exponent");
        let x: i32 = exp.parse().expect("exponent");
        // The C library's (macOS, gdtoa) %g keeps the trailing zeros of a value exactly half-way between two P-digit
        // decimals that rounds down to the even one ("%2.2g" of 105 is "1.0e+02"; of 195, "2e+02").
        let keep = exact_tie_rounded_down(v, p);
        let strip = |s: &str| if keep { s.to_string() } else { strip_zeros(s) };
        if x < -4 || x >= p as i32 {
            let mant = strip(mant);
            let sign = if x < 0 { '-' } else { '+' };
            format!("{mant}e{sign}{:02}", x.abs())
        } else {
            strip(&format!("{:.*}", (p as i32 - 1 - x) as usize, v))
        }
    };
    if body.len() < width {
        format!("{}{}", " ".repeat(width - body.len()), body)
    } else {
        body
    }
}

/// Whether |v|'s exact decimal expansion has, after its first P significant digits, a 5 and then only zeros, with
/// the P-th digit even (so that round-half-even keeps it).
fn exact_tie_rounded_down(v: RealT, p: usize) -> bool {
    let exact = format!("{:.1100e}", v.abs()); // the exact expansion of a double fits in 1100 digits
    let (mant, _) = exact.split_once('e').expect("exponent");
    let digits: Vec<u8> = mant.bytes().filter(|b| b.is_ascii_digit()).collect();
    if digits.len() <= p || digits[p] != b'5' || digits[p + 1..].iter().any(|&d| d != b'0') {
        return false;
    }
    (digits[p - 1] - b'0') % 2 == 0
}

fn strip_zeros(s: &str) -> String {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s.to_string()
    }
}

/// `qh_option(qh, option, i, r)` (global_r.c 2225-2253): appends "  option", the int and the real (%2.2g) to
/// qh.qhull_options, starting a new line past qh_OPTIONline, truncated to the buffer.
pub fn qh_option(qh: &mut QhT, option: &str, i: Option<i32>, r: Option<RealT>) {
    if option.len() > 200 - 30 - 30 {
        panic!(
            "qhull internal error (qh_option): option ({} chars) has more than {} chars.  May overflow temporary buffer.  Option '{option}'",
            option.len(),
            200 - 30 - 30
        );
    }
    let mut buf = format!("  {option}");
    if let Some(i) = i {
        buf += &format!(" {i}");
    }
    if let Some(r) = r {
        buf += &format!(" {}", c_format_g(r, 2, 2));
    }
    let buflen = buf.len() as i32;
    qh.qhull_optionlen += buflen;
    let mut remainder = (QHULL_OPTIONS_SIZE - qh.qhull_options.len()) as i32 - 1;
    if remainder < 0 {
        remainder = 0;
    }
    if qh.qhull_optionlen >= QH_OPTIONLINE && remainder > 0 {
        qh.qhull_options.push('\n'); // strncat(qh->qhull_options, "\n", remainder)
        remainder -= 1;
        qh.qhull_optionlen = buflen;
    }
    // trace1 1058 when buflen > remainder: "option would overflow qh.qhull_options. Truncated"
    let take = (remainder.max(0) as usize).min(buf.len());
    qh.qhull_options.push_str(&buf[..take]);
}

/// `qh_initqhull_buffers(qh)` (global_r.c): qh.TEMPsize, the sets qh.other_points, qh.del_vertices and
/// qh.coplanarfacetset, qh.NEARzero, the thresholds and bounds, and the scratch rows (allocated where they are used
/// here).
pub fn qh_initqhull_buffers(qh: &mut QhT) {
    use crate::libqhull_r::REAL_MAX;
    qh.TEMPsize = (qh.qhmem.LASTsize - crate::qset_r::SIZEOF_SET_T) / crate::qset_r::SETELEMSIZE;
    if qh.TEMPsize <= 0 || qh.TEMPsize > qh.qhmem.LASTsize {
        qh.TEMPsize = 8; // e.g., if qh_NOmem
    }
    let t = qh.TEMPsize;
    qh.other_points = Some(crate::qset_r::qh_setnew(&mut qh.qhmem, t));
    qh.del_vertices = Some(crate::qset_r::qh_setnew(&mut qh.qhmem, t));
    qh.coplanarfacetset = Some(crate::qset_r::qh_setnew(&mut qh.qhmem, t));
    qh.NEARzero = vec![0.0; qh.hull_dim as usize];
    let n = qh.input_dim as usize + 1;
    qh.lower_threshold = vec![-REAL_MAX; n];
    qh.upper_threshold = vec![REAL_MAX; n];
    qh.lower_bound = vec![-REAL_MAX; n];
    qh.upper_bound = vec![REAL_MAX; n];
    // gm_matrix, gm_row: scratch rows, allocated by the functions that use them
}

/// `qh_freebuild(qh, allmem)` (global_r.c 339-426): frees the merge sets, the hash table and the temporary sets, and
/// with allmem deletes every vertex, ridge and facet (the list sentinels too); without it frees the long sets only.
/// qh.VERTEXneighbors and qh.GOODclosest cleared, qh.interior_point freed.
pub fn qh_freebuild(qh: &mut QhT, allmem: bool) {
    // free qhT global sets first, includes references from qh_buildhull (the merges themselves: qh_memfree)
    qh.facet_mergeset = None; // temp set freed by qh_settempfree_all
    qh.degen_mergeset = None;
    qh.vertex_mergeset = None;
    let mut ht = qh.hash_table.take();
    crate::qset_r::qh_setfree(&mut qh.qhmem, &mut ht);
    qh.qhmem.tempstack = None; // qh_settempfree_all
    if let Some(dv) = qh.del_vertices.as_mut() {
        crate::qset_r::qh_settruncate(dv, 0);
    }
    if allmem {
        loop {
            let vertex = qh.vertex_list;
            if vertex == 0 {
                break;
            }
            if qh.vertices[vertex].next != 0 {
                crate::poly2_r::qh_delvertex(qh, vertex);
            } else {
                // sentinel: qh_memfree
                qh.newvertex_list = 0;
                qh.vertex_list = 0;
                break;
            }
        }
    } else if qh.VERTEXneighbors {
        let mut vertex = qh.vertex_list;
        while vertex != 0 && qh.vertices[vertex].next != 0 {
            let mut nb = qh.vertices[vertex].neighbors.take();
            setfreelong(qh, &mut nb);
            qh.vertices[vertex].neighbors = nb;
            vertex = qh.vertices[vertex].next;
        }
    }
    qh.VERTEXneighbors = false;
    qh.GOODclosest = 0;
    if allmem {
        let mut facet = qh.facet_list;
        while facet != 0 && qh.facets[facet].next != 0 {
            for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
                qh.ridges[ridge].seen = false;
            }
            facet = qh.facets[facet].next;
        }
        loop {
            let facet = qh.facet_list;
            if facet == 0 {
                break;
            }
            if !qh.facets[facet].newfacet || !qh.NEWtentative || crate::qset_r::qh_setsize(qh.facets[facet].ridges.as_ref()) > 1 {
                // skip tentative horizon ridges
                for ridge in qh.facets[facet].ridges.as_ref().map(|s| s.elements()).unwrap_or_default() {
                    if qh.ridges[ridge].seen {
                        crate::poly2_r::qh_delridge(qh, ridge);
                    } else {
                        qh.ridges[ridge].seen = true;
                    }
                }
            }
            let f = &mut qh.facets[facet];
            let mut sets = [f.outsideset.take(), f.coplanarset.take(), f.neighbors.take(), f.ridges.take(), f.vertices.take()];
            for s in sets.iter_mut() {
                crate::qset_r::qh_setfree(&mut qh.qhmem, s);
            }
            if qh.facets[facet].next != 0 {
                crate::poly_r::qh_delfacet(qh, facet);
            } else {
                // sentinel: qh_memfree
                qh.visible_list = 0;
                qh.newfacet_list = 0;
                qh.facet_list = 0;
            }
        }
    } else {
        let mut newsize = 0;
        let freeall = crate::qset_r::qh_setlarger_quick(&qh.qhmem, qh.hull_dim + 1, &mut newsize) == 0;
        let mut facet = qh.facet_list;
        while facet != 0 && qh.facets[facet].next != 0 {
            let mut os = qh.facets[facet].outsideset.take();
            setfreelong(qh, &mut os);
            qh.facets[facet].outsideset = os;
            let mut cs = qh.facets[facet].coplanarset.take();
            setfreelong(qh, &mut cs);
            qh.facets[facet].coplanarset = cs;
            if !qh.facets[facet].simplicial || freeall {
                for which in 0..3 {
                    let mut st = match which {
                        0 => qh.facets[facet].neighbors.take(),
                        1 => qh.facets[facet].ridges.take(),
                        _ => qh.facets[facet].vertices.take(),
                    };
                    setfreelong(qh, &mut st);
                    match which {
                        0 => qh.facets[facet].neighbors = st,
                        1 => qh.facets[facet].ridges = st,
                        _ => qh.facets[facet].vertices = st,
                    }
                }
            }
            facet = qh.facets[facet].next;
        }
    }
    // qh internal constants
    qh.interior_point = Vec::new();
}

/// `qh_setfreelong(qh, setp)` (qset_r.c): frees *setp (to NULL) if it is longer than the quick memory's last size.
fn setfreelong(qh: &mut QhT, setp: &mut Option<crate::qset_r::SetT>) {
    if let Some(set) = setp.as_ref() {
        let size = 16 + set.maxsize * 8; // sizeof(setT) + maxsize * SETelemsize
        if size > qh.qhmem.LASTsize {
            crate::qset_r::qh_setfree(&mut qh.qhmem, setp);
        }
    }
}

/// `qh_MEMalign` (user_r.h 641): `fmax_(sizeof(realT), sizeof(void *))`.
pub const QH_MEMALIGN: i32 = 8;
/// `qh_MEMbufsize` (user_r.h 651): size of additional memory buffers.
pub const QH_MEMBUFSIZE: i32 = 0x10000;
/// `qh_MEMinitbuf` (user_r.h 661): size of initial memory buffer.
pub const QH_MEMINITBUF: i32 = 0x20000;
/// `sizeof(vertexT)`, `sizeof(ridgeT)`, `sizeof(mergeT)`, `sizeof(facetT)` of qhull 2020.2 in a 64-bit build (the
/// quick-allocation sizes qh_initqhull_mem registers; the generators print them).
pub const SIZEOF_VERTEX_T: i32 = 48;
pub const SIZEOF_RIDGE_T: i32 = 32;
pub const SIZEOF_MERGE_T: i32 = 72;
pub const SIZEOF_FACET_T: i32 = 120;
/// `qh_DIMmergeVertex` (user_r.h 692): max dimension for vertex merging.
pub const QH_DIMMERGEVERTEX: i32 = 6;
/// `qh_POINTSmax` (user_r.h 196).
pub const QH_POINTSMAX: i32 = i32::MAX - 16;
/// `qh_DEFAULTbox` (user_r.h 527): default box size for 'Qbb' / 'QbB'.
pub const QH_DEFAULTBOX: RealT = 0.5;
/// `qh_HASHfactor` (user_r.h 430).
pub const QH_HASHFACTOR: i32 = 2;

fn is_space(c: u8) -> bool {
    // C isspace in the "C" locale
    matches!(c, b' ' | b'\t' | b'\n' | b'\x0b' | b'\x0c' | b'\r')
}

/// `qh_appendprint(qh, format)` (global_r.c 51-62): appends an output format to qh.PRINTout once.
pub fn qh_appendprint(qh: &mut QhT, format: i32) {
    const QH_PRINTQHULL: i32 = 22; // qh_PRINTqhull (libqhull_r.h 158)
    for i in 0..crate::libqhull_r::QH_PRINTEND {
        if qh.PRINTout[i] == format && format != QH_PRINTQHULL {
            break;
        }
        if qh.PRINTout[i] == 0 {
            qh.PRINTout[i] = format;
            break;
        }
    }
}

/// `qh_skipfilename(qh, filename)` (io_r.c 4026-4053): skips white space, then a quoted or a plain file name;
/// a missing name or quote is qh_errexit(qh_ERRinput).
pub fn qh_skipfilename(qh: &mut QhT, b: &[u8], filename: usize) -> Result<usize, crate::libqhull_r::QhRestart> {
    let at = |i: usize| -> u8 { b.get(i).copied().unwrap_or(0) };
    let mut s = filename;
    while at(s) != 0 && is_space(at(s)) {
        s += 1;
    }
    let c = at(s);
    s += 1;
    if c == 0 {
        // QH6204 "qhull input error: filename expected, none found."
        return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRINPUT));
    }
    if c == b'\'' || c == b'"' {
        while at(s) != c || at(s - 1) == b'\\' {
            if at(s) == 0 {
                // QH6203 "qhull input error: missing quote after filename -- %s"
                return Err(crate::libqhull_r::qh_errexit(qh, crate::libqhull_r::QH_ERRINPUT));
            }
            s += 1;
        }
        s += 1;
    } else {
        while at(s) != 0 && !is_space(at(s)) {
            s += 1;
        }
    }
    Ok(s)
}

/// `qh_checkflags(qh, command, hiddenflags)` (global_r.c 78-158): an option of `command` (after the program name)
/// listed in `hiddenflags` (" Fd TI " for Qhull.cpp) is an input error.
pub fn qh_checkflags(qh: &mut QhT, command: &str, hiddenflags: &str) -> Result<(), crate::libqhull_r::QhRestart> {
    use crate::libqhull_r::{qh_errexit, QH_ERRINPUT, QH_ERRQHULL};
    let b = command.as_bytes();
    let at = |i: usize| -> u8 { b.get(i).copied().unwrap_or(0) };
    if !hiddenflags.starts_with(' ') || !hiddenflags.ends_with(' ') {
        return Err(qh_errexit(qh, QH_ERRQHULL)); // QH6026
    }
    if hiddenflags.contains([',', '\n', '\r', '\t']) {
        return Err(qh_errexit(qh, QH_ERRQHULL)); // QH6027
    }
    let mut waserr = false;
    let mut s = 0usize;
    while at(s) != 0 && !is_space(at(s)) {
        s += 1; // skip program name
    }
    while at(s) != 0 {
        while at(s) != 0 && is_space(at(s)) {
            s += 1;
        }
        if at(s) == b'-' {
            s += 1;
        }
        if at(s) == 0 {
            break;
        }
        let key = at(s);
        s += 1;
        let mut chkerr = false;
        if key == b'T' && (at(s) == b'I' || at(s) == b'O') {
            // TI or TO 'file name'
            s = qh_skipfilename(qh, b, s + 1)?;
            continue;
        }
        let chkkey = format!(" {} ", key as char);
        if hiddenflags.contains(&chkkey) {
            chkerr = true;
        } else if key.is_ascii_uppercase() {
            let mut opt;
            let mut prevopt = b' ';
            while !chkerr && at(s) != 0 && !is_space(at(s)) {
                opt = at(s);
                s += 1;
                if opt.is_ascii_alphabetic() {
                    if hiddenflags.contains(&format!(" {}{} ", key as char, opt as char)) {
                        chkerr = true;
                    }
                    if prevopt != b' ' && hiddenflags.contains(&format!(" {}{}{} ", key as char, prevopt as char, opt as char)) {
                        chkerr = true;
                    }
                } else if key == b'Q' && opt.is_ascii_digit() && prevopt != b'b' && (prevopt == b' ' || prevopt.is_ascii_lowercase()) {
                    if at(s).is_ascii_digit() {
                        // Q12
                        let two = format!(" {}{}{} ", key as char, opt as char, at(s) as char);
                        s += 1;
                        if hiddenflags.contains(&two) {
                            chkerr = true;
                        }
                    } else if hiddenflags.contains(&format!(" {}{} ", key as char, opt as char)) {
                        chkerr = true;
                    }
                } else {
                    let (_, t) = crate::random_r::qh_strtod(b, s - 1);
                    if s < t {
                        s = t;
                    }
                }
                prevopt = opt;
            }
        }
        if chkerr {
            // QH6029 "qhull option error: option %s is not used with this program."
            waserr = true;
        }
    }
    if waserr {
        return Err(qh_errexit(qh, QH_ERRINPUT));
    }
    Ok(())
}

/// `qh_initqhull_start2(qh, infile, outfile, errfile)` (global_r.c 1961-2017): every field of qhT but the memory
/// and the statistics zeroed, then the defaults; a random run id from the time (it only goes into
/// qh.qhull_options as "run-id"; qh_initqhull_globals reseeds the generator).
pub fn qh_initqhull_start2(qh: &mut QhT) {
    use crate::libqhull_r::{QH_IDNONE, QH_IDUNKNOWN, REAL_MAX, REAL_MIN};
    // qh_CPUclock; memset((char *)qh, 0, sizeof(qhT)-sizeof(qhmemT)-sizeof(qhstatT))
    let qhmem = std::mem::replace(&mut qh.qhmem, crate::mem_r::qh_meminit());
    *qh = QhT::qh_zero();
    qh.qhmem = qhmem;
    qh.NOerrexit = true;
    qh.DROPdim = -1;
    qh.furthest_id = QH_IDUNKNOWN;
    qh.JOGGLEmax = REAL_MAX;
    qh.KEEPminArea = REAL_MAX;
    qh.last_low = REAL_MAX;
    qh.last_high = REAL_MAX;
    qh.last_newhigh = REAL_MAX;
    qh.last_random = 1; // reentrant only
    qh.lastcpu = 0.0;
    qh.max_outside = 0.0;
    qh.max_vertex = 0.0;
    qh.MAXabs_coord = 0.0;
    qh.MAXsumcoord = 0.0;
    qh.MAXwidth = -REAL_MAX;
    qh.MERGEindependent = true;
    qh.MINdenom_1 = if 1.0 / REAL_MAX < REAL_MIN { REAL_MIN } else { 1.0 / REAL_MAX }; // fmax_
    qh.MINoutside = 0.0;
    qh.MINvisible = REAL_MAX;
    qh.MAXcoplanar = REAL_MAX;
    qh.outside_err = REAL_MAX;
    qh.premerge_centrum = 0.0;
    qh.premerge_cos = REAL_MAX;
    qh.PRINTprecision = true;
    qh.PRINTradius = 0.0;
    qh.postmerge_cos = REAL_MAX;
    qh.postmerge_centrum = 0.0;
    qh.ROTATErandom = i32::MIN;
    qh.MERGEvertices = true;
    qh.totarea = 0.0;
    qh.totvol = 0.0;
    qh.TRACEdist = REAL_MAX;
    qh.TRACEpoint = QH_IDNONE; // recompile to trace a point, or use 'TPn'
    qh.tracefacet_id = u32::MAX;
    qh.traceridge_id = u32::MAX;
    qh.tracevertex_id = u32::MAX;
    let seed = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs() as i32).unwrap_or(0); // (int)time(&timedata)
    crate::random_r::qh_srand(qh, seed); // qh_RANDOMseed_
    qh.run_id = crate::random_r::qh_rand(qh); // qh_RANDOMint
    if qh.run_id == 0 {
        qh.run_id += 1; // guarantee non-zero
    }
    let run_id = qh.run_id;
    qh_option(qh, "run-id", Some(run_id), None);
    qh.qhull.push_str("qhull");
}

/// `qh_initflags(qh, command)` (global_r.c 611-1517): reads the options of `command` after the program name
/// ("qhull Qt" for the engine): the output formats 'd' 'f' 'i' 'm' 'n' 'o' 'p' 's' 'v', the precision options
/// 'A' 'C' 'E' 'R' 'V' 'U' 'W' and every 'Q' option; a warning makes it an input error unless 'Qw'.
/// NOT PORTED (a panic names the option): the sub-menus 'F' (formats), 'G' (Geomview), 'P' (print) and 'T'
/// (trace), and 'H' (halfspace intersection, with its feasible point): output and tracing only, and none is
/// passed by libslic3r (TriangleMesh.cpp 1751 / 1758 pass "Qt").
pub fn qh_initflags(qh: &mut QhT, command: &str) -> Result<(), crate::libqhull_r::QhRestart> {
    use crate::libqhull_r::{qh_errexit, QH_ERRINPUT, REAL_MAX};
    use crate::random_r::{qh_strtod, qh_strtol};
    if qh.NOerrexit {
        panic!("qhull internal error (qh_initflags): qh.NOerrexit was not cleared before calling qh_initflags().  It should be cleared after setjmp().  Exit qhull.");
    }
    // command is not &qh->qhull_command[0]: copied into qh.qhull_command (sizeof 256), program name skipped
    let mut cmd = command.to_string();
    cmd.truncate(255);
    qh.qhull_command = cmd.clone();
    let b = cmd.as_bytes();
    let at = |i: usize| -> u8 { b.get(i).copied().unwrap_or(0) };
    let mut s = 0usize;
    let mut lastwarning: Option<usize> = None;
    while at(s) != 0 && !is_space(at(s)) {
        s += 1; // skip program name
    }
    let print = |qh: &mut QhT, name: &str, format: i32| {
        qh_option(qh, name, None, None);
        qh_appendprint(qh, format);
    };
    while at(s) != 0 {
        while at(s) != 0 && is_space(at(s)) {
            s += 1;
        }
        if at(s) == b'-' {
            s += 1;
        }
        if at(s) == 0 {
            break;
        }
        let prev_s = s;
        let c = at(s);
        s += 1;
        match c {
            b'd' => {
                qh_option(qh, "delaunay", None, None);
                qh.DELAUNAY = true;
            }
            b'f' => print(qh, "facets", 5),          // qh_PRINTfacets
            b'i' => print(qh, "incidence", 14),      // qh_PRINTincidences
            b'm' => print(qh, "mathematica", 15),    // qh_PRINTmathematica
            b'n' => print(qh, "normals", 11),        // qh_PRINTnormals
            b'o' => print(qh, "offFile", 17),        // qh_PRINToff
            b'p' => print(qh, "points", 21),         // qh_PRINTpoints
            b's' => {
                qh_option(qh, "summary", None, None);
                qh.PRINTsummary = true;
            }
            b'v' => {
                qh_option(qh, "voronoi", None, None);
                qh.VORONOI = true;
                qh.DELAUNAY = true;
            }
            b'A' => {
                if !at(s).is_ascii_digit() && at(s) != b'.' && at(s) != b'-' {
                    lastwarning = Some(s - 1); // QH7002
                } else if at(s) == b'-' {
                    let (r, e) = qh_strtod(b, s);
                    s = e;
                    qh.premerge_cos = -r;
                    let v = qh.premerge_cos;
                    qh_option(qh, "Angle-premerge-", None, Some(v));
                    qh.PREmerge = true;
                    qh.MERGING = true;
                } else {
                    let (r, e) = qh_strtod(b, s);
                    s = e;
                    qh.postmerge_cos = r;
                    qh_option(qh, "Angle-postmerge", None, Some(r));
                    qh.POSTmerge = true;
                    qh.MERGING = true;
                }
            }
            b'C' => {
                if !at(s).is_ascii_digit() && at(s) != b'.' && at(s) != b'-' {
                    lastwarning = Some(s - 1); // QH7003
                } else if at(s) == b'-' {
                    let (r, e) = qh_strtod(b, s);
                    s = e;
                    qh.premerge_centrum = -r;
                    let v = qh.premerge_centrum;
                    qh_option(qh, "Centrum-premerge-", None, Some(v));
                    qh.PREmerge = true;
                    qh.MERGING = true;
                } else {
                    let (r, e) = qh_strtod(b, s);
                    s = e;
                    qh.postmerge_centrum = r;
                    qh_option(qh, "Centrum-postmerge", None, Some(r));
                    qh.POSTmerge = true;
                    qh.MERGING = true;
                }
            }
            b'E' => {
                if at(s) == b'-' {
                    return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6363
                } else if !at(s).is_ascii_digit() {
                    lastwarning = Some(s - 1); // QH7005
                } else {
                    let (r, e) = qh_strtod(b, s);
                    s = e;
                    qh.DISTround = r;
                    qh_option(qh, "Distance-roundoff", None, Some(r));
                    qh.SETroundoff = true;
                }
            }
            b'R' => {
                if !at(s).is_ascii_digit() {
                    lastwarning = Some(s - 1); // QH7007
                } else {
                    let (r, e) = qh_strtod(b, s);
                    s = e;
                    qh.RANDOMfactor = r;
                    qh_option(qh, "Random-perturb", None, Some(r));
                    qh.RANDOMdist = true;
                }
            }
            b'V' => {
                if !at(s).is_ascii_digit() && at(s) != b'-' {
                    lastwarning = Some(s - 1); // QH7008
                } else {
                    let (r, e) = qh_strtod(b, s);
                    s = e;
                    qh.MINvisible = r;
                    qh_option(qh, "Visible", None, Some(r));
                }
            }
            b'U' => {
                if !at(s).is_ascii_digit() && at(s) != b'-' {
                    lastwarning = Some(s - 1); // QH7009
                } else {
                    let (r, e) = qh_strtod(b, s);
                    s = e;
                    qh.MAXcoplanar = r;
                    qh_option(qh, "U-coplanar", None, Some(r));
                }
            }
            b'W' => {
                if at(s) == b'-' {
                    return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6365
                } else if !at(s).is_ascii_digit() {
                    lastwarning = Some(s - 1); // QH7011
                } else {
                    let (r, e) = qh_strtod(b, s);
                    s = e;
                    qh.MINoutside = r;
                    qh_option(qh, "W-outside", None, Some(r));
                    qh.APPROXhull = true;
                }
            }
            b'F' | b'G' | b'P' | b'T' | b'H' => {
                panic!("qhull-min: qh_initflags option '{}' is not ported (output, Geomview, print, trace and halfspace options; libslic3r passes \"Qt\")", c as char);
            }
            b'Q' => {
                let mut lastproject: i32 = -1;
                while at(s) != 0 && !is_space(at(s)) {
                    let k0 = at(s);
                    s += 1;
                    match k0 {
                        b'a' => {
                            qh_option(qh, "Qallow-short", None, None);
                            qh.ALLOWshort = true;
                        }
                        b'b' | b'B' => {
                            // handled by qh_initthresholds
                            let key = k0;
                            if key == b'b' && at(s) == b'B' {
                                s += 1;
                                let r = QH_DEFAULTBOX;
                                qh.SCALEinput = true;
                                qh_option(qh, "QbBound-unit-box", None, Some(r));
                                continue;
                            }
                            if key == b'b' && at(s) == b'b' {
                                s += 1;
                                qh.SCALElast = true;
                                qh_option(qh, "Qbbound-last", None, None);
                                continue;
                            }
                            let (k, e) = qh_strtol(b, s);
                            s = e;
                            let mut r = 0.0;
                            let mut wasproject = false;
                            if at(s) == b':' {
                                s += 1;
                                let (rr, e) = qh_strtod(b, s);
                                s = e;
                                r = rr;
                                if r == 0.0 {
                                    let mut t = s; // need true dimension for memory allocation
                                    while at(t) != 0 && !is_space(at(t)) {
                                        let ch = at(t);
                                        t += 1;
                                        if ch.to_ascii_uppercase() == b'B' {
                                            let (kk, e) = qh_strtol(b, t);
                                            t = e;
                                            if k == kk {
                                                let colon = at(t) == b':';
                                                t += 1;
                                                if colon {
                                                    let (z, e) = qh_strtod(b, t);
                                                    t = e;
                                                    if z == 0.0 {
                                                        qh.PROJECTinput += 1;
                                                        qh_option(qh, "Qb-project-dim", Some(k), None);
                                                        wasproject = true;
                                                        lastproject = k;
                                                        break;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                            if !wasproject {
                                if lastproject == k && r == 0.0 {
                                    lastproject = -1; // doesn't catch all possible sequences
                                } else if key == b'b' {
                                    qh.SCALEinput = true;
                                    if r == 0.0 {
                                        r = -QH_DEFAULTBOX;
                                    }
                                    qh_option(qh, "Qbound-dim-low", Some(k), Some(r));
                                } else {
                                    qh.SCALEinput = true;
                                    if r == 0.0 {
                                        r = QH_DEFAULTBOX;
                                    }
                                    qh_option(qh, "QBound-dim-high", Some(k), Some(r));
                                }
                            }
                        }
                        b'c' => {
                            qh_option(qh, "Qcoplanar-keep", None, None);
                            qh.KEEPcoplanar = true;
                        }
                        b'f' => {
                            qh_option(qh, "Qfurthest-outside", None, None);
                            qh.BESToutside = true;
                        }
                        b'g' => {
                            qh_option(qh, "Qgood-facets-only", None, None);
                            qh.ONLYgood = true;
                        }
                        b'i' => {
                            qh_option(qh, "Qinterior-keep", None, None);
                            qh.KEEPinside = true;
                        }
                        b'm' => {
                            qh_option(qh, "Qmax-outside-only", None, None);
                            qh.ONLYmax = true;
                        }
                        b'r' => {
                            qh_option(qh, "Qrandom-outside", None, None);
                            qh.RANDOMoutside = true;
                        }
                        b's' => {
                            qh_option(qh, "Qsearch-initial-simplex", None, None);
                            qh.ALLpoints = true;
                        }
                        b't' => {
                            qh_option(qh, "Qtriangulate", None, None);
                            qh.TRIangulate = true;
                        }
                        b'T' => {
                            qh_option(qh, "QTestPoints", None, None);
                            if !at(s).is_ascii_digit() {
                                lastwarning = Some(s - 2); // QH7091
                            } else {
                                let (v, e) = qh_strtol(b, s);
                                s = e;
                                qh.TESTpoints = v;
                                qh_option(qh, "QTestPoints", Some(v), None);
                            }
                        }
                        b'u' => {
                            qh_option(qh, "QupperDelaunay", None, None);
                            qh.UPPERdelaunay = true;
                        }
                        b'v' => {
                            qh_option(qh, "Qvertex-neighbors-convex", None, None);
                            qh.TESTvneighbors = true;
                        }
                        b'x' => {
                            qh_option(qh, "Qxact-merge", None, None);
                            qh.MERGEexact = true;
                        }
                        b'z' => {
                            qh_option(qh, "Qz-infinity-point", None, None);
                            qh.ATinfinity = true;
                        }
                        b'0' => {
                            qh_option(qh, "Q0-no-premerge", None, None);
                            qh.NOpremerge = true;
                        }
                        b'1' => {
                            if !at(s).is_ascii_digit() {
                                qh_option(qh, "Q1-angle-merge", None, None);
                                qh.ANGLEmerge = true;
                                continue;
                            }
                            let d = at(s);
                            s += 1;
                            match d {
                                b'0' => {
                                    qh_option(qh, "Q10-no-narrow", None, None);
                                    qh.NOnarrow = true;
                                }
                                b'1' => {
                                    qh_option(qh, "Q11-trinormals Qtriangulate", None, None);
                                    qh.TRInormals = true;
                                    qh.TRIangulate = true;
                                }
                                b'2' => {
                                    qh_option(qh, "Q12-allow-wide", None, None);
                                    qh.ALLOWwide = true;
                                }
                                b'4' => {
                                    qh_option(qh, "Q14-merge-pinched-vertices", None, None);
                                    qh.MERGEpinched = true;
                                }
                                b'7' => {
                                    qh_option(qh, "Q15-check-duplicates", None, None);
                                    qh.CHECKduplicates = true;
                                }
                                _ => {
                                    s -= 1; // QH7016 unknown 'Q1%c'
                                    lastwarning = Some(s - 1);
                                    s += 1;
                                    while at(s) != 0 && !is_space(at(s)) {
                                        s += 1;
                                    }
                                }
                            }
                        }
                        b'2' | b'3' => {
                            if k0 == b'2' {
                                qh_option(qh, "Q2-no-merge-independent", None, None);
                                qh.MERGEindependent = false;
                            } else {
                                qh_option(qh, "Q3-no-merge-vertices", None, None);
                                qh.MERGEvertices = false;
                            }
                            // LABELcheckdigit
                            if at(s).is_ascii_digit() {
                                lastwarning = Some(s - 2); // QH7017
                                s += 1;
                            }
                        }
                        b'4' => {
                            qh_option(qh, "Q4-avoid-old-into-new", None, None);
                            qh.AVOIDold = true;
                        }
                        b'5' => {
                            qh_option(qh, "Q5-no-check-outer", None, None);
                            qh.SKIPcheckmax = true;
                        }
                        b'6' => {
                            qh_option(qh, "Q6-no-concave-merge", None, None);
                            qh.SKIPconvex = true;
                        }
                        b'7' => {
                            qh_option(qh, "Q7-no-breadth-first", None, None);
                            qh.VIRTUALmemory = true;
                        }
                        b'8' => {
                            qh_option(qh, "Q8-no-near-inside", None, None);
                            qh.NOnearinside = true;
                        }
                        b'9' => {
                            qh_option(qh, "Q9-pick-furthest", None, None);
                            qh.PICKfurthest = true;
                        }
                        b'G' => {
                            let (i, t) = qh_strtol(b, s);
                            if qh.GOODpoint != 0 {
                                lastwarning = Some(s - 2); // QH7018
                            } else if s == t {
                                lastwarning = Some(s - 2); // QH7019
                            } else if i < 0 || at(s) == b'-' {
                                qh.GOODpoint = i - 1;
                                qh_option(qh, "QGood-if-dont-see-point", Some(i), None);
                            } else {
                                qh.GOODpoint = i + 1;
                                qh_option(qh, "QGood-if-see-point", Some(i), None);
                            }
                            s = t;
                        }
                        b'J' => {
                            if !at(s).is_ascii_digit() && at(s) != b'-' {
                                qh.JOGGLEmax = 0.0;
                            } else {
                                let (r, e) = qh_strtod(b, s);
                                s = e;
                                qh.JOGGLEmax = r;
                                qh_option(qh, "QJoggle", None, Some(r));
                            }
                        }
                        b'R' => {
                            if !at(s).is_ascii_digit() && at(s) != b'-' {
                                lastwarning = Some(s - 2); // QH7020
                            } else {
                                let (i, e) = qh_strtol(b, s);
                                s = e;
                                qh.ROTATErandom = i;
                                if i > 0 {
                                    qh_option(qh, "QRotate-id", Some(i), None);
                                } else if i < -1 {
                                    qh_option(qh, "QRandom-seed", Some(i), None);
                                }
                            }
                        }
                        b'V' => {
                            let (i, t) = qh_strtol(b, s);
                            if qh.GOODvertex != 0 {
                                lastwarning = Some(s - 2); // QH7021
                            } else if s == t {
                                lastwarning = Some(s - 2); // QH7022
                            } else if i < 0 {
                                qh.GOODvertex = i - 1;
                                qh_option(qh, "QV-good-facets-not-point", Some(i), None);
                            } else {
                                qh_option(qh, "QV-good-facets-point", Some(i), None);
                                qh.GOODvertex = i + 1;
                            }
                            s = t;
                        }
                        b'w' => {
                            qh_option(qh, "Qwarn-allow", None, None);
                            qh.ALLOWwarning = true;
                        }
                        _ => {
                            s -= 1; // QH7023 unknown 'Q' qhull option
                            lastwarning = Some(s.saturating_sub(1));
                            s += 1;
                            while at(s) != 0 && !is_space(at(s)) {
                                s += 1;
                            }
                        }
                    }
                }
            }
            _ => {
                lastwarning = Some(s.saturating_sub(2)); // QH7094 unknown option
            }
        }
        if s - 1 == prev_s && at(s) != 0 && !is_space(at(s)) {
            lastwarning = Some(s - 1); // QH7036 missing space after option
            while at(s) != 0 && !is_space(at(s)) {
                s += 1;
            }
        }
    }
    if qh.STOPcone != 0 && qh.JOGGLEmax < REAL_MAX / 2.0 {
        lastwarning = Some(0); // QH7078
    }
    // isgeom is only set by the 'G' sub-menu (not ported), so QH7037 cannot be reached
    if lastwarning.is_some() && !qh.ALLOWwarning {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6035
    }
    Ok(())
}

/// `qh_initqhull_globals(qh, points, numpoints, dim, ismalloc)` (global_r.c 1591-1786): the derived options
/// (merging, the zero-centrum test, the centrum type, qh.DOcheckmax, qh.KEEPnearinside), the sizes, the random
/// generator's check and seed, and qh_initqhull_outputflags. The points are the caller's coordinates (offset 0).
pub fn qh_initqhull_globals(qh: &mut QhT, numpoints: i32, dim: i32, ismalloc: bool) -> Result<(), crate::libqhull_r::QhRestart> {
    use crate::libqhull_r::{qh_errexit, QH_ASCENTRUM, QH_ASVORONOI, QH_ERRINPUT, QH_ERRQHULL, QH_IDNONE, REAL_EPSILON, REAL_MAX};
    use crate::random_r::{qh_rand, qh_srand, QH_RANDOMMAX};
    let mut extra = 0;
    if !(1..=QH_POINTSMAX).contains(&numpoints) {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6412
    }
    qh.POINTSmalloc = ismalloc;
    qh.first_point = 0;
    qh.num_points = numpoints;
    qh.hull_dim = dim;
    qh.input_dim = dim;
    if !qh.NOpremerge && !qh.MERGEexact && !qh.PREmerge && qh.JOGGLEmax > REAL_MAX / 2.0 {
        qh.MERGING = true;
        if qh.hull_dim <= 4 {
            qh.PREmerge = true;
            qh_option(qh, "_pre-merge", None, None);
        } else {
            qh.MERGEexact = true;
            qh_option(qh, "Qxact-merge", None, None);
        }
    } else if qh.MERGEexact {
        qh.MERGING = true;
    }
    // QH7095 'Q0-no-premerge' ignored (a warning); qh_NOmerge is not defined
    // QH7038 joggle with 'Qt' (a warning)
    if qh.JOGGLEmax < REAL_MAX / 2.0 && qh.DELAUNAY && !qh.SCALEinput && !qh.SCALElast {
        qh.SCALElast = true;
        qh_option(qh, "Qbbound-last-qj", None, None);
    }
    if qh.MERGING && !qh.POSTmerge && qh.premerge_cos > REAL_MAX / 2.0 && qh.premerge_centrum == 0.0 {
        qh.ZEROcentrum = true;
        qh.ZEROall_ok = true;
        qh_option(qh, "_zero-centrum", None, None);
    }
    let _ = REAL_EPSILON; // QH7039 (REALepsilon > 2e-8 only for float reals)
    if qh.DELAUNAY && qh.KEEPcoplanar && !qh.KEEPinside {
        qh.KEEPinside = true;
        qh_option(qh, "Qinterior-keep", None, None);
    }
    if qh.VORONOI && !qh.DELAUNAY {
        return Err(qh_errexit(qh, QH_ERRQHULL)); // QH6038
    }
    if qh.DELAUNAY && qh.HALFspace {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6046
    }
    if !qh.DELAUNAY && (qh.UPPERdelaunay || qh.ATinfinity) {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6047
    }
    if qh.UPPERdelaunay && qh.ATinfinity {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6048
    }
    if qh.MERGEpinched && qh.ONLYgood {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6362
    }
    if qh.MERGEpinched && qh.hull_dim == 2 {
        qh.MERGEpinched = false; // trace2 2108: no effect in 2-d
    }
    // QH7040 'Qbb' without 'd' or 'v' (a warning)
    qh.DOcheckmax = !qh.SKIPcheckmax && (qh.MERGING || qh.APPROXhull);
    qh.KEEPnearinside = qh.DOcheckmax && !(qh.KEEPinside && qh.KEEPcoplanar) && !qh.NOnearinside;
    if qh.MERGING {
        qh.CENTERtype = QH_ASCENTRUM;
    } else if qh.VORONOI {
        qh.CENTERtype = QH_ASVORONOI;
    }
    if qh.TESTvneighbors && !qh.MERGING {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6049
    }
    if qh.PROJECTinput != 0 || (qh.DELAUNAY && qh.PROJECTdelaunay) {
        qh.hull_dim -= qh.PROJECTinput;
        if qh.DELAUNAY {
            qh.hull_dim += 1;
            if qh.ATinfinity {
                extra = 1;
            }
        }
    }
    if qh.hull_dim <= 1 {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6050
    }
    let mut factorial: RealT = 1.0;
    for k in 2..qh.hull_dim {
        factorial *= k as RealT;
    }
    qh.AREAfactor = 1.0 / factorial;
    qh.normal_size = qh.hull_dim * 8; // sizeof(coordT)
    qh.center_size = qh.normal_size - 8;
    let mut pointsneeded = qh.hull_dim + 1;
    if qh.hull_dim > QH_DIMMERGEVERTEX {
        qh.MERGEvertices = false;
        qh_option(qh, "Q3-no-merge-vertices-dim-high", None, None);
    }
    if qh.GOODpoint != 0 {
        pointsneeded += 1;
    }
    if qh.RERUN > 1 {
        qh.TRACElastrun = qh.IStracing; // qh_build_withrestart duplicates next conditional
        if qh.IStracing != 0 && qh.IStracing != -1 {
            qh.IStracing = 0; // 8162 trace last of TR%d runs
        }
    } else if qh.TRACEpoint != QH_IDNONE || qh.TRACEdist < REAL_MAX / 2.0 || qh.TRACEmerge != 0 {
        qh.TRACElevel = if qh.IStracing != 0 { qh.IStracing } else { 3 };
        qh.IStracing = 0;
    }
    if qh.ROTATErandom == 0 || qh.ROTATErandom == -1 {
        let mut seed = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs() as i32).unwrap_or(0);
        if qh.ROTATErandom == -1 {
            seed = -seed;
            qh_option(qh, "QRandom-seed", Some(seed), None);
        } else {
            qh_option(qh, "QRotate-random", Some(seed), None);
        }
        qh.ROTATErandom = seed;
    }
    let mut seed = qh.ROTATErandom;
    if seed == i32::MIN {
        seed = 1; // default value
    } else if seed < 0 {
        seed = -seed;
    }
    qh_srand(qh, seed); // qh_RANDOMseed_
    let mut randr: RealT = 0.0;
    for _ in 0..1000 {
        let randi = qh_rand(qh);
        randr += randi as RealT;
        if randi as RealT > QH_RANDOMMAX {
            return Err(qh_errexit(qh, QH_ERRINPUT)); // QH8036
        }
    }
    qh_srand(qh, seed);
    randr /= 1000.0;
    let _ = randr; // QH8037: a warning only when the average is far from qh_RANDOMmax / 2
    qh.RANDOMa = 2.0 * qh.RANDOMfactor / QH_RANDOMMAX;
    qh.RANDOMb = 1.0 - qh.RANDOMfactor;
    // qh_HASHfactor (2) >= 1.1: QH6052 cannot be reached
    if numpoints + extra < pointsneeded {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6214 not enough points to construct initial simplex
    }
    qh_initqhull_outputflags(qh)
}

/// `qh_initqhull_mem(qh)` (global_r.c 1800-1822): the quick-allocation sizes (vertexT, ridgeT and mergeT if
/// merging, facetT, a ridge's vertex set, a normal, a facet's sets; qh_user_memsizes adds none).
pub fn qh_initqhull_mem(qh: &mut QhT) {
    use crate::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
    let numsizes = 8 + 10;
    qh_meminitbuffers(&mut qh.qhmem, qh.IStracing, QH_MEMALIGN, numsizes, QH_MEMBUFSIZE, QH_MEMINITBUF);
    qh_memsize(&mut qh.qhmem, SIZEOF_VERTEX_T);
    if qh.MERGING {
        qh_memsize(&mut qh.qhmem, SIZEOF_RIDGE_T);
        qh_memsize(&mut qh.qhmem, SIZEOF_MERGE_T);
    }
    qh_memsize(&mut qh.qhmem, SIZEOF_FACET_T);
    let mut i = crate::qset_r::SIZEOF_SET_T + (qh.hull_dim - 1) * crate::qset_r::SETELEMSIZE; // ridge.vertices
    qh_memsize(&mut qh.qhmem, i);
    let ns = qh.normal_size;
    qh_memsize(&mut qh.qhmem, ns); // normal
    i += crate::qset_r::SETELEMSIZE; // facet.vertices, .ridges, .neighbors
    qh_memsize(&mut qh.qhmem, i);
    // qh_user_memsizes(qh): none
    qh_memsetup(&mut qh.qhmem);
}

/// `qh_initqhull_outputflags(qh)` (global_r.c 1838-1934): qh.PRINTgood for the options that print good facets
/// only, the checks of conflicting output formats, 'Qc' for formats that print coplanar points, qh.PRINTdim and
/// qh.DROPdim.
pub fn qh_initqhull_outputflags(qh: &mut QhT) -> Result<(), crate::libqhull_r::QhRestart> {
    use crate::libqhull_r::{qh_errexit, QH_ERRINPUT, QH_PRINTEND, REAL_MAX};
    // qh_PRINT values (libqhull_r.h 150-161)
    const GEOM: i32 = 7;
    const MATHEMATICA: i32 = 15;
    const MAPLE: i32 = 13;
    const COPLANARS: i32 = 3;
    const POINTNEAREST: i32 = 20;
    const POINTINTERSECT: i32 = 19;
    const TRIANGLES: i32 = 25;
    const CENTRUMS: i32 = 4;
    const VERTICES: i32 = 26;
    let (mut printgeom, mut printmath, mut printcoplanar) = (false, false, false);
    if !(qh.PRINTgood || qh.PRINTneighbors)
        && (qh.DELAUNAY || qh.KEEParea != 0 || qh.KEEPminArea < REAL_MAX / 2.0 || qh.KEEPmerge != 0 || (!qh.ONLYgood && (qh.GOODvertex != 0 || qh.GOODpoint != 0)))
    {
        qh.PRINTgood = true;
        qh_option(qh, "Pgood", None, None);
    }
    if qh.PRINTtransparent {
        if qh.hull_dim != 4 || !qh.DELAUNAY || qh.VORONOI || qh.DROPdim >= 0 {
            return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6215
        }
        qh.DROPdim = 3;
        qh.PRINTridges = true;
    }
    for i in (0..QH_PRINTEND).rev() {
        let p = qh.PRINTout[i];
        if p == GEOM {
            printgeom = true;
        } else if p == MATHEMATICA || p == MAPLE {
            printmath = true;
        } else if p == COPLANARS || p == POINTNEAREST {
            printcoplanar = true;
        } else if p == POINTINTERSECT && !qh.HALFspace {
            return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6053
        } else if p == TRIANGLES && (qh.HALFspace || qh.VORONOI) {
            return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6054
        } else if p == CENTRUMS && qh.VORONOI {
            return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6055
        } else if p == VERTICES {
            if qh.VORONOI {
                qh_option(qh, "Fvoronoi", None, None);
            } else {
                qh_option(qh, "Fvertices", None, None);
            }
        }
    }
    // QH7041 'QJ' with 'Fc' / 'FP' (a warning)
    if printmath && (qh.hull_dim > 3 || qh.VORONOI) {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6056
    }
    if printgeom {
        if qh.hull_dim > 4 {
            return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6057
        }
        if qh.PRINTnoplanes && !(qh.PRINTcoplanar || qh.PRINTcentrums || qh.PRINTdots || qh.PRINTspheres || qh.DOintersections || qh.PRINTridges) {
            return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6058
        }
        if qh.VORONOI && (qh.hull_dim > 3 || qh.DROPdim >= 0) {
            return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6059
        }
        if qh.hull_dim == 4 && qh.DROPdim == -1 && (qh.PRINTcoplanar || qh.PRINTspheres || qh.PRINTcentrums) {
            // QH7042 (a warning)
            qh.PRINTcoplanar = false;
            qh.PRINTspheres = false;
            qh.PRINTcentrums = false;
        }
    }
    if !qh.KEEPcoplanar && !qh.KEEPinside && !qh.ONLYgood && ((qh.PRINTcoplanar && qh.PRINTspheres) || printcoplanar) {
        if qh.QHULLfinished {
            // QH7072 (a warning)
        } else {
            qh.KEEPcoplanar = true;
            qh_option(qh, "Qcoplanar", None, None);
        }
    }
    qh.PRINTdim = qh.hull_dim;
    if qh.DROPdim >= 0 {
        // after Geomview checks
        if qh.DROPdim < qh.hull_dim {
            qh.PRINTdim -= 1; // QH7043 (a warning) unless Geomview 3-d / 4-d
        } else {
            qh.DROPdim = -1;
        }
    } else if qh.VORONOI {
        qh.DROPdim = qh.hull_dim - 1;
        qh.PRINTdim = qh.hull_dim - 1;
    }
    Ok(())
}

/// `qh_initthresholds(qh, command)` (global_r.c 2040-2150): the thresholds 'Pdk:n' / 'PDk:n' and the bounds
/// 'Qbk:n' / 'QBk:n' / 'QbB' of the command, then qh.GOODthreshold / qh.SPLITthresholds; a warning makes it an
/// input error unless 'Qw'.
pub fn qh_initthresholds(qh: &mut QhT, command: &str) -> Result<(), crate::libqhull_r::QhRestart> {
    use crate::libqhull_r::{qh_errexit, QH_ERRINPUT, REAL_MAX};
    use crate::random_r::{qh_strtod, qh_strtol};
    let b = command.as_bytes();
    let at = |i: usize| -> u8 { b.get(i).copied().unwrap_or(0) };
    let mut s = 0usize;
    let mut lastwarning = false;
    let mut maxdim = qh.input_dim;
    if qh.DELAUNAY && (qh.PROJECTdelaunay || qh.PROJECTinput != 0) {
        maxdim += 1;
    }
    while at(s) != 0 {
        if at(s) == b'-' {
            s += 1;
        }
        if at(s) == b'P' {
            s += 1;
            while at(s) != 0 && !is_space(at(s)) {
                let key = at(s);
                s += 1;
                if key == b'd' || key == b'D' {
                    if !at(s).is_ascii_digit() {
                        lastwarning = true; // QH7044
                        continue;
                    }
                    let (idx, e) = qh_strtol(b, s);
                    s = e;
                    if idx >= qh.hull_dim {
                        lastwarning = true; // QH7045
                        continue;
                    }
                    let value;
                    if at(s) == b':' {
                        s += 1;
                        let (v, e) = qh_strtod(b, s);
                        s = e;
                        if v.abs() > 1.0 {
                            lastwarning = true; // QH7046
                            continue;
                        }
                        value = v;
                    } else {
                        value = 0.0;
                    }
                    if key == b'd' {
                        qh.lower_threshold[idx as usize] = value;
                    } else {
                        qh.upper_threshold[idx as usize] = value;
                    }
                }
            }
        } else if at(s) == b'Q' {
            s += 1;
            while at(s) != 0 && !is_space(at(s)) {
                let key = at(s);
                s += 1;
                if key == b'b' && at(s) == b'B' {
                    s += 1;
                    for k in (0..maxdim as usize).rev() {
                        qh.lower_bound[k] = -QH_DEFAULTBOX;
                        qh.upper_bound[k] = QH_DEFAULTBOX;
                    }
                } else if key == b'b' && at(s) == b'b' {
                    s += 1;
                } else if key == b'b' || key == b'B' {
                    if !at(s).is_ascii_digit() {
                        lastwarning = true; // QH7047
                        continue;
                    }
                    let (idx, e) = qh_strtol(b, s);
                    s = e;
                    if idx >= maxdim {
                        lastwarning = true; // QH7048
                        continue;
                    }
                    let value = if at(s) == b':' {
                        s += 1;
                        let (v, e) = qh_strtod(b, s);
                        s = e;
                        v
                    } else if key == b'b' {
                        -QH_DEFAULTBOX
                    } else {
                        QH_DEFAULTBOX
                    };
                    if key == b'b' {
                        qh.lower_bound[idx as usize] = value;
                    } else {
                        qh.upper_bound[idx as usize] = value;
                    }
                }
            }
        } else {
            while at(s) != 0 && !is_space(at(s)) {
                s += 1;
            }
        }
        while is_space(at(s)) {
            s += 1;
        }
    }
    for k in (0..qh.hull_dim as usize).rev() {
        if qh.lower_threshold[k] > -REAL_MAX / 2.0 {
            qh.GOODthreshold = true;
            if qh.upper_threshold[k] < REAL_MAX / 2.0 {
                qh.SPLITthresholds = true;
                qh.GOODthreshold = false;
                break;
            }
        } else if qh.upper_threshold[k] < REAL_MAX / 2.0 {
            qh.GOODthreshold = true;
        }
    }
    if lastwarning && !qh.ALLOWwarning {
        return Err(qh_errexit(qh, QH_ERRINPUT)); // QH6036
    }
    Ok(())
}

/// `qh_init_B(qh, points, numpoints, dim, ismalloc)` (global_r.c 530-555): qh_initqhull_globals, the memory sizes
/// (once), the buffers, qh_initthresholds of qh.qhull_command. NOT PORTED (a panic): the input transformations of
/// 'Qbk' / 'QBk' / 'QbB' (qh_projectinput, qh_scaleinput), 'QRn' (qh_randommatrix, qh_gram_schmidt,
/// qh_rotateinput) and Delaunay's projection; "Qt" sets none of them.
pub fn qh_init_b(qh: &mut QhT, numpoints: i32, dim: i32, ismalloc: bool) -> Result<(), crate::libqhull_r::QhRestart> {
    qh_initqhull_globals(qh, numpoints, dim, ismalloc)?;
    if qh.qhmem.LASTsize == 0 {
        qh_initqhull_mem(qh);
    }
    // mem_r.c and qset_r.c are initialized
    qh_initqhull_buffers(qh);
    let command = qh.qhull_command.clone();
    qh_initthresholds(qh, &command)?;
    if qh.PROJECTinput != 0 || (qh.DELAUNAY && qh.PROJECTdelaunay) || qh.SCALEinput || qh.ROTATErandom >= 0 {
        panic!("qhull-min: qh_init_B's qh_projectinput / qh_scaleinput / qh_rotateinput are not ported (options 'Qb', 'QB', 'QR', 'd'; libslic3r passes \"Qt\")");
    }
    Ok(())
}
