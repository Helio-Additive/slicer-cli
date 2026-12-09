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
