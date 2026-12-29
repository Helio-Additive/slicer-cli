//! mcut's `hmesh_t` against the libmcut.a the engine links: the operation sequences of
//! tests/data/hmesh/gen.cpp replayed on the port, every result and each case's whole state (the
//! element arrays, the free lists, the iterators, the around-face / around-vertex queries) equal.

use std::io::Read;

use mcut_min::hmesh::*;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn o_valid_around(m: &hmesh_t, v: vd_t) -> bool {
    let (_, _, hs, _) = m.raw_state();
    m.get_halfedges_around_vertex(v).iter().all(|h| hs[h.idx()].o != hmesh_t::null_halfedge())
}

fn live_vertices(m: &hmesh_t) -> Vec<vd_t> {
    (0..m.number_of_internal_vertices() as u32).map(vertex_descriptor_t).filter(|v| !m.is_removed_vertex(*v)).collect()
}

fn dump(m: &hmesh_t) -> Vec<String> {
    let mut out = Vec::new();
    let (vs, es, hs, fs) = m.raw_state();
    out.push(format!("S {} {} {} {}", vs.len(), es.len(), hs.len(), fs.len()));
    for v in vs {
        let mut s = format!("SV {:x} {:x} {:x} {}", v.p[0].to_bits(), v.p[1].to_bits(), v.p[2].to_bits(), v.m_halfedges.len());
        for h in &v.m_halfedges {
            s += &format!(" {}", h.0);
        }
        out.push(s);
    }
    for e in es {
        out.push(format!("SE {}", e.h.0));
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
    let mut s = format!(
        "SR {} {} {} {}",
        m.get_removed_vertices().len(),
        m.get_removed_edges().len(),
        m.get_removed_halfedges().len(),
        m.get_removed_faces().len()
    );
    for x in m.get_removed_vertices() {
        s += &format!(" {}", x.0);
    }
    for x in m.get_removed_edges() {
        s += &format!(" {}", x.0);
    }
    for x in m.get_removed_halfedges() {
        s += &format!(" {}", x.0);
    }
    for x in m.get_removed_faces() {
        s += &format!(" {}", x.0);
    }
    out.push(s);
    out.push(format!("SN {} {} {} {}", m.number_of_vertices(), m.number_of_edges(), m.number_of_halfedges(), m.number_of_faces()));

    let mut s = "IV".to_string();
    let mut i = m.vertices_begin(true);
    while i != m.vertices_end() {
        s += &format!(" {}", i.deref().0);
        i.inc();
    }
    out.push(s);
    let mut s = "IE".to_string();
    let mut i = m.edges_begin(true);
    while i != m.edges_end() {
        s += &format!(" {}", i.deref().0);
        i.inc();
    }
    out.push(s);
    let mut s = "IH".to_string();
    let mut i = m.halfedges_begin(true);
    while i != m.halfedges_end() {
        s += &format!(" {}", i.deref().0);
        i.inc();
    }
    out.push(s);
    let mut s = "IF".to_string();
    let mut i = m.faces_begin(true);
    while i != m.faces_end() {
        s += &format!(" {}", i.deref().0);
        i.inc();
    }
    out.push(s);
    out.push(format!(
        "ID {} {}",
        distance_edges(m.edges_begin(true), m.edges_end()),
        distance_edges(m.edges_begin(false), m.edges_end())
    ));
    for n in 0..=fs.len() as isize {
        let mut it = m.faces_begin(false);
        it.add_assign(n);
        out.push(format!("IA {} {}", n, it.sub(&m.faces_begin(false))));
    }
    let mut n = 0isize;
    while n <= es.len() as isize {
        let mut it = m.edges_begin(false);
        it.add_assign(n);
        let cr = m.count_removed_elements_in_range(&m.edges_begin(false), &it);
        out.push(format!("IB {} {} {} {}", n, it.sub(&m.edges_begin(false)), cr, distance_edges(m.edges_begin(false), it)));
        n += 3;
    }
    let mut i = m.faces_begin(true);
    while i != m.faces_end() {
        let f = i.deref();
        let vsf = m.get_vertices_around_face(f, 7);
        let mut s = format!("QF {} {} {}", f.0, m.get_num_vertices_around_face(f), m.get_num_faces_around_face(f, None));
        for v in vsf {
            s += &format!(" {}", v.0);
        }
        s += " |";
        for x in m.get_faces_around_face(f, None) {
            s += &format!(" {}", x.0);
        }
        out.push(s);
        i.inc();
    }
    let mut i = m.vertices_begin(true);
    while i != m.vertices_end() {
        let v = i.deref();
        i.inc();
        if !o_valid_around(m, v) {
            continue;
        }
        let mut s = format!("QV {}", v.0);
        for x in m.get_vertices_around_vertex(v) {
            s += &format!(" {}", x.0);
        }
        out.push(s);
    }
    let mut i = m.edges_begin(true);
    while i != m.edges_end() {
        let e = i.deref();
        out.push(format!(
            "QE {} {} {} {} {} {}",
            e.0,
            m.is_border_edge(e) as i32,
            m.vertex_of_edge(e, 0).0,
            m.vertex_of_edge(e, 1).0,
            m.halfedge_of_edge(e, 0).0,
            m.halfedge_of_edge(e, 1).0
        ));
        i.inc();
    }
    out
}

#[test]
fn hmesh_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/hmesh/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().collect();

    let mut m = hmesh_t::new();
    let mut cases = 0usize;
    let mut ops = 0usize;
    let mut faces_refused = 0usize;
    let mut li = 0usize;
    while li < lines.len() {
        let line = lines[li];
        let t: Vec<&str> = line.split(' ').collect();
        let u = |k: usize| -> u32 { t[k].parse::<u32>().expect("u32") };
        let got: String = match t[0] {
            "C" => {
                m = hmesh_t::new();
                cases += 1;
                line.to_string()
            }
            "V" => {
                let (x, y, z) = (hexf(t[1]), hexf(t[2]), hexf(t[3]));
                let v = if ops % 2 == 0 { m.add_vertex_xyz(x, y, z) } else { m.add_vertex(&[x, y, z]) };
                format!("V {} {} {} {}", t[1], t[2], t[3], v.0)
            }
            "F" => {
                let k = u(1) as usize;
                let vi: Vec<vd_t> = (0..k).map(|j| vertex_descriptor_t(u(2 + j))).collect();
                let ins = m.is_insertable(&vi);
                let f = m.add_face(&vi);
                if f == hmesh_t::null_face() {
                    faces_refused += 1;
                }
                let mut s = format!("F {}", k);
                for v in &vi {
                    s += &format!(" {}", v.0);
                }
                s + &format!(" {} {}", ins as i32, f.0)
            }
            "E" => {
                let h = m.add_edge(vertex_descriptor_t(u(1)), vertex_descriptor_t(u(2)));
                format!("E {} {} {}", t[1], t[2], h.0)
            }
            "RF" => {
                m.remove_face(face_descriptor_t(u(1)));
                line.to_string()
            }
            "RE" => {
                m.remove_edge(edge_descriptor_t(u(1)), u(2) != 0);
                line.to_string()
            }
            "RH" => {
                m.remove_halfedge(halfedge_descriptor_t(u(1)));
                line.to_string()
            }
            "RV" => {
                m.remove_vertex(vertex_descriptor_t(u(1)));
                line.to_string()
            }
            "QH" => {
                let (a, b, strict) = (vertex_descriptor_t(u(1)), vertex_descriptor_t(u(2)), u(3) != 0);
                let h = m.halfedge(a, b, strict);
                let e = m.edge_between(a, b, strict);
                format!("QH {} {} {} {} {}", a.0, b.0, strict as i32, h.0, e.0)
            }
            "QB" => {
                let h = halfedge_descriptor_t(u(1));
                format!("QB {} {} {} {} {} {}", h.0, m.is_border(h) as i32, m.target(h).0, m.next(h).0, m.prev(h).0, m.face(h).0)
            }
            "RX" => {
                m.remove_elements();
                line.to_string()
            }
            "RS" => {
                m.reserve_for_additional_elements(17);
                line.to_string()
            }
            "RZ" => {
                m.reset();
                line.to_string()
            }
            "S" => {
                let d = dump(&m);
                for (j, want) in d.iter().enumerate() {
                    assert_eq!(lines.get(li + j).copied(), Some(want.as_str()), "case {} dump line {}", cases, j);
                }
                // the dump must end where the next case begins
                let next = li + d.len();
                assert!(next == lines.len() || lines[next].starts_with("C "), "case {}: library dump longer than the port's", cases);
                li = next;
                continue;
            }
            other => panic!("unknown tag {other}"),
        };
        assert_eq!(got, line, "case {} line {}", cases, li);
        let _ = live_vertices(&m);
        ops += 1;
        li += 1;
    }
    eprintln!("hmesh_native_parity: {cases} cases, {ops} operations, {faces_refused} faces refused, every dump equal");
    assert_eq!(cases, 400);
}
