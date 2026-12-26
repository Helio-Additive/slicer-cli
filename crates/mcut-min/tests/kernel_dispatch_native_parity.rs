//! mcut's kernel `dispatch` (kernel.cpp 1558-10696) stage by stage against the engine's
//! libmcut.a: tests/data/kernel_dispatch/gen.cpp #includes kernel.cpp with its timed-stage macros
//! turned into hooks that dump `dispatch`'s locals at the end of each stage, and drives mesh pairs
//! through mcDispatch with MeshBoolean's flags. For every kernel call the test rebuilds the
//! inputs, runs the ported stages of [`dispatch_t`] and requires each stage's dump to be the same
//! text (hex floats, libc++ hash-table order and bucket counts included).

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::io::Read;

use mcut_min::hmesh::{face_descriptor_t, fd_t, hmesh_t, vd_t, vertex_descriptor_t};
use mcut_min::kernel::{dispatch_t, input_t, output_t, status_t};
use mcut_min::libcxx_hash_table::libcxx_hash_table;
use mcut_min::math::bounding_box_t;
use mcut_min::preproc::resolve_floating_polygons;

fn hx(d: f64) -> String {
    format!("{:x}", d.to_bits())
}

fn f64_of(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn dump_mesh(out: &mut String, tag: &str, m: &hmesh_t) {
    writeln!(
        out,
        "{} {} {} {} {} {} {} {} {}",
        tag,
        m.number_of_vertices(),
        m.number_of_edges(),
        m.number_of_halfedges(),
        m.number_of_faces(),
        m.number_of_vertices_removed(),
        m.number_of_edges_removed(),
        m.number_of_halfedges_removed(),
        m.number_of_faces_removed()
    )
    .unwrap();
    let mut v = m.vertices_begin(true);
    while v != m.vertices_end() {
        let d = v.deref();
        let p = m.vertex(d);
        let hs = m.get_halfedges_around_vertex(d);
        write!(out, "V {} {} {} {} {}", d.0, hx(p[0]), hx(p[1]), hx(p[2]), hs.len()).unwrap();
        for h in hs {
            write!(out, " {}", h.0).unwrap();
        }
        out.push('\n');
        v.inc();
    }
    let mut h = m.halfedges_begin(true);
    while h != m.halfedges_end() {
        let d = h.deref();
        writeln!(out, "H {} {} {} {} {} {}", d.0, m.target(d).0, m.next(d).0, m.prev(d).0, m.face(d).0, m.edge(d).0).unwrap();
        h.inc();
    }
    let mut f = m.faces_begin(true);
    while f != m.faces_end() {
        let d = f.deref();
        let hs = m.get_halfedges_around_face(d);
        write!(out, "F {} {}", d.0, hs.len()).unwrap();
        for h in hs {
            write!(out, " {}", h.0).unwrap();
        }
        out.push('\n');
        f.inc();
    }
}

fn dump_vec(out: &mut String, tag: &str, v: &[u32]) {
    write!(out, "{} {}", tag, v.len()).unwrap();
    for x in v {
        write!(out, " {x}").unwrap();
    }
    out.push('\n');
}

fn dump_pairs(out: &mut String, tag: &str, m: &libcxx_hash_table<mcut_min::hmesh::ed_t, Vec<fd_t>>) {
    writeln!(out, "{} {} {}", tag, m.bucket_count(), m.len()).unwrap();
    for (k, v) in m.items() {
        write!(out, "{}", k.0).unwrap();
        dump_vec(out, "", &v.iter().map(|f| f.0).collect::<Vec<_>>());
    }
}

fn dump_lists<K: PartialEq + Clone + Descr, V: Clone + Descr>(out: &mut String, tag: &str, m: &libcxx_hash_table<K, Vec<V>>) {
    writeln!(out, "{} {} {}", tag, m.bucket_count(), m.len()).unwrap();
    for (k, v) in m.items() {
        write!(out, "{}", k.index()).unwrap();
        dump_vec(out, "", &v.iter().map(|x| x.index()).collect::<Vec<_>>());
    }
}

fn dump_vd_lists<K: PartialEq + Clone + Descr>(out: &mut String, tag: &str, m: &libcxx_hash_table<K, Vec<vd_t>>) {
    dump_lists(out, tag, m)
}

/// a descriptor's index, for the dumps
trait Descr {
    fn index(&self) -> u32;
}
impl Descr for mcut_min::hmesh::ed_t {
    fn index(&self) -> u32 {
        self.0
    }
}
impl Descr for fd_t {
    fn index(&self) -> u32 {
        self.0
    }
}
impl Descr for vd_t {
    fn index(&self) -> u32 {
        self.0
    }
}
impl Descr for mcut_min::hmesh::hd_t {
    fn index(&self) -> u32 {
        self.0
    }
}

/// the connected components of an output as text (meshes in full)
fn cc_text(output: &output_t) -> String {
    let mut out = String::new();
    for (loc, m) in output.connected_components.iter() {
        for (ploc, v) in m.iter() {
            for omi in v.iter() {
                writeln!(out, "{} {}", *loc as i32, *ploc as i32).unwrap();
                dump_mesh(&mut out, "M", &omi.mesh);
                dump_vec(&mut out, "seam", &omi.seam_vertices.iter().map(|x| x.0).collect::<Vec<_>>());
            }
        }
    }
    out
}

type FpMaps = (
    libcxx_hash_table<fd_t, fd_t>,
    libcxx_hash_table<fd_t, fd_t>,
    libcxx_hash_table<vd_t, [f64; 3]>,
    libcxx_hash_table<vd_t, [f64; 3]>,
);

fn new_fp_maps() -> FpMaps {
    let hf = |f: &fd_t| f.0 as usize;
    let hv = |v: &vd_t| v.0 as usize;
    (libcxx_hash_table::new(hf), libcxx_hash_table::new(hf), libcxx_hash_table::new(hv), libcxx_hash_table::new(hv))
}

fn u32s(l: &str, skip: usize) -> Vec<u32> {
    l.split(' ').skip(skip).filter(|t| !t.is_empty()).map(|t| t.parse().unwrap()).collect()
}

/// the generator's "INX" block: hmesh_t's element arrays and free lists
fn parse_raw_mesh(lines: &[&str], i: &mut usize) -> hmesh_t {
    use mcut_min::hmesh::{edge_data_t, edge_descriptor_t, face_data_t, halfedge_data_t, halfedge_descriptor_t, vertex_data_t};
    let n: Vec<usize> = lines[*i].split(' ').skip(1).map(|t| t.parse().unwrap()).collect();
    *i += 1;
    let mut vs = Vec::new();
    for _ in 0..n[0] {
        let t: Vec<&str> = lines[*i].split(' ').collect();
        let p = [f64_of(t[1]), f64_of(t[2]), f64_of(t[3])];
        let hs = u32s(lines[*i], 5).into_iter().map(halfedge_descriptor_t).collect();
        vs.push(vertex_data_t { p, m_halfedges: hs });
        *i += 1;
    }
    let mut es = Vec::new();
    for _ in 0..n[1] {
        es.push(edge_data_t { h: halfedge_descriptor_t(u32s(lines[*i], 1)[0]) });
        *i += 1;
    }
    let mut hs = Vec::new();
    for _ in 0..n[2] {
        let t = u32s(lines[*i], 1);
        hs.push(halfedge_data_t {
            t: vertex_descriptor_t(t[0]),
            f: face_descriptor_t(t[1]),
            o: halfedge_descriptor_t(t[2]),
            n: halfedge_descriptor_t(t[3]),
            p: halfedge_descriptor_t(t[4]),
            e: edge_descriptor_t(t[5]),
        });
        *i += 1;
    }
    let mut fs = Vec::new();
    for _ in 0..n[3] {
        fs.push(face_data_t { m_halfedges: u32s(lines[*i], 2).into_iter().map(halfedge_descriptor_t).collect() });
        *i += 1;
    }
    let mut lists: Vec<Vec<u32>> = Vec::new();
    for tag in ["XRF", "XRE", "XRH", "XRV"] {
        assert!(lines[*i].starts_with(tag), "{}", lines[*i]);
        lists.push(u32s(lines[*i], 2));
        *i += 1;
    }
    hmesh_t::from_raw_state(
        vs,
        es,
        hs,
        fs,
        lists[0].iter().map(|x| face_descriptor_t(*x)).collect(),
        lists[1].iter().map(|x| edge_descriptor_t(*x)).collect(),
        lists[2].iter().map(|x| halfedge_descriptor_t(*x)).collect(),
        lists[3].iter().map(|x| vertex_descriptor_t(*x)).collect(),
    )
}

/// a stage dump as the generator's `KD_HASHED` prints it: "S# <tag> <FNV-1a 64 of the text>
/// <lines>" (KD_FULL=1 in the environment of both: the text itself)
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

fn dump_face_properties(out: &mut String, d: &dispatch_t) {
    let n = &d.ps_tested_face_to_plane_normal;
    writeln!(out, "S normals {} {}", n.bucket_count(), n.len()).unwrap();
    for (k, v) in n.items() {
        writeln!(out, "{} {} {} {}", k.0, hx(v[0]), hx(v[1]), hx(v[2])).unwrap();
    }
    let dp = &d.ps_tested_face_to_plane_normal_d_param;
    writeln!(out, "S dparams {} {}", dp.bucket_count(), dp.len()).unwrap();
    for (k, v) in dp.items() {
        writeln!(out, "{} {}", k.0, hx(v)).unwrap();
    }
    let c = &d.ps_tested_face_to_plane_normal_max_comp;
    writeln!(out, "S maxcomps {} {}", c.bucket_count(), c.len()).unwrap();
    for (k, v) in c.items() {
        writeln!(out, "{} {}", k.0, v).unwrap();
    }
    let fv = &d.ps_tested_face_to_vertices;
    writeln!(out, "S fverts {} {}", fv.bucket_count(), fv.len()).unwrap();
    for (k, v) in fv.items() {
        write!(out, "{} {}", k.0, v.len()).unwrap();
        for p in v {
            write!(out, " {} {} {}", hx(p[0]), hx(p[1]), hx(p[2])).unwrap();
        }
        out.push('\n');
    }
}

/// the stages' dumps, as the generator's hooks print them
fn stages(input: &input_t, output: &mut output_t, out: &mut String, threw: &mut bool) -> Option<status_t> {
    let mut d = dispatch_t::new(output, input);
    d.check_meshes_closed();
    writeln!(out, "S closed_sm {}", d.sm_is_watertight as i32).unwrap();
    writeln!(out, "S closed_cm {}", d.cm_is_watertight as i32).unwrap();
    d.create_ps();
    hashed(out, "ps", |out| {
        dump_mesh(out, "S ps", &d.ps);
        dump_vec(out, "ps_to_sm_vtx", &d.ps_to_sm_vtx.iter().map(|x| x.0).collect::<Vec<_>>());
        dump_vec(out, "ps_to_sm_face", &d.ps_to_sm_face.iter().map(|x| x.0).collect::<Vec<_>>());
        dump_vec(out, "ps_to_cm_vtx", &d.ps_to_cm_vtx.iter().map(|x| x.0).collect::<Vec<_>>());
        dump_vec(out, "ps_to_cm_face", &d.ps_to_cm_face.iter().map(|x| x.0).collect::<Vec<_>>());
    });
    d.create_m0();
    hashed(out, "m0", |out| {
        dump_mesh(out, "S m0", &d.m0);
        dump_vec(out, "m0_to_ps_vtx", &d.m0_to_ps_vtx.iter().map(|x| x.0).collect::<Vec<_>>());
        dump_vec(out, "ps_to_m0_vtx", &d.ps_to_m0_vtx.iter().map(|x| x.0).collect::<Vec<_>>());
    });
    d.prepare_edge_to_face_pairs();
    hashed(out, "pairs", |out| dump_pairs(out, "S pairs", &d.ps_edge_face_intersection_pairs));
    d.build_edge_bounding_boxes();
    hashed(out, "bboxes", |out| {
        writeln!(out, "S bboxes {} {}", d.ps_edge_to_bbox.bucket_count(), d.ps_edge_to_bbox.len()).unwrap();
        for (k, b) in d.ps_edge_to_bbox.items() {
            let (mn, mx) = (b.minimum(), b.maximum());
            writeln!(out, "{} {} {} {} {} {} {}", k.0, hx(mn[0]), hx(mn[1]), hx(mn[2]), hx(mx[0]), hx(mx[1]), hx(mx[2])).unwrap();
        }
    });
    d.cull_redundant_edge_face_pairs();
    hashed(out, "culled", |out| dump_pairs(out, "S culled", &d.ps_edge_face_intersection_pairs));
    if !d.compute_intersecting_face_properties(output) {
        return Some(output.status);
    }
    hashed(out, "face_properties", |out| dump_face_properties(out, &d));
    if !d.calculate_intersection_points(output) {
        return Some(output.status);
    }
    hashed(out, "ipoints_m0", |out| dump_mesh(out, "S ipoints_m0", &d.m0));
    write!(out, "S registry {}", d.m0_ivtx_to_intersection_registry_entry.len()).unwrap();
    for (e, f) in d.m0_ivtx_to_intersection_registry_entry.iter() {
        write!(out, " {}:{}", e.0, f.0).unwrap();
    }
    out.push('\n');
    dump_vec(out, "S reentrant", &d.cm_border_reentrant_ivtx_list.iter().map(|x| x.0).collect::<Vec<_>>());
    dump_vd_lists(out, "S iedges", &d.ps_intersecting_edges);
    writeln!(out, "S cutpath_info {}", d.cutpath_edge_creation_info.len()).unwrap();
    for (k, v) in d.cutpath_edge_creation_info.iter() {
        write!(out, "{}:{}", k.0 .0, k.1 .0).unwrap();
        dump_vec(out, "", &v.iter().map(|x| x.0).collect::<Vec<_>>());
    }
    dump_vd_lists(out, "S ifaces", &d.ps_iface_to_ivtx_list);
    writeln!(out, "S partial_cut {}", d.partial_cut_detected as i32).unwrap();
    if !d.create_edges_with_intersection_points(output) {
        return Some(output.status);
    }
    hashed(out, "edges_m0", |out| dump_mesh(out, "S edges_m0", &d.m0));
    dump_vec(out, "S cutpath_edges", &d.m0_cutpath_edges.iter().map(|x| x.0).collect::<Vec<_>>());
    dump_lists(out, "S iface_edges", &d.ps_iface_to_m0_edge_list);
    dump_lists(out, "S incoming", &d.ivtx_to_incoming_hlist);
    d.find_cut_paths();
    dump_lists(out, "S ivtx_cutpath_edges", &d.m0_ivtx_to_cutpath_edges);
    writeln!(out, "S sequences {}", d.m0_cutpath_sequences.len()).unwrap();
    for q in d.m0_cutpath_sequences.iter() {
        dump_vec(out, "", &q.iter().map(|x| x.0).collect::<Vec<_>>());
    }
    let m = &d.m0_ivtx_to_cutpath_sequence;
    writeln!(out, "S ivtx_seq {} {}", m.bucket_count(), m.len()).unwrap();
    for (k, v) in m.items() {
        writeln!(out, "{} {}", k.0, v).unwrap();
    }
    writeln!(out, "S edge_seq {} {}", d.m0_edge_to_cutpath_sequence.bucket_count(), d.m0_edge_to_cutpath_sequence.len()).unwrap();
    d.infer_cutpath_info();
    write!(out, "S cutpath_props {}", d.m0_cutpath_sequence_to_properties.len()).unwrap();
    for (k, (a, b, c)) in d.m0_cutpath_sequence_to_properties.iter() {
        write!(out, " {}:{}{}{}", k, *a as i32, *b as i32, *c as i32).unwrap();
    }
    out.push('\n');
    writeln!(out, "S cutpath_counts {} {}", d.num_explicit_linear_cutpaths, d.num_explicit_circular_cutpaths).unwrap();
    dump_vec(out, "S holes", &d.explicit_cutpaths_making_holes.iter().map(|x| *x as u32).collect::<Vec<_>>());
    dump_vec(out, "S severing", &d.explicit_cutpaths_severing_srcmesh.iter().map(|x| *x as u32).collect::<Vec<_>>());
    if !d.detect_floating_polygons(output) {
        return Some(output.status);
    }
    writeln!(out, "S after_floating {} {} {}", d.m0_cutpath_sequence_to_properties.len(), d.m0_ivtx_to_cutpath_edges.bucket_count(), d.m0_ivtx_to_cutpath_edges.len()).unwrap();
    d.create_polygon_exterior_edges_many_vertices();
    hashed(out, "exterior_many_m0", |out| dump_mesh(out, "S exterior_many_m0", &d.m0));
    let e2v = &d.ps_edge_to_vertices;
    writeln!(out, "S edge_to_vertices {} {}", e2v.bucket_count(), e2v.len()).unwrap();
    for (k, v) in e2v.items() {
        write!(out, "{} {}", k.0, v.len()).unwrap();
        for (q, p) in v.iter() {
            write!(out, " {}:{}:{}:{}", q.0, hx(p[0]), hx(p[1]), hx(p[2])).unwrap();
        }
        out.push('\n');
    }
    dump_vd_lists(out, "S sorted_on_edge", &d.ps_edge_to_sorted_descriptors);
    writeln!(out, "S ps_to_m0_edges {}", d.ps_to_m0_edges.len()).unwrap();
    for (k, v) in d.ps_to_m0_edges.iter() {
        write!(out, "{}", k.0).unwrap();
        dump_vec(out, "", &v.iter().map(|x| x.0).collect::<Vec<_>>());
    }
    hashed(out, "iface_edges_many", |out| dump_lists(out, "S iface_edges", &d.ps_iface_to_m0_edge_list));
    hashed(out, "incoming_many", |out| dump_lists(out, "S incoming", &d.ivtx_to_incoming_hlist));
    d.create_polygon_exterior_edges_few_vertices();
    hashed(out, "exterior_few_m0", |out| dump_mesh(out, "S exterior_few_m0", &d.m0));
    hashed(out, "nonintersecting", |out| {
        let m = &d.ps_to_m0_non_intersecting_edge;
        writeln!(out, "S nonintersecting {} {}", m.bucket_count(), m.len()).unwrap();
        for (k, v) in m.items() {
            writeln!(out, "{} {}", k.0, v.0).unwrap();
        }
    });
    hashed(out, "iface_edges_few", |out| dump_lists(out, "S iface_edges", &d.ps_iface_to_m0_edge_list));
    hashed(out, "incoming_few", |out| dump_lists(out, "S incoming", &d.ivtx_to_incoming_hlist));
    if d.clip_polygons().is_err() {
        *threw = true;
        return None;
    }
    hashed(out, "polygons", |out| {
        writeln!(out, "S polygons {}", d.m0_polygons.len()).unwrap();
        for p in d.m0_polygons.iter() {
            dump_vec(out, "", &p.iter().map(|x| x.0).collect::<Vec<_>>());
        }
    });
    dump_vec(out, "S sm_adjacent", &d.m0_sm_cutpath_adjacent_polygons.iter().map(|x| *x as u32).collect::<Vec<_>>());
    dump_vec(out, "S cm_adjacent", &d.m0_cm_cutpath_adjacent_polygons.iter().map(|x| *x as u32).collect::<Vec<_>>());
    writeln!(out, "S traced_sm {}", d.traced_sm_polygon_count).unwrap();
    hashed(out, "m0_to_ps_face", |out| {
        let m = &d.m0_to_ps_face;
        writeln!(out, "S m0_to_ps_face {} {}", m.bucket_count(), m.len()).unwrap();
        for (k, v) in m.items() {
            writeln!(out, "{} {}", k, v.0).unwrap();
        }
    });
    let go_on = match d.mark_seam_edges(output) {
        Ok(b) => b,
        Err(_) => {
            *threw = true;
            return None;
        }
    };
    let flags: String = d.m0_vertex_to_seam_flag.iter().map(|b| if *b { '1' } else { '0' }).collect();
    writeln!(out, "S seam_flags {} {}", d.m0_vertex_to_seam_flag.len(), flags).unwrap();
    if !go_on {
        return Some(output.status);
    }
    d.map_halfedges_to_polygons();
    hashed(out, "h_to_ply", |out| {
        writeln!(out, "S h_to_ply {}", d.m0_h_to_ply.len()).unwrap();
        for v in d.m0_h_to_ply.iter() {
            dump_vec(out, "", &v.iter().map(|x| *x as u32).collect::<Vec<_>>());
        }
    });
    if d.find_exterior_cut_mesh_polygons().is_err() {
        *threw = true;
        return None;
    }
    let m = &d.known_exterior_cm_polygons;
    write!(out, "S exterior_cm {} {}", m.bucket_count(), m.len()).unwrap();
    for (k, v) in m.items() {
        write!(out, " {k}:{v}").unwrap();
    }
    out.push('\n');
    writeln!(out, "S ivtx_seq_after {} {}", d.m0_ivtx_to_cutpath_sequence.bucket_count(), d.m0_ivtx_to_cutpath_sequence.len()).unwrap();
    if d.find_source_mesh_polygons_above_below().is_err() {
        *threw = true;
        return None;
    }
    dump_vec(out, "S sm_below", &d.sm_polygons_below_cs.iter().map(|x| *x as u32).collect::<Vec<_>>());
    dump_vec(out, "S sm_above", &d.sm_polygons_above_cs.iter().map(|x| *x as u32).collect::<Vec<_>>());
    if d.map_source_mesh_ihalfedges_to_bool().is_err() {
        *threw = true;
        return None;
    }
    hashed(out, "ihe_flags", |out| {
        let m = &d.m0_sm_ihe_to_flag;
        writeln!(out, "S ihe_flags {} {}", m.bucket_count(), m.len()).unwrap();
        for (k, v) in m.items() {
            writeln!(out, "{} {}", k.0, v as i32).unwrap();
        }
    });
    d.create_m1();
    hashed(out, "m1", |out| {
        dump_mesh(out, "S m1", &d.m1);
        dump_vec(out, "m0_to_m1_vtx", &d.m0_to_m1_vtx.iter().map(|x| x.0).collect::<Vec<_>>());
        dump_vec(out, "m1_to_m0_ovtx", &d.m1_to_m0_ovtx.iter().map(|x| x.0).collect::<Vec<_>>());
    });
    if d.map_m0_to_m1_halfedges().is_err() {
        *threw = true;
        return None;
    }
    hashed(out, "m1_edges", |out| dump_mesh(out, "S m1_edges", &d.m1));
    hashed(out, "m0_to_m1_he", |out| {
        let m = &d.m0_to_m1_he;
        writeln!(out, "S m0_to_m1_he {} {}", m.bucket_count(), m.len()).unwrap();
        for (k, v) in m.items() {
            writeln!(out, "{} {}", k.0, v.0).unwrap();
        }
    });
    d.m0_source_mesh_set_next();
    hashed(out, "m0_next", |out| dump_mesh(out, "S m0_next", &d.m0));
    if d.source_mesh_partitioning().is_err() {
        *threw = true;
        return None;
    }
    hashed(out, "m1_partitioned", |out| dump_mesh(out, "S m1_partitioned", &d.m1));
    hashed(out, "m0_to_m1_ihe", |out| {
        let m = &d.m0_to_m1_ihe;
        writeln!(out, "S m0_to_m1_ihe {} {}", m.bucket_count(), m.len()).unwrap();
        for (k, v) in m.items() {
            writeln!(out, "{} {}", k.0, v.0).unwrap();
        }
    });
    hashed(out, "m1_ivtx_to_h", |out| {
        let m = &d.m1_ivtx_to_h;
        writeln!(out, "S m1_ivtx_to_h {} {}", m.bucket_count(), m.len()).unwrap();
        for (k, v) in m.items() {
            write!(out, "{} {}", k.0, v.len()).unwrap();
            for (a, b) in v.iter() {
                write!(out, " {}:{}", a.0, b.0).unwrap();
            }
            out.push('\n');
        }
    });
    hashed(out, "ihe_flags", |out| {
        let m = &d.m0_sm_ihe_to_flag;
        writeln!(out, "S ihe_flags {} {}", m.bucket_count(), m.len()).unwrap();
        for (k, v) in m.items() {
            writeln!(out, "{} {}", k.0, v as i32).unwrap();
        }
    });
    if d.update_traced_polygons().is_err() {
        *threw = true;
        return None;
    }
    hashed(out, "m1_polygons", |out| {
        writeln!(out, "S m1_polygons {} {}", d.m1_polygons.len(), d.m1_num_vertices_after_srcmesh_partitioning).unwrap();
        for p in d.m1_polygons.iter() {
            dump_vec(out, "", &p.iter().map(|x| x.0).collect::<Vec<_>>());
        }
        for (tag, m) in [("m0_to_m1_face", &d.m0_to_m1_face), ("m1_to_m0_face", &d.m1_to_m0_face)] {
            write!(out, "{} {} {}", tag, m.bucket_count(), m.len()).unwrap();
            for (k, v) in m.items() {
                write!(out, " {k}:{v}").unwrap();
            }
            out.push('\n');
        }
    });
    let go_on = match d.mark_seam_edges_m1(output) {
        Ok(b) => b,
        Err(_) => {
            *threw = true;
            return None;
        }
    };
    hashed(out, "m1_seam_flags", |out| {
        let flags: String = d.m1_vertex_to_seam_flag.iter().map(|b| if *b { '1' } else { '0' }).collect();
        writeln!(out, "S seam_flags {} {}", d.m1_vertex_to_seam_flag.len(), flags).unwrap();
    });
    if !go_on {
        if d.explicit_cutpaths_making_holes.len() != d.m0_cutpath_sequences.len() {
            // the kernel's printf goes to the generator's stdout, between the stage lines
            writeln!(out, "[mcut-kernel]: detected a configuration that does not permit filling holes. input-mesh verification advised.").unwrap();
        }
        return Some(output.status);
    }
    if d.find_primary_halfedges().is_err() {
        *threw = true;
        return None;
    }
    write!(out, "S seeds {}", d.patch_discovery_seeds.len()).unwrap();
    for (a, b) in d.patch_discovery_seeds.iter() {
        write!(out, " {a}:{b}").unwrap();
    }
    out.push('\n');
    if d.build_patch_graphs().is_err() {
        *threw = true;
        return None;
    }
    writeln!(out, "S patches {}", d.patches.len()).unwrap();
    for (k, v) in d.patches.iter() {
        write!(out, "{k}").unwrap();
        dump_vec(out, "", &v.iter().map(|x| *x as u32).collect::<Vec<_>>());
    }
    hashed(out, "poly_to_patch", |out| {
        let m = &d.m0_cm_poly_to_patch_idx;
        writeln!(out, "S poly_to_patch {} {}", m.bucket_count(), m.len()).unwrap();
        for (k, v) in m.items() {
            writeln!(out, "{k} {v}").unwrap();
        }
    });
    write!(out, "S patch_seeds {}", d.patch_to_seed_interior_ihalfedge_idx.len()).unwrap();
    for (k, v) in d.patch_to_seed_interior_ihalfedge_idx.iter() {
        write!(out, " {}:{}:{}", k, v, d.patch_to_seed_poly_idx[k]).unwrap();
    }
    out.push('\n');
    for (c, m) in d.color_to_m1.iter() {
        hashed(out, &format!("color_m1_{}", *c as char), |out| dump_mesh(out, "S color_m1", m));
    }
    for (c, v) in d.color_to_patch.iter() {
        write!(out, "S color_patches {}", *c as char).unwrap();
        dump_vec(out, "", &v.iter().map(|x| *x as u32).collect::<Vec<_>>());
    }
    writeln!(out, "S total_ccw {}", d.total_ccw_patch_count).unwrap();
    let m = &d.graph_patch_to_adj_list;
    writeln!(out, "S patch_adj {} {}", m.bucket_count(), m.len()).unwrap();
    for (k, v) in m.items() {
        write!(out, "{k}").unwrap();
        dump_vec(out, "", &v.iter().map(|x| *x as u32).collect::<Vec<_>>());
    }
    if d.find_non_duplicated_cut_mesh_vertices().is_err() {
        *threw = true;
        return None;
    }
    dump_vec(out, "S nondup", &d.sm_interior_cs_border_vertices.iter().map(|x| x.0).collect::<Vec<_>>());
    if d.infer_patch_color_to_location().is_err() {
        *threw = true;
        return None;
    }
    write!(out, "S color_location {}", d.patch_color_label_to_location.len()).unwrap();
    for (k, v) in d.patch_color_label_to_location.iter() {
        write!(out, " {}:{}", *k as char, *v as i32).unwrap();
    }
    out.push('\n');
    writeln!(out, "S known_after {} {}", d.known_exterior_cm_polygons.bucket_count(), d.known_exterior_cm_polygons.len()).unwrap();
    if d.create_reversed_patches().is_err() {
        *threw = true;
        return None;
    }
    writeln!(out, "S traced_polygon_count {}", d.traced_polygon_count).unwrap();
    hashed(out, "reversed_polygons", |out| {
        writeln!(out, "S polygons {}", d.m0_polygons.len()).unwrap();
        for p in d.m0_polygons.iter() {
            dump_vec(out, "", &p.iter().map(|x| x.0).collect::<Vec<_>>());
        }
    });
    writeln!(out, "S all_patches {}", d.patches.len()).unwrap();
    for (k, v) in d.patches.iter() {
        write!(out, "{k}").unwrap();
        dump_vec(out, "", &v.iter().map(|x| *x as u32).collect::<Vec<_>>());
    }
    for (c, v) in d.color_to_cw_patch.iter() {
        write!(out, "S cw_patches {}", *c as char).unwrap();
        dump_vec(out, "", &v.iter().map(|x| *x as u32).collect::<Vec<_>>());
    }
    write!(out, "S patch_opposite {}", d.patch_to_opposite.len()).unwrap();
    for (k, v) in d.patch_to_opposite.iter() {
        write!(out, " {k}:{v}").unwrap();
    }
    out.push('\n');
    hashed(out, "poly_to_patch_reversed", |out| {
        let m = &d.m0_cm_poly_to_patch_idx;
        writeln!(out, "S poly_to_patch {} {}", m.bucket_count(), m.len()).unwrap();
        for (k, v) in m.items() {
            writeln!(out, "{k} {v}").unwrap();
        }
    });
    hashed(out, "m0_to_ps_face_reversed", |out| {
        let m = &d.m0_to_ps_face;
        writeln!(out, "S m0_to_ps_face {} {}", m.bucket_count(), m.len()).unwrap();
        for (k, v) in m.items() {
            writeln!(out, "{} {}", k, v.0).unwrap();
        }
    });
    hashed(out, "h_to_ply", |out| {
        writeln!(out, "S h_to_ply {}", d.m0_h_to_ply.len()).unwrap();
        for v in d.m0_h_to_ply.iter() {
            dump_vec(out, "", &v.iter().map(|x| *x as u32).collect::<Vec<_>>());
        }
    });
    if d.merge_opposite_color_patches().is_err() {
        *threw = true;
        return None;
    }
    for (c, v) in d.color_to_patch.iter() {
        write!(out, "S merged_patches {}", *c as char).unwrap();
        dump_vec(out, "", &v.iter().map(|x| *x as u32).collect::<Vec<_>>());
    }
    match d.save_patches(output) {
        Ok(true) => {}
        Ok(false) => return Some(output.status),
        Err(_) => {
            *threw = true;
            return None;
        }
    }
    if d.create_reversed_patch_seed_variables().is_err() {
        *threw = true;
        return None;
    }
    write!(out, "S all_patch_seeds {}", d.patch_to_seed_interior_ihalfedge_idx.len()).unwrap();
    for (k, v) in d.patch_to_seed_interior_ihalfedge_idx.iter() {
        write!(out, " {}:{}:{}", k, v, d.patch_to_seed_poly_idx[k]).unwrap();
    }
    out.push('\n');
    if d.stitching().is_err() {
        *threw = true;
        return None;
    }
    for (c, m) in d.color_to_m1.iter() {
        hashed(out, &format!("stitch_m1_{}", *c as char), |out| dump_mesh(out, "S stitch_m1", m));
    }
    for (c, polys) in d.color_to_m1_polygons.iter() {
        hashed(out, &format!("stitch_polygons_{}", *c as char), |out| {
            writeln!(out, "S stitch_polygons {}", polys.len()).unwrap();
            for p in polys.iter() {
                dump_vec(out, "", &p.iter().map(|x| x.0).collect::<Vec<_>>());
            }
        });
    }
    for (c, m) in d.color_to_m0_to_m1_he_instances.iter() {
        hashed(out, &format!("he_instances_{}", *c as char), |out| {
            writeln!(out, "S he_instances {} {}", m.bucket_count(), m.len()).unwrap();
            for (k, v) in m.items() {
                write!(out, "{} {}", k.0, v.len()).unwrap();
                for (p, h) in v.iter() {
                    write!(out, " {}:{}", p, h.0).unwrap();
                }
                out.push('\n');
            }
        });
    }
    for (tag, maps) in [("m0_to_m1_face", &d.color_to_m0_to_m1_face), ("m1_to_m0_face", &d.color_to_m1_to_m0_face)] {
        for (c, m) in maps.iter() {
            hashed(out, &format!("{}_{}", tag, *c as char), |out| {
                writeln!(out, "S faces {} {}", m.bucket_count(), m.len()).unwrap();
                for (k, v) in m.items() {
                    writeln!(out, "{k} {v}").unwrap();
                }
            });
        }
    }
    for (c, m) in d.colour_to_m1_to_m0_cm_ovtx.iter() {
        hashed(out, &format!("cm_ovtx_{}", *c as char), |out| {
            writeln!(out, "S cm_ovtx {} {}", m.bucket_count(), m.len()).unwrap();
            for (k, v) in m.items() {
                writeln!(out, "{} {}", k.0, v.0).unwrap();
            }
        });
    }
    for (c, v) in d.color_to_m1_to_m0_sm_ovtx.iter() {
        hashed(out, &format!("sm_ovtx_{}", *c as char), |out| dump_vec(out, "S sm_ovtx", &v.iter().map(|x| x.0).collect::<Vec<_>>()));
    }
    let mut keys = d.color_to_separated_connected_ccsponents_keys.clone();
    keys.sort();
    write!(out, "S separated {}", keys.len()).unwrap();
    for k in keys.iter() {
        write!(out, " {}:0", *k as char).unwrap();
    }
    out.push('\n');
    writeln!(out, "S stitch_counter {}", d.global_cm_poly_stitch_counter).unwrap();
    if d.save_connected_components(output).is_err() {
        *threw = true;
        return None;
    }
    None
}

/// every output of a SUCCESS kernel call, as the generator's `dispatch` wrapper prints it
fn dump_outputs(out: &mut String, output: &output_t) {
    // as the generator's `dispatch` wrapper: every output with its seam vertices and maps
    let omi_dump = |out: &mut String, omi: &mcut_min::kernel::output_mesh_info_t| {
        hashed(out, "cc_mesh", |out| dump_mesh(out, "S cc_mesh", &omi.mesh));
        dump_vec(out, "seam", &omi.seam_vertices.iter().map(|x| x.0).collect::<Vec<_>>());
        hashed(out, "cc_maps", |out| {
            dump_vec(out, "vmap", &omi.data_maps.vertex_map.iter().map(|x| x.0).collect::<Vec<_>>());
            dump_vec(out, "fmap", &omi.data_maps.face_map.iter().map(|x| x.0).collect::<Vec<_>>());
        });
    };
    writeln!(out, "S cc {}", output.connected_components.len()).unwrap();
    for (loc, m) in output.connected_components.iter() {
        writeln!(out, "L {} {}", *loc as i32, m.len()).unwrap();
        for (ploc, v) in m.iter() {
            writeln!(out, "PL {} {}", *ploc as i32, v.len()).unwrap();
            for omi in v.iter() {
                omi_dump(out, omi);
            }
        }
    }
    writeln!(out, "S unsealed {}", output.unsealed_cc.len()).unwrap();
    for (loc, v) in output.unsealed_cc.iter() {
        writeln!(out, "L {} {}", *loc as i32, v.len()).unwrap();
        for omi in v.iter() {
            omi_dump(out, omi);
        }
    }
    for (k, ps) in [&output.inside_patches, &output.outside_patches].iter().enumerate() {
        writeln!(out, "S patches_{} {}", k, ps.len()).unwrap();
        for (w, v) in ps.iter() {
            writeln!(out, "W {} {}", *w as i32, v.len()).unwrap();
            for omi in v.iter() {
                omi_dump(out, omi);
            }
        }
    }
    writeln!(out, "S seamed_src {}", output.seamed_src_mesh.is_some() as i32).unwrap();
    if let Some(omi) = &output.seamed_src_mesh {
        omi_dump(out, omi);
    }
    writeln!(out, "S seamed_cut {}", output.seamed_cut_mesh.is_some() as i32).unwrap();
    if let Some(omi) = &output.seamed_cut_mesh {
        omi_dump(out, omi);
    }
}

/// the stages, then (as the generator's `dispatch` wrapper) the floating polygons when the
/// kernel stopped for them
fn run_stages(input: &input_t, out: &mut String, threw: &mut bool, output: &mut output_t) -> Option<status_t> {
    let r = stages(input, output, out, threw);
    if output.status == status_t::SUCCESS && !*threw {
        dump_outputs(out, output);
    }
    if output.status == status_t::DETECTED_FLOATING_POLYGON {
        writeln!(out, "S fp {}", output.detected_floating_polygons.len()).unwrap();
        for (f, v) in output.detected_floating_polygons.iter() {
            writeln!(out, "{} {}", f.0, v.len()).unwrap();
            for fpi in v {
                let n = fpi.polygon_normal;
                write!(out, "P {} {} {} {} {}", fpi.polygon_normal_largest_component, hx(n[0]), hx(n[1]), hx(n[2]), fpi.polygon_vertices.len()).unwrap();
                for p in fpi.polygon_vertices.iter() {
                    write!(out, " {} {} {}", hx(p[0]), hx(p[1]), hx(p[2])).unwrap();
                }
                out.push('\n');
            }
        }
    }
    r
}

fn status_of(code: i32) -> status_t {
    match code {
        0 => status_t::SUCCESS,
        -1 => status_t::INVALID_SRC_MESH,
        -2 => status_t::INVALID_CUT_MESH,
        -3 => status_t::INVALID_MESH_INTERSECTION,
        -4 => status_t::GENERAL_POSITION_VIOLATION,
        -5 => status_t::DETECTED_FLOATING_POLYGON,
        _ => panic!("status {code}"),
    }
}

#[test]
fn kernel_dispatch_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/kernel_dispatch/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().filter(|l| !l.starts_with("NOTE: MCUT")).collect();
    let (mut calls, mut compared, mut with_removed, mut early_returns, mut stage_lines, mut threw, mut port_threw) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    // preproc's floating-polygon partitioning (preproc.cpp 1555-1575): after a kernel call that
    // returned DETECTED_FLOATING_POLYGON, the port's resolve_floating_polygons runs on that call's
    // meshes with the port's floating polygons and must give the next call's input meshes (whole
    // raw state), or throw where the pin's mcDispatch ended with MC_RESULT_MAX_ENUM; its maps live
    // through one mcDispatch (one case)
    let mut fp_maps = new_fp_maps();
    let mut pending: Option<Result<(hmesh_t, hmesh_t), ()>> = None;
    let (mut fp_rounds, mut fp_threw) = (0usize, 0usize);
    let mut i = 0usize;
    while i < lines.len() {
        if lines[i].starts_with("C ") || lines[i].starts_with("E ") || lines[i].starts_with("X ") {
            if let Some(p) = pending.take() {
                // the pin did not dispatch again: its partitioning threw
                assert!(p.is_err(), "{}: the pin stopped after a floating-polygon return, the port partitioned", lines[i]);
                assert!(lines[i].starts_with("E ") && lines[i].split(' ').nth(2) == Some("-1"), "{}", lines[i]);
                fp_threw += 1;
            }
            if lines[i].starts_with("C ") {
                fp_maps = new_fp_maps();
            }
            i += 1;
            continue;
        }
        if !lines[i].starts_with("IN ") {
            i += 1;
            continue;
        }
        calls += 1;
        let flags: Vec<i32> = lines[i].split(' ').skip(1).map(|t| t.parse().unwrap()).collect();
        assert_eq!(flags[18], 0, "the compute pool has no helper thread");
        i += 1;
        let mut meshes: Vec<hmesh_t> = Vec::new();
        let mut removed = false;
        for _ in 0..2 {
            let t: Vec<usize> = lines[i].split(' ').skip(1).map(|t| t.parse().unwrap()).collect();
            let (nv, nf) = (t[1], t[2]);
            i += 1;
            let mut m = hmesh_t::new();
            for _ in 0..nv {
                let p: Vec<f64> = lines[i].split(' ').skip(1).map(f64_of).collect();
                m.add_vertex(&[p[0], p[1], p[2]]);
                i += 1;
            }
            for _ in 0..nf {
                let q: Vec<u32> = lines[i].split(' ').skip(2).map(|t| t.parse().unwrap()).collect();
                // get_vertices_around_face gives each halfedge's target (hmesh.cpp 700-711): the
                // face as it was added starts with the last of them
                let mut vs: Vec<vd_t> = q.iter().map(|v| vertex_descriptor_t(*v)).collect();
                vs.rotate_right(1);
                let f = m.add_face(&vs);
                assert!(f != hmesh_t::null_face(), "{}", lines[i]);
                i += 1;
            }
            assert!(lines[i].starts_with("INR "));
            if lines[i] != "INR 0 0 0 0" {
                removed = true;
            }
            i += 1;
            if lines[i].starts_with("INX ") {
                // a mesh with removed elements: rebuilt from the library's raw arrays and free lists
                m = parse_raw_mesh(&lines, &mut i);
            }
            meshes.push(m);
        }
        let np: usize = lines[i].split(' ').nth(1).unwrap().parse().unwrap();
        i += 1;
        let mut map: BTreeMap<fd_t, Vec<fd_t>> = BTreeMap::new();
        for _ in 0..np {
            let t: Vec<u32> = lines[i].split(' ').map(|t| t.parse().unwrap()).collect();
            map.insert(face_descriptor_t(t[0]), t[2..].iter().map(|f| face_descriptor_t(*f)).collect());
            i += 1;
        }
        let mut boxes: Vec<Vec<bounding_box_t>> = Vec::new();
        for _ in 0..2 {
            let nb: usize = lines[i].split(' ').nth(2).unwrap().parse().unwrap();
            i += 1;
            let mut bs = Vec::new();
            for _ in 0..nb {
                let b: Vec<f64> = lines[i].split(' ').skip(1).map(f64_of).collect();
                bs.push(bounding_box_t::new([b[0], b[1], b[2]], [b[3], b[4], b[5]]));
                i += 1;
            }
            boxes.push(bs);
        }
        // the C++ stage lines up to the status ("R": the kernel returned; "T": it threw, as 8 calls
        // do at an `unordered_map::at` of a stage not dumped yet, which preproc turns into
        // MC_RESULT_MAX_ENUM)
        let start = i;
        while !lines[i].starts_with("R ") && !lines[i].starts_with("T ") {
            i += 1;
        }
        let cpp: Vec<&str> = lines[start..i].to_vec();
        let cpp_threw = lines[i].starts_with("T ");
        let cpp_status: i32 = lines[i].split(' ').nth(1).unwrap().parse().unwrap();
        i += 1;
        if cpp_threw {
            threw += 1;
        }
        if removed {
            // a mesh with removed elements (after floating-polygon partitioning), rebuilt from its
            // raw state
            with_removed += 1;
        }
        if let Some(p) = pending.take() {
            let (src, cut) = p.unwrap_or_else(|_| panic!("call {calls}: the port's partitioning threw, the pin dispatched again"));
            assert!(src == meshes[0], "call {calls}: source mesh after resolve_floating_polygons");
            assert!(cut == meshes[1], "call {calls}: cut mesh after resolve_floating_polygons");
            fp_rounds += 1;
        }
        let mut input = input_t::new(&meshes[0], &meshes[1], &map, &boxes[0], &boxes[1]);
        let b = |k: usize| flags[k] != 0;
        input.verbose = b(0);
        input.require_looped_cutpaths = b(1);
        input.populate_vertex_maps = b(2);
        input.populate_face_maps = b(3);
        input.enforce_general_position = b(4);
        input.general_position_enforcement_count = flags[5];
        input.keep_srcmesh_seam = b(6);
        input.keep_cutmesh_seam = b(7);
        input.keep_unsealed_fragments = b(8);
        input.keep_inside_patches = b(9);
        input.keep_outside_patches = b(10);
        input.keep_fragments_below_cutmesh = b(11);
        input.keep_fragments_above_cutmesh = b(12);
        input.keep_fragments_partially_cut = b(13);
        input.keep_fragments_sealed_inside = b(14);
        input.keep_fragments_sealed_outside = b(15);
        input.keep_fragments_sealed_inside_exhaustive = b(16);
        input.keep_fragments_sealed_outside_exhaustive = b(17);
        let mut rust = String::new();
        let mut rust_threw = false;
        let mut output = output_t::default();
        let early = run_stages(&input, &mut rust, &mut rust_threw, &mut output);
        // the assembled kernel::dispatch gives the stage run's result
        let mut output2 = output_t::default();
        let r2 = mcut_min::kernel::dispatch(&mut output2, &input);
        assert_eq!(r2.is_err(), rust_threw, "call {calls}: dispatch() threw differently");
        assert_eq!(output2.status, output.status, "call {calls}: dispatch() status");
        assert_eq!(cc_text(&output2), cc_text(&output), "call {calls}: dispatch() components");
        assert_eq!(output2.detected_floating_polygons, output.detected_floating_polygons, "call {calls}: dispatch() floating polygons");
        if output.status == status_t::DETECTED_FLOATING_POLYGON {
            let (mut src, mut cut) = (meshes[0].clone(), meshes[1].clone());
            let (mut sm_modified, mut cm_modified) = (false, false);
            let r = resolve_floating_polygons(
                &mut sm_modified,
                &mut cm_modified,
                &output.detected_floating_polygons,
                meshes[0].number_of_faces(),
                &mut src,
                &mut cut,
                &mut fp_maps.0,
                &mut fp_maps.1,
                &mut fp_maps.2,
                &mut fp_maps.3,
            );
            pending = Some(r.map(|_| (src, cut)).map_err(|_| ()));
        }
        let rust_lines: Vec<&str> = rust.lines().collect();
        // the C++ dumps of the stages ported so far are the first lines of `cpp`
        assert!(cpp.len() >= rust_lines.len(), "call {calls}: the pin dumped fewer lines ({} < {})", cpp.len(), rust_lines.len());
        for (k, (r, c)) in rust_lines.iter().zip(cpp.iter()).enumerate() {
            assert_eq!(r, c, "call {calls}, stage line {k}");
        }
        stage_lines += rust_lines.len();
        if rust_threw {
            // the port's kernel threw (a SAFE_ACCESS `.at()` on a missing key) where the pin did
            assert!(cpp_threw, "call {calls}: the port threw, the pin did not");
            assert_eq!(cpp.len(), rust_lines.len(), "call {calls}: the pin went on after the port threw");
            port_threw += 1;
        }
        if let Some(st) = early {
            early_returns += 1;
            assert!(!cpp_threw, "call {calls}: the pin threw where the port returned");
            assert_eq!(cpp.len(), rust_lines.len(), "call {calls}: the pin went on after the port returned");
            assert_eq!(st, status_of(cpp_status), "call {calls}");
        }
        compared += 1;
    }
    eprintln!(
        "kernel_dispatch_native_parity: {calls} kernel calls ({threw} threw in the pin), {compared} compared ({port_threw} threw in both) ({stage_lines} stage lines equal, {early_returns} early returns), {with_removed} with input meshes that have removed elements"
    );
    eprintln!("kernel_dispatch_native_parity: resolve_floating_polygons: {fp_rounds} partitionings equal to the next call's meshes, {fp_threw} thrown where the pin threw");
    assert_eq!(calls, 369);
    assert_eq!(fp_rounds + fp_threw, 83);
    assert_eq!(threw, 10);
    assert_eq!(compared, 369);
    assert_eq!(with_removed, 79);
}

/// preproc.cpp 1276-1719, `preproc`'s loop: each case's arrays (the generator's "A" lines) through
/// the port's `preproc` (perturbations, floating-polygon partitioning, BVHs, the kernel): the
/// McResult mcDispatch returned ("E" lines), the number of kernel calls, and the last kernel
/// call's outputs must be the pin's
#[test]
fn preproc_loop_native_parity() {
    use mcut_min::preproc::{preproc, vertex_array_t};
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/kernel_dispatch/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().filter(|l| !l.starts_with("NOTE: MCUT") && !l.starts_with("[mcut-kernel]")).collect();
    let (mut cases, mut ok_cases, mut err_cases, mut crashed_cases, mut fragment_cases, mut map_cases) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut i = 0usize;
    while i < lines.len() {
        if !lines[i].starts_with("C ") {
            i += 1;
            continue;
        }
        let case_no: u32 = lines[i].split(' ').nth(1).unwrap().parse().unwrap();
        let flags: u32 = lines[i].split(' ').nth(2).unwrap().parse().unwrap();
        let flags = flags | mcut_min::mcut::MC_DISPATCH_VERTEX_ARRAY_DOUBLE | mcut_min::mcut::MC_DISPATCH_ENFORCE_GENERAL_POSITION;
        i += 1;
        if i >= lines.len() || !lines[i].starts_with("AM ") {
            continue; // a crashed case ("X") has no lines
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
        // the pin's kernel calls of the case and the outputs of the last one, then "E"
        let mut kernel_calls = 0usize;
        let mut last_outputs: Vec<&str> = Vec::new();
        let mut crashed = false;
        let mut fragments: Vec<&str> = Vec::new();
        while !lines[i].starts_with("E ") {
            if lines[i].starts_with("FR ") {
                let mut k = i;
                while !lines[k].starts_with("E ") {
                    k += 1;
                }
                fragments = lines[i..k].to_vec();
            }
            if lines[i].starts_with("X ") {
                // the library crashed in this case
                crashed = true;
                break;
            }
            if lines[i].starts_with("IN ") {
                kernel_calls += 1;
                last_outputs.clear();
            }
            if lines[i].starts_with("S cc ") {
                let mut k = i;
                while !lines[k].starts_with("R ") {
                    k += 1;
                }
                last_outputs = lines[i..k].to_vec();
            }
            i += 1;
        }
        if crashed {
            crashed_cases += 1;
            continue;
        }
        let err: i64 = lines[i].split(' ').nth(2).unwrap().parse().unwrap();
        cases += 1;
        let (a, b) = (&arrays[0], &arrays[1]);
        // the generator's context is created with flags 0: no debug message
        let mut ctx = mcut_min::frontend::context_debug_t::new(0);
        let r = preproc(
            &mut ctx,
            flags,
            vertex_array_t::Double(&a.0),
            &a.2,
            Some(&a.1),
            (a.0.len() / 3) as u32,
            a.1.len() as u32,
            vertex_array_t::Double(&b.0),
            &b.2,
            Some(&b.1),
            (b.0.len() / 3) as u32,
            b.1.len() as u32,
        );
        match r {
            Ok(state) => {
                assert_eq!(err, 0, "{}: the pin's mcDispatch failed", lines[i]);
                assert_eq!(
                    state.kernel_invocations as usize,
                    kernel_calls,
                    "{}: kernel calls (port's status {:?}, perturbation {:?})",
                    lines[i],
                    state.kernel_output.status,
                    state.perturbation
                );
                let mut out = String::new();
                if kernel_calls > 0 {
                    dump_outputs(&mut out, &state.kernel_output);
                }
                let mine: Vec<&str> = out.lines().collect();
                assert_eq!(mine, last_outputs, "{}: outputs", lines[i]);
                // every connected component through mcGetConnectedComponents /
                // mcGetConnectedComponentData (MeshBoolean.cpp reads the fragments among them)
                let ccs = mcut_min::preproc::store_connected_components(&state, flags, (a.0.len() / 3) as u32, a.1.len() as u32);
                let mut fr = String::new();
                if !ccs.is_empty() {
                    writeln!(fr, "FR {}", ccs.len()).unwrap();
                    for cc in ccs.iter() {
                        let vs = mcut_min::frontend::connected_component_data_vertex_double(&cc.kernel_hmesh_data);
                        let tris = mcut_min::frontend::connected_component_data_face_triangulation(&mut ctx, &cc.kernel_hmesh_data).expect("triangulated");
                        writeln!(fr, "FL {} {} {} {} {}", cc.type_, cc.fragment_location, cc.patch_location, vs.len(), tris.len()).unwrap();
                        hashed(&mut fr, "fr_vertices", |out| {
                            for d in vs.iter() {
                                writeln!(out, "{}", hx(*d)).unwrap();
                            }
                        });
                        hashed(&mut fr, "fr_triangles", |out| dump_vec(out, "T", &tris));
                        if case_no >= 200 {
                            // VERTEX_MAP, FACE_MAP, FACE_TRIANGULATION_MAP into zeroed buffers;
                            // a missing map is the library's invalid_argument (MC_INVALID_VALUE)
                            let inv = mcut_min::mcut::MC_INVALID_VALUE as i32;
                            let (r0, vm) = if cc.kernel_hmesh_data.data_maps.vertex_map.is_empty() {
                                (inv, Vec::new())
                            } else {
                                let mut b = vec![0u32; cc.kernel_hmesh_data.data_maps.vertex_map.len()];
                                mcut_min::frontend::connected_component_data_vertex_map(cc, &mut b).expect("vertex map");
                                (0, b)
                            };
                            let (r1, fm) = if cc.kernel_hmesh_data.data_maps.face_map.is_empty() {
                                (inv, Vec::new())
                            } else {
                                let mut b = vec![0u32; cc.kernel_hmesh_data.data_maps.face_map.len()];
                                mcut_min::frontend::connected_component_data_face_map(cc, &mut b).expect("face map");
                                (0, b)
                            };
                            let (r2, tm) = if cc.kernel_hmesh_data.data_maps.face_map.is_empty() {
                                (inv, Vec::new())
                            } else {
                                (0, mcut_min::frontend::connected_component_data_face_triangulation_and_map(&mut ctx, cc).expect("triangulated").1)
                            };
                            writeln!(fr, "FM {} {} {} {} {} {}", r0, r1, r2, vm.len(), fm.len(), tm.len()).unwrap();
                            hashed(&mut fr, "fr_maps", |out| {
                                dump_vec(out, "VM", &vm);
                                dump_vec(out, "FM", &fm);
                                dump_vec(out, "TM", &tm);
                            });
                            map_cases += 1;
                        }
                    }
                    fragment_cases += 1;
                }
                let fr_lines: Vec<&str> = fr.lines().collect();
                assert_eq!(fr_lines, fragments, "{}: fragments", lines[i]);
                ok_cases += 1;
            }
            Err(code) => {
                // McResult as the generator prints it ((int)err: MC_RESULT_MAX_ENUM is -1)
                assert_eq!(code as i32 as i64, err, "{}: McResult", lines[i]);
                err_cases += 1;
            }
        }
        i += 1;
    }
    eprintln!(
        "preproc_loop_native_parity: {cases} cases, {ok_cases} succeeded with the pin's outputs ({fragment_cases} with their connected components equal through the API queries, {map_cases} components with their vertex / face / triangle maps), {err_cases} failed with the pin's McResult ({crashed_cases} where the library crashed not run)"
    );
    assert_eq!(cases, 258);
    assert_eq!(crashed_cases, 0); // a crashed child prints no line but its "X"
}
