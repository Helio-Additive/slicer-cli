//! Native parity of the functions of PerimeterGenerator.cpp that can be called on their own
//! (`libslic3r::perimeter_generator`) against vectors made by the C++ at the pin
//! (tests/data/perimeter_generator/gen.cpp).
//!
//! Every line of the vectors but the configuration lines is "<what> <inputs> => <results>": this test
//! reads the inputs back, calls the port and has to print the same results. A configuration line is
//! "cfg<TAB>multi_nozzle_diameter_mode<TAB>key=value..." (the keys set over the defaults; the lines
//! after it are computed with it) or "rcfg<TAB>index<TAB>key=value..." (the config of a PrintRegion).
//! `PERIMETER_GENERATOR_PARITY_VECTORS` names a file of the generator to read instead of the committed
//! one, `PERIMETER_GENERATOR_PARITY_DUMP` a file the lines of this test are written to.

use libslic3r::config::{ConfigBase, ConfigOptionEnumsGeneric, ConfigOptionResolver, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
use libslic3r::arachne::utils::extrusion_junction::ExtrusionJunction;
use libslic3r::arachne::utils::extrusion_line::ExtrusionLine;
use libslic3r::clipper_z_utils::ZPaths;
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionPath, ExtrusionRole};
use libslic3r::layer::LoopNode;
use libslic3r::flow::Flow;
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Point, Polygon};
use libslic3r::layer::LayerRegion;
use libslic3r::perimeter_generator::*;
use libslic3r::print::faithful::{static_config_defaults, Print, PrintRegion, PrintRegionPtr};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::surface::{Surface, SurfaceType};
use std::cell::RefCell;
use std::io::Read;
use std::rc::Rc;

fn hd(v: f64) -> String {
    format!("{:016x}", v.to_bits())
}
fn hb(v: bool) -> &'static str {
    if v {
        "1"
    } else {
        "0"
    }
}
fn pt(p: &Point) -> String {
    format!("{} {}", p.x, p.y)
}
fn poly_s(p: &Polygon) -> String {
    let mut o = p.points.len().to_string();
    for q in &p.points {
        o += &format!(" {}", pt(q));
    }
    o
}
fn polys_s(ps: &[Polygon]) -> String {
    let mut o = ps.len().to_string();
    for p in ps {
        o += &format!(" {}", poly_s(p));
    }
    o
}
fn expoly_s(e: &ExPolygon) -> String {
    let mut o = format!("{} {}", poly_s(&e.contour), e.holes.len());
    for h in &e.holes {
        o += &format!(" {}", poly_s(h));
    }
    o
}
fn expolys_s(es: &[ExPolygon]) -> String {
    let mut o = es.len().to_string();
    for e in es {
        o += &format!(" {}", expoly_s(e));
    }
    o
}
/// gen.cpp `BBOX(b)`: the corners of a box that is defined, "0" alone of one that is not.
fn bbox_s(b: &BoundingBox) -> String {
    if b.is_defined() {
        format!("1 {} {}", pt(&b.min), pt(&b.max))
    } else {
        "0".to_string()
    }
}
/// ExtrusionEntity.hpp:45-70 `enum ExtrusionRole`
fn role_from_int(v: i64) -> ExtrusionRole {
    match v {
        0 => ExtrusionRole::None,
        1 => ExtrusionRole::Perimeter,
        2 => ExtrusionRole::ExternalPerimeter,
        3 => ExtrusionRole::OverhangPerimeter,
        4 => ExtrusionRole::InternalInfill,
        14 => ExtrusionRole::SupportMaterial,
        _ => panic!("role {v}"),
    }
}
fn role_to_int(r: ExtrusionRole) -> i64 {
    match r {
        ExtrusionRole::None => 0,
        ExtrusionRole::Perimeter => 1,
        ExtrusionRole::ExternalPerimeter => 2,
        ExtrusionRole::OverhangPerimeter => 3,
        ExtrusionRole::InternalInfill => 4,
        ExtrusionRole::SupportMaterial => 14,
        other => panic!("role {other:?}"),
    }
}
fn paths_s(paths: &[ExtrusionPath]) -> String {
    let mut o = paths.len().to_string();
    for p in paths {
        o += &format!(" {} {} {}", role_to_int(p.role), hd(p.overhang_degree), p.polyline.points.len());
        for q in &p.polyline.points {
            o += &format!(" {}", pt(q));
        }
    }
    o
}

/// gen.cpp `XPATHS(paths)`: the paths with everything thick_polyline_to_multi_path sets.
fn xpaths_s(paths: &[ExtrusionPath]) -> String {
    let mut o = paths.len().to_string();
    for p in paths {
        o += &format!(
            " {} {} {:08x} {:08x} {} {}",
            role_to_int(p.role),
            hd(p.mm3_per_mm),
            (p.width as f32).to_bits(),
            (p.height as f32).to_bits(),
            hd(p.overhang_degree),
            p.polyline.points.len()
        );
        for q in &p.polyline.points {
            o += &format!(" {}", pt(q));
        }
    }
    o
}

/// gen.cpp `COLL(coll)`
fn coll_s(coll: &ExtrusionEntityCollection) -> String {
    let paths_of = |paths: &[ExtrusionPath]| {
        let mut o = xpaths_s(paths);
        for p in paths {
            o += &format!(" {}", p.customize_flag as i32);
        }
        o
    };
    let mut o = coll.entities.len().to_string();
    for e in &coll.entities {
        match e {
            ExtrusionEntityType::Loop(l) => o += &format!(" L {} {} {}", l.loop_role.0, l.customize_flag as i32, paths_of(&l.paths)),
            ExtrusionEntityType::MultiPath(m) => o += &format!(" M {}", paths_of(&m.paths)),
            _ => o += " ?",
        }
    }
    format!("{o} {} {}", coll.loop_node_range.0, coll.loop_node_range.1)
}
/// gen.cpp `NODES(nodes)`
fn nodes_s(nodes: &[LoopNode]) -> String {
    let mut o = nodes.len().to_string();
    for n in nodes {
        o += &format!(" {} {} {} {} {}", n.node_id, n.loop_id, bbox_s(&n.bbox), hb(n.node_contour.is_loop), n.node_contour.pts.len());
        for i in 0..n.node_contour.pts.len() {
            o += &format!(" {} {}", pt(&n.node_contour.pts[i]), n.node_contour.widths[i]);
        }
    }
    o
}

/// The tokens of the inputs of a line.
struct Tok<'a> {
    t: std::str::SplitWhitespace<'a>,
}
impl<'a> Tok<'a> {
    fn new(s: &'a str) -> Self {
        Tok { t: s.split_whitespace() }
    }
    fn s(&mut self) -> &'a str {
        self.t.next().expect("token")
    }
    fn i(&mut self) -> i64 {
        self.s().parse().expect("integer")
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).expect("double"))
    }
    fn f(&mut self) -> f32 {
        f32::from_bits(u32::from_str_radix(self.s(), 16).expect("float"))
    }
    fn b(&mut self) -> bool {
        self.s() == "1"
    }
    fn poly(&mut self) -> Polygon {
        let n = self.i();
        let mut p = Polygon::new();
        for _ in 0..n {
            let x = self.i();
            let y = self.i();
            p.points.push(Point::new(x, y));
        }
        p
    }
    fn expoly(&mut self) -> ExPolygon {
        let contour = self.poly();
        let nh = self.i();
        let mut holes = Vec::new();
        for _ in 0..nh {
            holes.push(self.poly());
        }
        ExPolygon::with_holes(contour, holes)
    }
    fn expolys(&mut self) -> ExPolygons {
        let n = self.i();
        (0..n).map(|_| self.expoly()).collect()
    }
    /// gen.cpp `FlowCase`: "1 dmr nozzle" or "0 width height nozzle".
    fn flow(&mut self) -> Flow {
        if self.b() {
            let dmr = self.f();
            let nozzle = self.f();
            Flow::bridging_flow(dmr as f64, nozzle as f64)
        } else {
            let width = self.f();
            let height = self.f();
            let nozzle = self.f();
            Flow::new(width as f64, height as f64, nozzle as f64).expect("flow")
        }
    }
    fn zpaths(&mut self) -> ZPaths {
        let n = self.i();
        let mut paths: ZPaths = Vec::new();
        for _ in 0..n {
            let np = self.i();
            let mut path = Vec::new();
            for _ in 0..np {
                let x = self.i();
                let y = self.i();
                let z = self.i();
                path.push((x, y, z));
            }
            paths.push(path);
        }
        paths
    }
    fn polys(&mut self) -> Vec<Polygon> {
        let n = self.i();
        (0..n).map(|_| self.poly()).collect()
    }
    fn paths(&mut self) -> Vec<ExtrusionPath> {
        let n = self.i();
        let mut paths = Vec::new();
        for _ in 0..n {
            let mut p = ExtrusionPath::new(role_from_int(self.i()));
            p.overhang_degree = self.d();
            let np = self.i();
            for _ in 0..np {
                let x = self.i();
                let y = self.i();
                p.polyline.points.push(Point::new(x, y));
            }
            paths.push(p);
        }
        paths
    }
}

/// gen.cpp `set_keys(full, kvs)`: the keys of a case over the defaults.
fn full_config(kvs: &[&str]) -> DynamicPrintConfig {
    let mut full = DynamicPrintConfig::full_print_config();
    for kv in kvs {
        let (key, value) = kv.split_once('=').expect("key=value");
        if key == "extruder_type" {
            // The generator sets this one by value (PrintConfig.hpp:376-380 `enum ExtruderType`).
            let opt = full.option_mut(key, true).expect("extruder_type").expect("extruder_type");
            let opt = opt.as_any_mut().downcast_mut::<ConfigOptionEnumsGeneric>().expect("ConfigOptionEnumsGeneric");
            opt.values = value.split(',').map(|v| if v == "Bowden" { 1 } else { 0 }).collect();
            continue;
        }
        let mut ctxt = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable);
        full.set_deserialize(key, value, &mut ctxt, false).unwrap_or_else(|e| panic!("{key}={value}: {e:?}"));
    }
    full
}

/// `T config; config.apply(full, true);` of the static class `class_name`.
fn static_config(class_name: &str, full: &DynamicPrintConfig) -> DynamicPrintConfig {
    let mut config = static_config_defaults(class_name);
    config.apply(full, true).unwrap_or_else(|e| panic!("{class_name}: {e:?}"));
    config
}

/// What a "cfg" line sets up: gen.cpp `run_configs`.
struct Cfg {
    multi_nozzle_diameter_mode: bool,
    print: Print,
    region_config: DynamicPrintConfig,
    object_config: DynamicPrintConfig,
}

fn region_index(regions: &[PrintRegionPtr], r: &PrintRegionPtr) -> i64 {
    regions.iter().position(|x| Rc::ptr_eq(x, r)).map(|i| i as i64).unwrap_or(-1)
}

/// gen.cpp: a LayerRegion of the region with the expolygons as the surfaces of its slices.
fn layer_region_of(es: &ExPolygons) -> LayerRegion {
    let mut layer_region = LayerRegion::new(0, 0);
    for e in es {
        layer_region.slices.surfaces.push(Surface::new(SurfaceType::Internal, e.clone()));
    }
    layer_region
}

fn perimeter_regions_s(regions: &[PrintRegionPtr], prs: &[PerimeterRegion]) -> String {
    let mut o = String::new();
    for pr in prs {
        o += &format!(" {} {} {}", region_index(regions, &pr.region), expolys_s(&pr.expolygons), bbox_s(&pr.bbox));
    }
    o
}

fn read_vectors() -> Vec<String> {
    if let Ok(path) = std::env::var("PERIMETER_GENERATOR_PARITY_VECTORS") {
        let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
        return text.lines().map(|l| l.to_string()).collect();
    }
    let path = format!("{}/tests/data/perimeter_generator/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).unwrap_or_else(|e| panic!("{path}: {e}"));
    text.lines().map(|l| l.to_string()).collect()
}

#[test]
fn perimeter_generator_native_parity() {
    let expected = read_vectors();
    let mut lines: Vec<String> = Vec::with_capacity(expected.len());
    let mut cfg: Option<Cfg> = None;
    let mut region_configs: Vec<DynamicPrintConfig> = Vec::new();
    let mut regions: Vec<PrintRegionPtr> = Vec::new();

    for line in &expected {
        if let Some(rest) = line.strip_prefix("cfg\t") {
            let fields: Vec<&str> = rest.split('\t').collect();
            let full = full_config(&fields[1..]);
            let mut print = Print::new();
            print.m_config = static_config("PrintConfig", &full);
            cfg = Some(Cfg {
                multi_nozzle_diameter_mode: fields[0] == "1",
                print,
                region_config: static_config("PrintRegionConfig", &full),
                object_config: static_config("PrintObjectConfig", &full),
            });
            lines.push(line.clone());
            continue;
        }
        if let Some(rest) = line.strip_prefix("rcfg\t") {
            let fields: Vec<&str> = rest.split('\t').collect();
            let index: usize = fields[0].parse().expect("index");
            assert_eq!(index, region_configs.len());
            let config = static_config("PrintRegionConfig", &full_config(&fields[1..]));
            regions.push(Rc::new(RefCell::new(PrintRegion::new(config.clone()))));
            region_configs.push(config);
            lines.push(line.clone());
            continue;
        }
        let (head, _) = line.split_once(" =>").unwrap_or_else(|| panic!("no result in {line}"));
        let (what, inputs) = head.split_once(' ').unwrap_or((head, ""));
        let mut t = Tok::new(inputs);
        let result: String = match what {
            "lowpass" => {
                let mut paths = t.paths();
                lowpass_filter_by_paths_overhang_degree(&mut paths);
                paths_s(&paths)
            }
            "smooth" => {
                let mut paths = t.paths();
                smooth_overhang_level(&mut paths);
                paths_s(&paths)
            }
            "flags" => {
                let e = t.expoly();
                let contour_flag = t.b();
                let nf = t.i();
                let holes_flag: Vec<i32> = (0..nf).map(|_| t.i() as i32).collect();
                let npre = t.i();
                let mut flags_out: Vec<i32> = (0..npre).map(|_| t.i() as i32).collect();
                let polygons = to_polygons_with_flag(&e, contour_flag, &holes_flag, &mut flags_out);
                let mut o = format!("{} {}", polys_s(&polygons), flags_out.len());
                for f in &flags_out {
                    o += &format!(" {f}");
                }
                o
            }
            "loop" => {
                let depth = t.i() as usize;
                let is_contour = t.b();
                let nc = t.i();
                let square = |side: i64| Polygon::from_points(vec![Point::new(0, 0), Point::new(side, 0), Point::new(side, side), Point::new(0, side)]);
                let mut l = PerimeterGeneratorLoop::new(square(1000), depth, is_contour, false, 0.);
                for _ in 0..nc {
                    let child_is_contour = t.b();
                    l.children.push(PerimeterGeneratorLoop::new(square(500), depth + 1, child_is_contour, false, 0.));
                }
                format!("{} {}", hb(l.is_external()), hb(l.is_internal_contour()))
            }
            "overhang_speed" => {
                let c = cfg.as_ref().expect("cfg");
                hb(is_enable_overhang_speed(&c.print, &c.region_config)).to_string()
            }
            "fuzzy_slowdown" => {
                let c = cfg.as_ref().expect("cfg");
                let perimeter_regions_empty = t.b();
                hb(fuzzy_skin_allows_overhang_slowdown(&c.region_config, perimeter_regions_empty)).to_string()
            }
            "wall_loops" => {
                let c = cfg.as_ref().expect("cfg");
                PerimeterGenerator::effective_wall_loops(&c.print.m_config, &c.region_config, c.multi_nozzle_diameter_mode).to_string()
            }
            "dist_boundary" => {
                let c = cfg.as_ref().expect("cfg");
                let width = t.d();
                let b = PerimeterGenerator::dist_boundary(&c.print.m_config, &c.region_config, width);
                format!("{} {}", hd(b.0), hd(b.1))
            }
            "lower_series" => {
                let c = cfg.as_ref().expect("cfg");
                let has_lower = t.b();
                let width = t.f();
                let lower = t.expolys();
                let series =
                    PerimeterGenerator::generate_lower_polygons_series(&c.print.m_config, &c.region_config, if has_lower { Some(&lower) } else { None }, width);
                let mut o = series.len().to_string();
                for ps in &series {
                    o += &format!(" {}", polys_s(ps));
                }
                o
            }
            "compat" => {
                let i = t.i() as usize;
                let j = t.i() as usize;
                hb(PerimeterRegion::has_compatible_perimeter_regions(&region_configs[i], &region_configs[j])).to_string()
            }
            "region_new" => {
                let r = t.i() as usize;
                let es = t.expolys();
                let pr = PerimeterRegion::new(regions[r].clone(), &layer_region_of(&es));
                perimeter_regions_s(&regions, std::slice::from_ref(&pr)).trim_start().to_string()
            }
            "merge" => {
                let n = t.i();
                let mut prs: PerimeterRegions = Vec::new();
                for _ in 0..n {
                    let r = t.i() as usize;
                    let es = t.expolys();
                    prs.push(PerimeterRegion::new(regions[r].clone(), &layer_region_of(&es)));
                }
                PerimeterRegion::merge_compatible_perimeter_regions(&mut prs);
                format!("{}{}", prs.len(), perimeter_regions_s(&regions, &prs))
            }
            "bridge_wall" => {
                let flow = t.flow();
                let role = role_from_int(t.i());
                let path_overhang = t.zpaths();
                let mut paths: Vec<ExtrusionPath> = Vec::new();
                detect_brigde_wall_arachne(&mut paths, &path_overhang, role, &flow);
                xpaths_s(&paths)
            }
            "traverse" => {
                let c = cfg.as_ref().expect("cfg");
                let layer_id = t.i() as i32;
                let starts_at_object_base = t.b();
                let slice_z = t.d();
                let perimeter_flow = t.flow();
                let ext_perimeter_flow = t.flow();
                let overhang_flow = t.flow();
                let nodes_before = t.i() as usize;
                let lower_slices_polygons = t.polys();
                let n = t.i();
                let mut lines: Vec<ExtrusionLine> = Vec::new();
                let mut contours: Vec<bool> = Vec::new();
                for _ in 0..n {
                    let inset_idx = t.i() as usize;
                    let is_odd = t.b();
                    let is_closed = t.b();
                    contours.push(t.b());
                    let nj = t.i();
                    let mut line = ExtrusionLine::with_closed(inset_idx, is_odd, is_closed);
                    for _ in 0..nj {
                        let x = t.i();
                        let y = t.i();
                        let w = t.i();
                        let flag = t.b();
                        line.junctions.push(ExtrusionJunction::with_hole_compensation(Point::new(x, y), w, inset_idx, flag));
                    }
                    lines.push(line);
                }
                // gen.cpp: the nodes of the islands before this one.
                let mut loop_nodes: Vec<LoopNode> = (0..nodes_before).map(|i| LoopNode::new(i, i, BoundingBox::new())).collect();
                let members = PerimeterGeneratorArachneMembers::from_configs(
                    &c.print,
                    &c.region_config,
                    &c.object_config,
                    true,
                    layer_id,
                    starts_at_object_base,
                    slice_z,
                    perimeter_flow,
                    ext_perimeter_flow,
                    overhang_flow,
                    0.4,
                    c.multi_nozzle_diameter_mode,
                    lower_slices_polygons,
                );
                let mut pg_extrusions: Vec<PerimeterGeneratorArachneExtrusion> = lines
                    .iter_mut()
                    .zip(contours.iter())
                    .map(|(extrusion, is_contour)| PerimeterGeneratorArachneExtrusion { extrusion, is_contour: *is_contour, fuzzify: false })
                    .collect();
                // Fuzzy skin is off in every case of the generator (its random source cannot be
                // repeated) and there are no perimeter regions: FuzzySkin.cpp:241-247 hands the
                // extrusion back as it is.
                let coll = traverse_extrusions(&members, &mut loop_nodes, &mut pg_extrusions, &|extrusion, _, _, _, _| extrusion.clone());
                format!("{} {}", coll_s(&coll), nodes_s(&loop_nodes))
            }
            other => panic!("unknown line {other}"),
        };
        lines.push(format!("{head} => {result}"));
    }

    if let Ok(path) = std::env::var("PERIMETER_GENERATOR_PARITY_DUMP") {
        let _ = std::fs::write(path, lines.join("\n"));
    }
    let mut mismatches = 0usize;
    let mut by_kind: std::collections::BTreeMap<String, (usize, usize)> = std::collections::BTreeMap::new();
    for (k, (e, l)) in expected.iter().zip(lines.iter()).enumerate() {
        let kind = e.split(|c| c == ' ' || c == '\t').next().unwrap_or("").to_string();
        let entry = by_kind.entry(kind).or_insert((0, 0));
        entry.0 += 1;
        if e != l {
            entry.1 += 1;
            mismatches += 1;
            if mismatches <= 12 {
                let cut = |s: &str| {
                    let r = s.split_once(" => ").map(|x| x.1).unwrap_or(s);
                    if r.len() > 600 {
                        format!("{}...", &r[..600])
                    } else {
                        r.to_string()
                    }
                };
                let head = e.split_once(" => ").map(|x| x.0).unwrap_or(e);
                let head = if head.len() > 300 { format!("{}...", &head[..300]) } else { head.to_string() };
                eprintln!("line {} {}:\n  C++:  {}\n  Rust: {}", k + 1, head, cut(e), cut(l));
            }
        }
    }
    for (kind, (n, bad)) in &by_kind {
        eprintln!("{kind}: {n} lines, {bad} differ");
    }
    eprintln!("perimeter_generator parity: {} lines, {} mismatches", expected.len(), mismatches);
    assert_eq!(lines.len(), expected.len());
    assert_eq!(mismatches, 0, "{mismatches} of {} lines differ from the pin", expected.len());
}

// ---------------------------------------------------------------------------------------------
// The whole of process_classic and process_arachne: LayerRegion::make_perimeters of a layer
// ---------------------------------------------------------------------------------------------
//
// tests/data/perimeter_generator/process_vectors.txt.gz, made by gen.cpp `run_process`: a line
// "pcfg<TAB>tag<TAB>key=value..." holds the options the walls read as the pin's Print holds them after
// `Print::apply`, a line "proc <layer> => <flows> | <loops> | <gap fill> | <fill surfaces> |
// <fill_no_overlap> | <loop nodes> | <islands>" one call of the pin's `LayerRegion::make_perimeters`
// (PerimeterGenerator::process_classic or process_arachne). A long result is "#" and the FNV-1a hash
// of its text unless the generator ran with "full". The test builds the configs of this crate from
// the options through their `set_deserialize`, as the slicing path does, and calls the live
// `LayerRegion::make_perimeters_with`.
//
// `PERIMETER_GENERATOR_PROCESS_VECTORS` names a file of the generator to read instead of the committed
// one, `PG_PROC_FILTER` a substring of the tags to run, `PG_PROC_SHOW` how many differing results to
// print (with a file of full results), `PG_PROC_NO_COUNTERBORE` runs the counterbore cases without the
// counterbore hole bridging (the cases that then differ are those `process_no_bridge` changes).

fn fnv(s: &str) -> String {
    let mut h: u64 = 1469598103934665603;
    for c in s.bytes() {
        h ^= c as u64;
        h = h.wrapping_mul(1099511628211);
    }
    format!("{h:016x}")
}

/// ExtrusionEntity.hpp:45-70 `enum ExtrusionRole`: the declaration order of both sides is the same.
fn role_int(r: ExtrusionRole) -> i64 {
    r as i64
}

/// gen.cpp `WPATHS(paths)`
fn wpaths_s(paths: &[ExtrusionPath]) -> String {
    let mut o = paths.len().to_string();
    for p in paths {
        o += &format!(
            " {} {} {:08x} {:08x} {} {} {} {}",
            role_int(p.role),
            hd(p.mm3_per_mm),
            (p.width as f32).to_bits(),
            (p.height as f32).to_bits(),
            hd(p.overhang_degree),
            p.curve_degree,
            p.customize_flag as i32,
            p.polyline.points.len()
        );
        for q in &p.polyline.points {
            o += &format!(" {}", pt(q));
        }
    }
    o
}

/// gen.cpp `leaves(coll, o, n)`
fn leaves(coll: &ExtrusionEntityCollection, o: &mut String, n: &mut usize) {
    for e in &coll.entities {
        match e {
            ExtrusionEntityType::Collection(c) => leaves(c, o, n),
            ExtrusionEntityType::Loop(l) => {
                *o += &format!(" L {} {} {}", l.loop_role.0, l.customize_flag as i32, wpaths_s(&l.paths));
                *n += 1;
            }
            ExtrusionEntityType::MultiPath(m) => {
                *o += &format!(" M {}", wpaths_s(&m.paths));
                *n += 1;
            }
            ExtrusionEntityType::Path(p) => {
                *o += &format!(" P {}", wpaths_s(std::slice::from_ref(p)));
                *n += 1;
            }
        }
    }
}
/// gen.cpp `LEAVES(coll)`
fn leaves_s(coll: &ExtrusionEntityCollection) -> String {
    let mut o = String::new();
    let mut n = 0usize;
    leaves(coll, &mut o, &mut n);
    format!("{n}{o}")
}

/// gen.cpp `ISLANDS(coll)`: per top-level entity of the walls the number of its leaves and its
/// loop-node range (an island collection), or "1 0 0" (a wall at the top level).
fn islands_s(coll: &ExtrusionEntityCollection) -> String {
    let mut o = coll.entities.len().to_string();
    for e in &coll.entities {
        match e {
            ExtrusionEntityType::Collection(c) => {
                let mut t = String::new();
                let mut n = 0usize;
                leaves(c, &mut t, &mut n);
                o += &format!(" {n} {} {}", c.loop_node_range.0, c.loop_node_range.1);
            }
            _ => o += " 1 0 0",
        }
    }
    o
}

/// gen.cpp `PNODES(nodes)`
fn pnodes_s(nodes: &[LoopNode]) -> String {
    let mut o = nodes.len().to_string();
    for n in nodes {
        o += &format!(" {} {} {} {} {}", n.node_id, n.loop_id, bbox_s(&n.bbox), hb(n.node_contour.is_loop), n.node_contour.pts.len());
        for q in &n.node_contour.pts {
            o += &format!(" {}", pt(q));
        }
        o += &format!(" {}", n.node_contour.widths.len());
        for w in &n.node_contour.widths {
            o += &format!(" {w}");
        }
    }
    o
}

fn read_process_vectors() -> Vec<String> {
    if let Ok(path) = std::env::var("PERIMETER_GENERATOR_PROCESS_VECTORS") {
        let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
        return text.lines().map(|l| l.to_string()).collect();
    }
    let path = format!("{}/tests/data/perimeter_generator/process_vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).unwrap_or_else(|e| panic!("{path}: {e}"));
    text.lines().map(|l| l.to_string()).collect()
}

/// The options of a "pcfg" line and the configs of this crate made of them.
struct ProcCfg {
    tag: String,
    kv: std::collections::BTreeMap<String, String>,
    print_config: std::sync::Arc<libslic3r::print_config::PrintConfig>,
    object_config: std::sync::Arc<libslic3r::print_config::PrintObjectConfig>,
    region: std::sync::Arc<libslic3r::print_region::PrintRegion>,
}

fn proc_cfg(rest: &str) -> ProcCfg {
    let fields: Vec<&str> = rest.split('\t').collect();
    let mut print_config = libslic3r::print_config::PrintConfig::default();
    let mut object_config = libslic3r::print_config::PrintObjectConfig::default();
    let mut region_config = libslic3r::region_config::PrintRegionConfig::default();
    let mut kv = std::collections::BTreeMap::new();
    for f in &fields[1..] {
        let (key, value) = f.split_once('=').expect("key=value");
        kv.insert(key.to_string(), value.to_string());
        // The project's values of the options with a value per extruder or filament are lists; the
        // slicing path hands the first one over (app_slice.rs `load_bambustudio_settings`).
        let first = match key {
            "nozzle_diameter" | "gap_infill_speed" | "enable_overhang_speed" => value.split(',').next().unwrap_or(value),
            _ => value,
        };
        print_config.set_deserialize(key, first);
        object_config.set_deserialize(key, first);
        region_config.set_deserialize(key, first);
    }
    ProcCfg {
        tag: fields[0].to_string(),
        kv,
        print_config: std::sync::Arc::new(print_config),
        object_config: std::sync::Arc::new(object_config),
        region: std::sync::Arc::new(libslic3r::print_region::PrintRegion::new(region_config)),
    }
}

/// The first token two texts differ in, with the tokens around it.
fn first_difference(a: &str, b: &str) -> String {
    let ta: Vec<&str> = a.split(' ').collect();
    let tb: Vec<&str> = b.split(' ').collect();
    let k = ta.iter().zip(tb.iter()).position(|(x, y)| x != y).unwrap_or(ta.len().min(tb.len()));
    let from = k.saturating_sub(12);
    let cut = |t: &[&str]| t[from.min(t.len())..(k + 14).min(t.len())].join(" ");
    // The entity the token is in: the markers before it.
    let entity = ta[..k.min(ta.len())].iter().filter(|x| matches!(**x, "L" | "M" | "P")).count();
    format!("token {k} of {} / {} (entity {entity})\n      C++:  {}\n      Rust: {}", ta.len(), tb.len(), cut(&ta), cut(&tb))
}

#[test]
fn perimeter_generator_process_native_parity() {
    use libslic3r::flow::FlowRole;
    use libslic3r::print_config::enums::CounterboreHoleBridgingOption;
    let expected = read_process_vectors();
    let filter = std::env::var("PG_PROC_FILTER").ok();
    let show: usize = std::env::var("PG_PROC_SHOW").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    let only_case: Option<usize> = std::env::var("PG_PROC_CASE").ok().and_then(|v| v.parse().ok());
    let no_counterbore = std::env::var("PG_PROC_NO_COUNTERBORE").is_ok();
    // "islands": the collection per island of the walls (PerimeterGenerator.cpp:1340-1342, 1837-1838),
    // as LayerRegion::perimeter_island_collections rebuilds it (gate LAYER_REGION_PERIMETER_ISLANDS).
    const PARTS: [&str; 7] = ["flows", "loops", "gap_fill", "fill_surfaces", "fill_no_overlap", "loop_nodes", "islands"];
    // Per tag: the cases and, per part, those that differ.
    let mut stats: Vec<(String, usize, [usize; 7])> = Vec::new();
    let mut cfg: Option<ProcCfg> = None;
    let mut shown = 0usize;
    let mut case_in_tag = 0usize;
    for (line_no, line) in expected.iter().enumerate() {
        if let Some(rest) = line.strip_prefix("pcfg\t") {
            let c = proc_cfg(rest);
            stats.push((c.tag.clone(), 0, [0; 7]));
            cfg = Some(c);
            case_in_tag = 0;
            continue;
        }
        let Some(rest) = line.strip_prefix("proc ") else { panic!("unknown line {}", line_no + 1) };
        let c = cfg.as_ref().expect("pcfg");
        case_in_tag += 1;
        if filter.as_ref().is_some_and(|f| !c.tag.contains(f.as_str())) {
            continue;
        }
        if only_case.is_some_and(|k| k != case_in_tag - 1) {
            continue;
        }
        let (inputs, results) = rest.split_once(" => ").expect("results");
        let mut t = Tok::new(inputs);
        let layer_id = t.i() as usize;
        let height = t.d();
        let print_z = t.d();
        let _slice_z = t.d();
        let n = t.i();
        let mut slices = libslic3r::surface_collection::SurfaceCollection::new();
        let mut extra: Vec<usize> = Vec::new();
        for _ in 0..n {
            extra.push(t.i() as usize);
            let mut surface = Surface::new(SurfaceType::Internal, t.expoly());
            surface.extra_perimeters = *extra.last().unwrap();
            slices.surfaces.push(surface);
        }
        let has_lower = t.b();
        let lower = t.expolys();
        let has_upper = t.b();
        let upper = t.expolys();

        let mut layerm = LayerRegion::new(layer_id, 0);
        layerm.set_config_hierarchy(c.region.clone(), c.object_config.clone(), c.print_config.clone());
        layerm.lower_slices = if has_lower { Some(lower) } else { None };
        layerm.upper_slices = if has_upper { Some(upper) } else { None };
        layerm.slices = slices.clone();
        let kv = &c.kv;
        let patch = |pc: &mut PerimeterConfig| {
            // The options the configs of this crate's layers do not hold.
            pc.top_one_wall = kv["top_one_wall_type"] == "all top";
            pc.top_area_threshold = kv["top_area_threshold"].trim_end_matches('%').parse().expect("top_area_threshold");
            pc.precise_outer_wall = kv["precise_outer_wall"] == "1";
            pc.alternate_extra_wall = kv["alternate_extra_wall"] == "1";
            pc.infill_wall_overlap_percent = kv["infill_wall_overlap"].trim_end_matches('%').parse().expect("infill_wall_overlap");
            pc.brim_outer_only = kv["brim_type"] == "outer_only" && kv["brim_width"].parse::<f64>().expect("brim_width") > 0.;
            pc.counterbore_hole_bridging = match kv["counterbore_hole_bridging"].as_str() {
                "none" => CounterboreHoleBridgingOption::ChbNone,
                "partiallybridge" => CounterboreHoleBridgingOption::ChbBridges,
                "sacrificiallayer" => CounterboreHoleBridgingOption::ChbFilled,
                other => panic!("counterbore_hole_bridging {other}"),
            };
            // To see what `process_no_bridge` does to the cases: without it they differ from the pin.
            if no_counterbore {
                pc.counterbore_hole_bridging = CounterboreHoleBridgingOption::ChbNone;
            }
        };
        layerm.make_perimeters_with(&slices, height, layer_id, print_z, &patch).expect("make_perimeters");

        let mut flows = String::new();
        let thick_bridges = kv["thick_bridges"] == "1";
        let list = [
            layerm.flow(FlowRole::Perimeter, height),
            layerm.flow(FlowRole::ExternalPerimeter, height),
            layerm.flow(FlowRole::SolidInfill, height),
            layerm.bridging_flow(FlowRole::Perimeter, thick_bridges, height),
        ];
        for f in list {
            let f = f.expect("flow");
            if !flows.is_empty() {
                flows += " ";
            }
            flows += &format!(
                "{:08x} {:08x} {:08x} {}",
                (f.width() as f32).to_bits(),
                (f.height() as f32).to_bits(),
                (f.spacing() as f32).to_bits(),
                hd(f.mm3_per_mm().unwrap_or(-1.))
            );
        }
        let fill: ExPolygons = layerm.fill_surfaces.surfaces.iter().map(|s| s.expolygon.clone()).collect();
        let mine = [
            flows,
            leaves_s(&layerm.perimeters),
            leaves_s(&layerm.thin_fills),
            expolys_s(&fill),
            expolys_s(&layerm.fill_no_overlap_expolygons),
            pnodes_s(&layerm.loop_nodes_out),
            islands_s(&layerm.perimeter_island_collections()),
        ];
        let theirs: Vec<&str> = results.split(" | ").collect();
        assert!(theirs.len() >= 7, "line {}: {} results", line_no + 1, theirs.len());
        let entry = stats.last_mut().unwrap();
        entry.1 += 1;
        let mut header_printed = false;
        for (k, part) in PARTS.iter().enumerate() {
            let equal = match theirs[k].strip_prefix('#') {
                Some(hash) => fnv(&mine[k]) == hash,
                None => mine[k] == theirs[k],
            };
            if !equal {
                entry.2[k] += 1;
                if shown < show && !theirs[k].starts_with('#') {
                    if !header_printed {
                        eprintln!("line {} {} case {} (layer {layer_id}, {n} islands, lower {has_lower}, upper {has_upper}):", line_no + 1, c.tag, case_in_tag - 1);
                        header_printed = true;
                    }
                    eprintln!("    {part}: {}", first_difference(theirs[k], &mine[k]));
                }
            }
        }
        if header_printed {
            shown += 1;
        }
    }
    let mut total = [0usize; 7];
    let mut cases = 0usize;
    eprintln!("{:<36} {:>5}  {}", "tag", "cases", PARTS.join(" "));
    for (tag, n, bad) in &stats {
        if *n == 0 {
            continue;
        }
        cases += n;
        for k in 0..7 {
            total[k] += bad[k];
        }
        eprintln!("{tag:<36} {n:>5}  {}", bad.iter().map(|b| format!("{b:>3}")).collect::<Vec<_>>().join(" "));
    }
    eprintln!("perimeter_generator process parity: {cases} cases; differing {}", PARTS.iter().zip(total.iter()).map(|(p, b)| format!("{p} {b}")).collect::<Vec<_>>().join(", "));
    // The classic walls (`PerimeterGenerator::process_classic`, gate PG_CLASSIC_PIN) and the Arachne walls
    // (`PerimeterGenerator::process_arachne`, gate PG_ARACHNE_PIN; `scaled<coord_t>(float)` of the wall
    // parameters, gate ARACHNE_SCALED_FLOAT) are equal to the pin in every case, with the counterbore hole
    // bridging of `process_no_bridge` among them.
    // "islands" with the gate LAYER_REGION_PERIMETER_ISLANDS on (R932).
    let n_asserted = if std::env::var("LAYER_REGION_PERIMETER_ISLANDS").as_deref() == Ok("0") { 6 } else { 7 };
    for (gate, prefix) in [("PG_CLASSIC_PIN", "classic"), ("PG_ARACHNE_PIN", "arachne")] {
        if std::env::var(gate).as_deref() == Ok("0") || (prefix == "arachne" && std::env::var("ARACHNE_SCALED_FLOAT").as_deref() == Ok("0")) {
            continue;
        }
        let differing: Vec<String> = stats
            .iter()
            .filter(|(tag, n, bad)| tag.starts_with(prefix) && !(no_counterbore && tag.contains("counterbore")) && *n > 0 && bad.iter().take(n_asserted).sum::<usize>() > 0)
            .map(|(tag, _, bad)| format!("{tag} {bad:?}"))
            .collect();
        assert!(differing.is_empty(), "{prefix} cases differ from the pin: {}", differing.join("; "));
    }
}

// ---------------------------------------------------------------------------------------------
// Layer::make_perimeters on a layer with several regions of a real Print
// ---------------------------------------------------------------------------------------------
//
// tests/data/perimeter_generator/layer_groups_vectors.txt.gz, made by gen.cpp `run_layer_groups`
// (`gen groups <file>`): the object has PARAMETER_MODIFIER volumes with options of their own (other wall
// counts, widths, speeds, wall sequence, thin walls, infill density, Arachne), `Print::apply` makes a
// region of each distinct config. A line "lcfg<TAB>tag<TAB>region<TAB>key=value..." holds the options of
// one region as the pin holds them, a line "lgrp <layer> ... => ..." one call of the pin's
// `Layer::make_perimeters` (Layer.cpp:202-408) on a layer with one LayerRegion per region: per region
// the number of perimeter and thin fill entities, the perimeters, the thin fills, fill_expolygons and
// fill_no_overlap_expolygons (a long result is "#" and the FNV-1a hash of its text). Which regions share
// a perimeter pass shows in the counts: a region merged into an earlier one keeps none.
// The test calls the live `Layer::make_perimeters`. `LAYER_GROUPS_VECTORS` names a file of the
// generator to read instead of the committed one, `LAYER_GROUPS_SHOW` how many differing results to
// print (with a file of full results).

fn read_layer_groups_vectors() -> Vec<String> {
    if let Ok(path) = std::env::var("LAYER_GROUPS_VECTORS") {
        let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
        return text.lines().map(|l| l.to_string()).collect();
    }
    let path = format!("{}/tests/data/perimeter_generator/layer_groups_vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).unwrap_or_else(|e| panic!("{path}: {e}"));
    text.lines().map(|l| l.to_string()).collect()
}

#[test]
fn layer_make_perimeters_groups_native_parity() {
    let expected = read_layer_groups_vectors();
    let show: usize = std::env::var("LAYER_GROUPS_SHOW").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    // "pass": whether the region kept walls of its own (no: merged into an earlier region's pass, or no
    // slices); "islands": the number of top-level entities of perimeters and thin_fills. The live
    // LayerRegion::make_perimeters stores the walls of the islands one after the other (layer.rs, "The
    // islands of `loops` one after the other") where the pin keeps a collection per island
    // (PerimeterGenerator.cpp:1342, 1838); LayerRegion::perimeter_island_collections rebuilds the pin's
    // collections from what the gate LAYER_REGION_PERIMETER_ISLANDS records (R932).
    const PARTS: [&str; 6] = ["pass", "perimeters", "thin_fills", "fill_expolygons", "fill_no_overlap", "islands"];
    let mut merged_regions = 0usize;
    let mut cfgs: Vec<ProcCfg> = Vec::new();
    let mut cfg_tag = String::new();
    // Per tag: the cases, the regions compared and, per part, the regions that differ.
    let mut stats: Vec<(String, usize, usize, [usize; 6])> = Vec::new();
    let mut shown = 0usize;
    for (line_no, line) in expected.iter().enumerate() {
        if let Some(rest) = line.strip_prefix("lcfg\t") {
            let fields: Vec<&str> = rest.split('\t').collect();
            if fields[0] != cfg_tag {
                cfg_tag = fields[0].to_string();
                cfgs.clear();
                stats.push((cfg_tag.clone(), 0, 0, [0; 6]));
            }
            // The speeds are lists at the pin (a value per process config); the slicing path hands the
            // first one over (app_slice.rs `load_bambustudio_settings`).
            let mut text = fields[0].to_string();
            for f in &fields[2..] {
                let (key, value) = f.split_once('=').expect("key=value");
                let value = if key.ends_with("_speed") { value.split(',').next().unwrap_or(value) } else { value };
                text += &format!("\t{key}={value}");
            }
            let mut c = proc_cfg(&text);
            // PrintRegionConfig::set_deserialize takes "wall_filament" with the gate
            // REGION_CONFIG_WALL_FILAMENT (R932 opt-in, R933 on unless =0; checked here: the regions of the 'filaments' case);
            // otherwise the field is set as the slicing path sets it on the regions it makes (print.rs,
            // `cfg.wall_filament = extruder_id`).
            if let Some(w) = c.kv.get("wall_filament").and_then(|v| v.parse::<usize>().ok()) {
                if std::env::var("REGION_CONFIG_WALL_FILAMENT").as_deref() != Ok("0") {
                    assert_eq!(c.region.config().wall_filament, w, "line {}: wall_filament by set_deserialize", line_no + 1);
                }
                let mut region_config = c.region.config().clone();
                region_config.wall_filament = w;
                c.region = std::sync::Arc::new(libslic3r::print_region::PrintRegion::new(region_config));
            }
            cfgs.push(c);
            continue;
        }
        let Some(rest) = line.strip_prefix("lgrp ") else { panic!("unknown line {}", line_no + 1) };
        let (inputs, results) = rest.split_once(" => ").expect("results");
        let mut t = Tok::new(inputs);
        let layer_id = t.i() as usize;
        let height = t.d();
        let print_z = t.d();
        let slice_z = t.d();
        let nreg = t.i() as usize;
        assert_eq!(nreg, cfgs.len(), "line {}", line_no + 1);
        let mut region_slices: Vec<libslic3r::surface_collection::SurfaceCollection> = Vec::new();
        for _ in 0..nreg {
            let n = t.i();
            let mut slices = libslic3r::surface_collection::SurfaceCollection::new();
            for _ in 0..n {
                let extra = t.i() as usize;
                let mut surface = Surface::new(SurfaceType::Internal, t.expoly());
                surface.extra_perimeters = extra;
                slices.surfaces.push(surface);
            }
            region_slices.push(slices);
        }
        let has_lower = t.b();
        let lower = t.expolys();
        let has_upper = t.b();
        let upper = t.expolys();
        let mut layer = libslic3r::layer::Layer::new(layer_id, 0, height, print_z, slice_z);
        let has_slices: Vec<bool> = region_slices.iter().map(|s| !s.surfaces.is_empty()).collect();
        for (r, slices) in region_slices.into_iter().enumerate() {
            let c = &cfgs[r];
            let mut layerm = LayerRegion::new(layer_id, r);
            layerm.set_config_hierarchy(c.region.clone(), c.object_config.clone(), c.print_config.clone());
            layerm.lower_slices = if has_lower { Some(lower.clone()) } else { None };
            layerm.upper_slices = if has_upper { Some(upper.clone()) } else { None };
            layerm.slices = slices;
            layer.add_region(layerm);
        }
        layer.make_perimeters(None).expect("make_perimeters");
        let theirs: Vec<&str> = results.split(" | ").collect();
        assert_eq!(theirs.len(), 5 * nreg, "line {}", line_no + 1);
        let entry = stats.last_mut().unwrap();
        entry.1 += 1;
        for (r, layerm) in layer.regions().iter().enumerate() {
            let pin_counts = theirs[5 * r];
            let pin_pass = pin_counts != "0 0";
            if has_slices[r] && !pin_pass {
                merged_regions += 1;
            }
            let mine_pass = !layerm.perimeters.entities.is_empty() || !layerm.thin_fills.entities.is_empty();
            let mine = [
                (mine_pass as i32).to_string(),
                leaves_s(&layerm.perimeters),
                leaves_s(&layerm.thin_fills),
                expolys_s(&layerm.fill_expolygons),
                expolys_s(&layerm.fill_no_overlap_expolygons),
                format!("{} {}", layerm.perimeter_island_collections().entities.len(), layerm.thin_fills.entities.len()),
            ];
            let pin_pass_s = (pin_pass as i32).to_string();
            entry.2 += 1;
            for (k, part) in PARTS.iter().enumerate() {
                let th = match k {
                    0 => pin_pass_s.as_str(),
                    5 => pin_counts,
                    _ => theirs[5 * r + k],
                };
                let equal = match th.strip_prefix('#') {
                    Some(hash) => fnv(&mine[k]) == hash,
                    None => mine[k] == th,
                };
                if !equal {
                    entry.3[k] += 1;
                    if shown < show {
                        shown += 1;
                        let detail = if th.starts_with('#') {
                            format!("mine {}", &mine[k][..mine[k].len().min(200)])
                        } else if th.len() < 40 {
                            format!("pin '{th}' mine '{}'", mine[k])
                        } else {
                            first_difference(th, &mine[k])
                        };
                        eprintln!("line {} {} layer {layer_id} region {r} {part}: {detail}", line_no + 1, entry.0);
                    }
                }
            }
        }
    }
    let mut total = [0usize; 6];
    eprintln!("{:<12} {:>5} {:>7}  {}", "tag", "cases", "regions", PARTS.join(" "));
    for (tag, n, regions, bad) in &stats {
        for k in 0..6 {
            total[k] += bad[k];
        }
        eprintln!("{tag:<12} {n:>5} {regions:>7}  {}", bad.iter().map(|b| format!("{b:>3}")).collect::<Vec<_>>().join(" "));
    }
    let cases: usize = stats.iter().map(|s| s.1).sum();
    let regions: usize = stats.iter().map(|s| s.2).sum();
    eprintln!(
        "layer make_perimeters groups parity: {cases} layers, {regions} regions ({merged_regions} with slices merged into an earlier region's pass); differing {}",
        PARTS.iter().zip(total.iter()).map(|(p, b)| format!("{p} {b}")).collect::<Vec<_>>().join(", ")
    );
    // Which regions share a pass (Layer.cpp:237-268), the walls, the thin fills and the fill surfaces split
    // back among the regions (Layer.cpp:393-404) are equal to the pin in every region.
    assert!(cases > 0 && merged_regions > 0, "no layer merged regions");
    assert_eq!(total[..5], [0usize; 5], "Layer::make_perimeters differs from the pin");
    // R932: the walls' collection per island (gate LAYER_REGION_PERIMETER_ISLANDS).
    if std::env::var("LAYER_REGION_PERIMETER_ISLANDS").as_deref() != Ok("0") {
        assert_eq!(total[5], 0, "the island collections of the walls differ from the pin");
    }
}

/// R935: Layer::make_perimeters (Layer.cpp:201-400) on the layers of an object whose regions carry adaptive
/// merge patches (tests/data/perimeter_generator/gen.cpp `run_layer_patches`, mode 'gen patches <file>';
/// vectors layer_patches_vectors.txt.gz): the live Layer::make_perimeters with the object's layers
/// (`make_perimeters_in_object`, as PrintObject::make_perimeters hands them when patches exist) against the
/// pin. Per case three objects of four layers with a band of two layers: from layer 1, from layer 0, from layer 0
/// whose group top has no slices of its own (has_first_band_source).
#[test]
fn layer_make_perimeters_patches_native_parity() {
    let path = format!("{}/tests/data/perimeter_generator/layer_patches_vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).unwrap_or_else(|e| panic!("{path}: {e}"));
    let lines: Vec<&str> = text.lines().collect();
    let show: usize = std::env::var("LAYER_PATCHES_SHOW").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    const PARTS: [&str; 5] = ["counts", "perimeters", "thin_fills", "fill_expolygons", "fill_no_overlap"];
    // With one of these gates off the differences are reported, not asserted (R935: 125 / 44 / 30 regions
    // differ in their counts with LAYER_GENERATE_REGION_PERIMETERS / LAYER_FIRST_BAND_SOURCE /
    // LAYER_PERIMETERS_SAME_MERGE_PATCHES =0).
    let gates_on = ["LAYER_GENERATE_REGION_PERIMETERS", "LAYER_FIRST_BAND_SOURCE", "LAYER_PERIMETERS_SAME_MERGE_PATCHES"]
        .iter()
        .all(|g| std::env::var(g).as_deref() != Ok("0"));
    let mut cfgs: Vec<ProcCfg> = Vec::new();
    let mut cfg_tag = String::new();
    let mut bad = [0usize; 5];
    let (mut objects, mut layers_n, mut regions_n, mut shown) = (0usize, 0usize, 0usize, 0usize);
    let mut i = 0usize;
    while i < lines.len() {
        let line = lines[i];
        if let Some(rest) = line.strip_prefix("lcfg\t") {
            let fields: Vec<&str> = rest.split('\t').collect();
            if fields[0] != cfg_tag {
                cfg_tag = fields[0].to_string();
                cfgs.clear();
            }
            // As layer_make_perimeters_groups_native_parity: the first speed of each list, wall_filament as
            // the slicing path sets it.
            let mut text = fields[0].to_string();
            for f in &fields[2..] {
                let (key, value) = f.split_once('=').expect("key=value");
                let value = if key.ends_with("_speed") { value.split(',').next().unwrap_or(value) } else { value };
                text += &format!("\t{key}={value}");
            }
            let mut c = proc_cfg(&text);
            if let Some(w) = c.kv.get("wall_filament").and_then(|v| v.parse::<usize>().ok()) {
                let mut region_config = c.region.config().clone();
                region_config.wall_filament = w;
                c.region = std::sync::Arc::new(libslic3r::print_region::PrintRegion::new(region_config));
            }
            cfgs.push(c);
            i += 1;
            continue;
        }
        let k_layers: usize = line.strip_prefix("lobj ").unwrap_or_else(|| panic!("unknown line {}", i + 1)).trim().parse().expect("K");
        objects += 1;
        let mut layers: Vec<libslic3r::layer::Layer> = Vec::new();
        let mut results: Vec<(usize, &str)> = Vec::new();
        for k in 0..k_layers {
            let ln = i + 1 + k;
            let rest = lines[ln].strip_prefix("lpat ").unwrap_or_else(|| panic!("line {}: lpat", ln + 1));
            let (inputs, res) = rest.split_once(" => ").expect("results");
            results.push((ln, res));
            let mut t = Tok::new(inputs);
            let layer_id = t.i() as usize;
            let height = t.d();
            let print_z = t.d();
            let slice_z = t.d();
            let nreg = t.i() as usize;
            assert_eq!(nreg, cfgs.len(), "line {}", ln + 1);
            let mut layer = libslic3r::layer::Layer::new(layer_id, 0, height, print_z, slice_z);
            for r in 0..nreg {
                let c = &cfgs[r];
                let mut layerm = LayerRegion::new(layer_id, r);
                layerm.set_config_hierarchy(c.region.clone(), c.object_config.clone(), c.print_config.clone());
                let n = t.i();
                for _ in 0..n {
                    let extra = t.i() as usize;
                    let mut surface = Surface::new(SurfaceType::Internal, t.expoly());
                    surface.extra_perimeters = extra;
                    layerm.slices.surfaces.push(surface);
                }
                let np = t.i();
                for _ in 0..np {
                    let mut patch = libslic3r::adaptive_layer_merge::AdaptiveMergePatch::default();
                    patch.bottom_idx = t.i() as usize;
                    patch.top_idx = t.i() as usize;
                    patch.group_top = t.b();
                    patch.merged_height = t.d();
                    patch.set_area(t.expolys());
                    layerm.adaptive_merge_patches.push(patch);
                }
                layer.add_region(layerm);
            }
            layer.lslices = t.expolys();
            layers.push(layer);
        }
        // The pin's LayerRegion::make_perimeters reads lower_layer / upper_layer's lslices
        // (LayerRegion.cpp:150-160); this crate's regions take them as lower_slices / upper_slices.
        let lslices: Vec<Vec<libslic3r::geometry::ExPolygon>> = layers.iter().map(|l| l.lslices.clone()).collect();
        for (k, layer) in layers.iter_mut().enumerate() {
            let lower = if k > 0 { Some(lslices[k - 1].clone()) } else { None };
            let upper = if k + 1 < lslices.len() { Some(lslices[k + 1].clone()) } else { None };
            for layerm in layer.regions_mut().iter_mut() {
                layerm.lower_slices = lower.clone();
                layerm.upper_slices = upper.clone();
            }
        }
        let snapshot = layers.clone();
        for (k, layer) in layers.iter_mut().enumerate() {
            layer.make_perimeters_in_object(Some(&snapshot)).expect("make_perimeters");
            let (ln, res) = results[k];
            let theirs: Vec<&str> = res.split(" | ").collect();
            assert_eq!(theirs.len(), 5 * layer.regions().len(), "line {}", ln + 1);
            layers_n += 1;
            for (r, layerm) in layer.regions().iter().enumerate() {
                regions_n += 1;
                let mine = [
                    format!("{} {}", layerm.perimeter_island_collections().entities.len(), layerm.thin_fills.entities.len()),
                    leaves_s(&layerm.perimeters),
                    leaves_s(&layerm.thin_fills),
                    expolys_s(&layerm.fill_expolygons),
                    expolys_s(&layerm.fill_no_overlap_expolygons),
                ];
                for (p, part) in PARTS.iter().enumerate() {
                    let th = theirs[5 * r + p];
                    let equal = match th.strip_prefix('#') {
                        Some(hash) => fnv(&mine[p]) == hash,
                        None => mine[p] == th,
                    };
                    if !equal {
                        bad[p] += 1;
                        if shown < show {
                            shown += 1;
                            let detail = if th.starts_with('#') {
                                format!("mine {}", &mine[p][..mine[p].len().min(200)])
                            } else if th.len() < 40 {
                                format!("pin '{th}' mine '{}'", mine[p])
                            } else {
                                first_difference(th, &mine[p])
                            };
                            eprintln!("line {} layer {k} region {r} {part}: {detail}", ln + 1);
                        }
                    }
                }
            }
        }
        i += 1 + k_layers;
    }
    eprintln!(
        "layer make_perimeters patches parity: {objects} objects, {layers_n} layers, {regions_n} regions; differing {}",
        PARTS.iter().zip(bad.iter()).map(|(p, b)| format!("{p} {b}")).collect::<Vec<_>>().join(", ")
    );
    assert!(objects > 0);
    if gates_on {
        assert_eq!(bad, [0usize; 5], "Layer::make_perimeters with adaptive merge patches differs from the pin");
    }
}
