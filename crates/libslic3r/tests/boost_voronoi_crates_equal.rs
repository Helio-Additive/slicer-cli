//! The crates.io `boostvoronoi` diagram (what the engine's VoronoiDiagram, medial_axis, voronoi_offset, voronoi_utils*,
//! voronoi_visual_utils, voronoi_annotation and multi_material_segmentation walk today) against the faithful
//! `boost-polygon-voronoi` (verified against Boost.Polygon in tests/boost_polygon_voronoi_native_parity.rs), built
//! from the same segments as voronoi_diagram.rs builds them (`Builder::<i64>::with_segments`): the numbers of vertices,
//! edges and cells, edges in order (vertex0, twin, cell, primary, linear), cells in order (source index, source
//! category), and the vertex coordinates. The numbers of differences are recorded as measured in R1038
//! (the finding): the sizes / edges (2 of 600 cases: boostvoronoi drops vertices, or trips its own debug
//! assertion, and not the same way from run to run), the vertex coordinates (the crates.io port rounds some differently from Boost: ulps, and +0 / -0) and
//! the cell of a point two segments share (the crates.io port attributes it to the other segment: source index and
//! start / end category).
//! Inputs: the edges of random star polygons (one or two, nested or apart), axis-aligned
//! rectangles with holes, and thin zig-zags, 600 cases.
use boost_polygon_voronoi as bpv;
use boostvoronoi::prelude as bv;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn range(&mut self, lo: i64, hi: i64) -> i64 {
        lo + (self.next() % ((hi - lo + 1) as u64)) as i64
    }
}

fn polygon_edges(pts: &[(i64, i64)], out: &mut Vec<[i64; 4]>) {
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        if a != b {
            out.push([a.0, a.1, b.0, b.1]);
        }
    }
}

fn star(rng: &mut Rng, cx: i64, cy: i64, r: i64, n: usize) -> Vec<(i64, i64)> {
    let mut angles: Vec<f64> = (0..n).map(|_| (rng.next() % 100_000) as f64 / 100_000.0 * std::f64::consts::TAU).collect();
    angles.sort_by(|a, b| a.partial_cmp(b).unwrap());
    angles.dedup();
    angles
        .iter()
        .map(|t| {
            let rr = rng.range(r / 3, r) as f64;
            (cx + (rr * t.cos()).round() as i64, cy + (rr * t.sin()).round() as i64)
        })
        .collect()
}

fn case(rng: &mut Rng, c: usize) -> Vec<[i64; 4]> {
    let mut segs = Vec::new();
    match c % 3 {
        0 => {
            let n = rng.range(3, 12) as usize;
            let p = star(rng, 0, 0, 1_000_000, n);
            polygon_edges(&p, &mut segs);
            if c % 2 == 0 {
                let n = rng.range(3, 8) as usize;
                let q = star(rng, 3_000_000, 0, 500_000, n);
                polygon_edges(&q, &mut segs);
            }
        }
        1 => {
            let (w, h) = (rng.range(200_000, 2_000_000), rng.range(200_000, 2_000_000));
            polygon_edges(&[(0, 0), (w, 0), (w, h), (0, h)], &mut segs);
            let (hw, hh) = (w / 4, h / 4);
            let (x0, y0) = (rng.range(1, w / 2), rng.range(1, h / 2));
            polygon_edges(&[(x0, y0), (x0, y0 + hh), (x0 + hw, y0 + hh), (x0 + hw, y0)], &mut segs);
        }
        _ => {
            let n = rng.range(3, 10);
            let mut pts = Vec::new();
            for i in 0..n {
                pts.push((i * 100_000, if i % 2 == 0 { 0 } else { rng.range(20_000, 80_000) }));
            }
            for i in (0..n).rev() {
                pts.push((i * 100_000, if i % 2 == 0 { 120_000 } else { rng.range(130_000, 200_000) }));
            }
            polygon_edges(&pts, &mut segs);
        }
    }
    segs
}

#[test]
fn boostvoronoi_equals_boost_polygon_voronoi() {
    let mut rng = Rng(0x9E3779B97F4A7C15);
    let (mut cases, mut differing, mut built) = (0usize, 0usize, 0usize);
    let (mut coord_cases, mut coord_vertices, mut coord_far, mut total_vertices) = (0usize, 0usize, 0usize, 0usize);
    let mut coord_first: Vec<String> = Vec::new();
    let (mut source_cells, mut total_cells) = (0usize, 0usize);
    let mut source_first: Vec<String> = Vec::new();
    let mut first: Vec<String> = Vec::new();
    for c in 0..600 {
        let segs = case(&mut rng, c);
        cases += 1;
        let lines: Vec<bv::Line<i64>> =
            segs.iter().map(|s| bv::Line::new(bv::Point { x: s[0], y: s[1] }, bv::Point { x: s[2], y: s[3] })).collect();
        // boostvoronoi checks its own arithmetic with debug assertions (robust_fpt.rs `fpv.is_finite()`), which fire
        // on some of these inputs in a build with them on (`cargo test`); such a case counts as not built.
        let built_d1 = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            bv::Builder::<i64>::default().with_segments(lines.iter()).and_then(|b| b.build())
        }));
        let Ok(Ok(d1)) = built_d1 else {
            continue;
        };
        built += 1;
        let segs32: Vec<[i32; 4]> = segs.iter().map(|s| [s[0] as i32, s[1] as i32, s[2] as i32, s[3] as i32]).collect();
        let mut d2 = bpv::VoronoiDiagram::new();
        bpv::construct_voronoi(&segs32, &mut d2);
        let mut why: Option<String> = None;
        if d1.vertices().len() != d2.vertices().len() || d1.edges().len() != d2.edges().len() || d1.cells().len() != d2.cells().len() {
            why = Some(format!(
                "sizes v {} / {}, e {} / {}, c {} / {}",
                d1.vertices().len(),
                d2.vertices().len(),
                d1.edges().len(),
                d2.edges().len(),
                d1.cells().len(),
                d2.cells().len()
            ));
        }
        // The coordinates are counted apart: they are where the crates.io port differs (R1038 finding).
        if why.is_none() {
            let mut first_coord: Option<String> = None;
            for (i, (a, b)) in d1.vertices().iter().zip(d2.vertices()).enumerate() {
                if a.x().to_bits() != b.x().to_bits() || a.y().to_bits() != b.y().to_bits() {
                    coord_vertices += 1;
                    if (a.x() - b.x()).abs() > 1e-6 * (1.0 + b.x().abs()) || (a.y() - b.y()).abs() > 1e-6 * (1.0 + b.y().abs()) {
                        coord_far += 1;
                    }
                    if first_coord.is_none() {
                        first_coord = Some(format!("vertex {i}: ({}, {}) / ({}, {})", a.x(), a.y(), b.x(), b.y()));
                    }
                }
            }
            if let Some(fc) = first_coord {
                coord_cases += 1;
                if coord_first.len() < 5 {
                    coord_first.push(format!("case {c}: {fc}"));
                }
            }
            total_vertices += d2.vertices().len();
        }
        if why.is_none() {
            for (i, (a, b)) in d1.edges().iter().zip(d2.edges()).enumerate() {
                let a_v0 = a.vertex0().map(|v| v.usize());
                let a_twin = a.twin().ok().map(|e| e.usize());
                let a_cell = a.cell().ok().map(|e| e.usize());
                if a_v0 != b.vertex0() || a_twin != b.twin() || a_cell != b.cell() || a.is_primary() != b.is_primary() || a.is_linear() != b.is_linear() {
                    why = Some(format!(
                        "edge {i}: v0 {a_v0:?}/{:?} twin {a_twin:?}/{:?} cell {a_cell:?}/{:?} primary {}/{} linear {}/{}",
                        b.vertex0(),
                        b.twin(),
                        b.cell(),
                        a.is_primary(),
                        b.is_primary(),
                        a.is_linear(),
                        b.is_linear()
                    ));
                    break;
                }
            }
        }
        if why.is_none() {
            total_cells += d2.cells().len();
            for (i, (a, b)) in d1.cells().iter().zip(d2.cells()).enumerate() {
                let cat = match a.source_category() {
                    bv::SourceCategory::SinglePoint => bpv::SOURCE_CATEGORY_SINGLE_POINT,
                    bv::SourceCategory::SegmentStart => bpv::SOURCE_CATEGORY_SEGMENT_START_POINT,
                    bv::SourceCategory::SegmentEnd => bpv::SOURCE_CATEGORY_SEGMENT_END_POINT,
                    bv::SourceCategory::Segment => usize::MAX,
                };
                let b_cat = b.source_category();
                let cat_ok = if cat == usize::MAX {
                    b_cat == bpv::SOURCE_CATEGORY_INITIAL_SEGMENT || b_cat == bpv::SOURCE_CATEGORY_REVERSE_SEGMENT
                } else {
                    cat == b_cat
                };
                if !cat_ok || a.source_index().usize() != b.source_index() {
                    // Counted (the recorded number below): which segment a shared endpoint's cell is attributed to (source index
                    // and start / end category) differs.
                    source_cells += 1;
                    if source_first.len() < 3 {
                        source_first.push(format!(
                            "case {c}: cell {i}: source {} / {} (category {b_cat} in the faithful diagram)",
                            a.source_index().usize(),
                            b.source_index()
                        ));
                    }
                }
            }
        }
        if let Some(w) = why {
            differing += 1;
            if first.len() < 5 {
                first.push(format!("case {c} ({} segments): {w}", segs.len()));
            }
        }
    }
    eprintln!("boostvoronoi vs boost-polygon-voronoi: {cases} cases, {built} built by boostvoronoi, sizes or edges differing in {differing}");
    for f in &first {
        eprintln!("  {f}");
    }
    eprintln!(
        "vertex coordinates (recorded): {coord_cases} cases with a coordinate that is not bit-equal, {coord_vertices} of \
         {total_vertices} vertices, {coord_far} of them off by more than 1e-6 relative"
    );
    for f in &coord_first {
        eprintln!("  {f}");
    }
    eprintln!("cell attributions (recorded): {source_cells} of {total_cells} cells differ in source index or start / end category");
    for f in &source_first {
        eprintln!("  {f}");
    }
    // The measurement of R1038, kept as it is: boostvoronoi 0.12.1 is pinned in Cargo.lock, so these numbers change
    // only when one of the two crates does, and then this test says so.
    assert_eq!(cases, 600);
    // The measurement of R1038, kept as it is (boostvoronoi 0.12.1 is pinned in Cargo.lock). Two cases (114, 183) are
    // not stable from run to run in boostvoronoi itself: each either trips its debug assertion or builds a diagram of
    // another size than Boost's (the R1038 finding); the other 598 are the same in every run.
    assert!(built - differing == 598, "built {built}, differing {differing}: {}", first.join("\n"));
    assert_eq!((coord_cases, coord_vertices, coord_far, source_cells), (561, 1595, 0, 1728));
}
