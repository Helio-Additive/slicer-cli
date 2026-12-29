//! geometry/voronoi_offset.rs `boost_polygon::edge_offset_contour_intersections`, `offset_with_distances` and
//! `offset` (VoronoiOffset.cpp 1012-1327, 1329-1511, 1513-1522) on the faithful boost-polygon-voronoi diagram
//! against the pin's (tests/data/voronoi_offset/gen.cpp): 149 random star polygons (every third with a hole),
//! four offsets each (two inside, two outside), the per-edge intersection points bit for bit and the offset
//! polygons point for point. Offsets the pin crashes on (a null edge in next_offset_edge) are marked Z there
//! and skipped.
use boost_polygon_voronoi as bpv;
use libslic3r::geometry::voronoi_offset::boost_polygon::{
    annotate_inside_outside, edge_offset_contour_intersections, offset, offset_with_distances, signed_vertex_distances,
};
use libslic3r::geometry::{Line, Point, Polygon};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn polys(t: &[&str]) -> Vec<Vec<(i64, i64)>> {
    let n: usize = t[1].parse().unwrap();
    let mut at = 2;
    let mut out = Vec::new();
    for _ in 0..n {
        let np: usize = t[at].parse().unwrap();
        at += 1;
        out.push((0..np).map(|k| (t[at + 2 * k].parse().unwrap(), t[at + 2 * k + 1].parse().unwrap())).collect());
        at += 2 * np;
    }
    out
}

fn flat(ps: &[Polygon]) -> Vec<Vec<(i64, i64)>> {
    ps.iter().map(|p| p.points.iter().map(|q: &Point| (q.x, q.y)).collect()).collect()
}

#[test]
fn voronoi_offset_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/voronoi_offset/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let rows: Vec<Vec<&str>> = text.lines().map(|l| l.split_ascii_whitespace().collect()).collect();
    let (mut diagrams, mut offsets, mut skipped, mut i_bad, mut p_bad, mut q_bad, mut polygons) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    let mut lines: Vec<Line> = Vec::new();
    let mut vd = bpv::VoronoiDiagram::new();
    let mut dist: Vec<f64> = Vec::new();
    let mut i = 0;
    while i < rows.len() {
        let t = &rows[i];
        match t[0] {
            "X" => i += 1,
            "S" => {
                let n: usize = t[1].parse().unwrap();
                lines = (0..n)
                    .map(|k| {
                        let v: Vec<i64> = (0..4).map(|j| t[2 + 4 * k + j].parse().unwrap()).collect();
                        Line::new(Point::new(v[0], v[1]), Point::new(v[2], v[3]))
                    })
                    .collect();
                let segs: Vec<[i32; 4]> = lines.iter().map(|l| [l.a.x as i32, l.a.y as i32, l.b.x as i32, l.b.y as i32]).collect();
                vd = bpv::VoronoiDiagram::new();
                bpv::construct_voronoi(&segs, &mut vd);
                annotate_inside_outside(&mut vd, &lines);
                dist = signed_vertex_distances(&vd, &lines);
                diagrams += 1;
                i += 1;
            }
            "O" => {
                let (off, err) = (hd(t[1]), hd(t[2]));
                if rows[i + 1][0] == "Z" {
                    skipped += 1;
                    i += 2;
                    continue;
                }
                offsets += 1;
                let ip = &rows[i + 1];
                let want_i: Vec<(u64, u64)> = (0..ip[1].parse::<usize>().unwrap())
                    .map(|k| {
                        let x = hd(ip[2 + 2 * k]);
                        (if x.is_nan() { u64::MAX } else { x.to_bits() }, hd(ip[3 + 2 * k]).to_bits())
                    })
                    .collect();
                let got = edge_offset_contour_intersections(&vd, &lines, &dist, off);
                let got_i: Vec<(u64, u64)> = got.iter().map(|p| (if p.x.is_nan() { u64::MAX } else { p.x.to_bits() }, p.y.to_bits())).collect();
                if got_i != want_i {
                    i_bad += 1;
                    if first.is_none() {
                        let k = got_i.iter().zip(&want_i).position(|(a, b)| a != b);
                        let show = |v: (u64, u64)| (f64::from_bits(v.0), f64::from_bits(v.1));
                        first = Some(format!("diagram {diagrams} offset {off}: intersections {} / {}, first difference {:?}: {:?} / {:?}", got_i.len(), want_i.len(), k,
                            k.map(|k| show(got_i[k])), k.map(|k| show(want_i[k]))));
                    }
                }
                let want_p = polys(&rows[i + 2]);
                polygons += want_p.len();
                if flat(&offset_with_distances(&vd, &lines, &dist, off, err)) != want_p {
                    p_bad += 1;
                    if first.is_none() {
                        first = Some(format!("diagram {diagrams} offset {off}: polygons differ"));
                    }
                }
                let want_q = polys(&rows[i + 3]);
                let segs: Vec<[i32; 4]> = lines.iter().map(|l| [l.a.x as i32, l.a.y as i32, l.b.x as i32, l.b.y as i32]).collect();
                let mut vd2 = bpv::VoronoiDiagram::new();
                bpv::construct_voronoi(&segs, &mut vd2);
                if flat(&offset(&mut vd2, &lines, off, err)) != want_q {
                    q_bad += 1;
                }
                i += 4;
            }
            other => panic!("unexpected row {other}"),
        }
    }
    eprintln!(
        "voronoi offset: {diagrams} diagrams, {offsets} offsets ({skipped} skipped); intersections {} equal, offset polygons {} equal ({polygons} polygons), offset() {} equal {:?}",
        offsets - i_bad,
        offsets - p_bad,
        offsets - q_bad,
        first
    );
    assert!(diagrams >= 140 && offsets >= 550);
    assert_eq!((i_bad, p_bad, q_bad), (0, 0, 0));
}
