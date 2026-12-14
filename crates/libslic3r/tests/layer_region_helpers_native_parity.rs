//! Native parity of LayerRegion.cpp's file-local helpers fill_surfaces_extract_expolygons (:211-228) and
//! group_id (:241-250), in the paired layer_region.rs, against vectors the pin's code wrote
//! (tests/data/layer_region_helpers/gen.cpp): the extracted expolygons, the thickness (bit for bit), the
//! moved-from surfaces, and the group ids with the links after each query.
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use libslic3r::layer_region::{fill_surfaces_extract_expolygons, group_id};
use libslic3r::surface::{Surface, SurfaceType};
use std::io::Read;

const TYPES: [SurfaceType; 10] = [
    SurfaceType::Top,
    SurfaceType::Bottom,
    SurfaceType::BottomBridge,
    SurfaceType::Internal,
    SurfaceType::FloatingVerticalShell,
    SurfaceType::InternalSolid,
    SurfaceType::SubTop,
    SurfaceType::InternalBridge,
    SurfaceType::InternalVoid,
    SurfaceType::Perimeter,
];

#[test]
fn layer_region_helpers_match_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/layer_region_helpers/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut ne, mut ng, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let d = |s: &str| f64::from_bits(u64::from_str_radix(s, 16).unwrap());
        let u = |s: &str| s.parse::<i64>().unwrap();
        let mut got: Vec<String> = Vec::new();
        match t[0] {
            "E" => {
                ne += 1;
                let mut thickness = d(t[1]);
                let k = u(t[2]) as usize;
                let types: Vec<SurfaceType> = (0..k).map(|i| TYPES[u(t[3 + i]) as usize]).collect();
                let mut at = 3 + k;
                let n = u(t[at]) as usize;
                at += 1;
                let mut surfaces = Vec::new();
                for _ in 0..n {
                    let ty = TYPES[u(t[at]) as usize];
                    let th = d(t[at + 1]);
                    let np = u(t[at + 2]) as usize;
                    let pts: Vec<Point> = (0..np).map(|j| Point::new(u(t[at + 3 + 2 * j]), u(t[at + 4 + 2 * j]))).collect();
                    at += 3 + 2 * np;
                    let mut s = Surface::new(ty, ExPolygon::new(Polygon::from_points(pts)));
                    s.thickness = th;
                    surfaces.push(s);
                }
                let out = fill_surfaces_extract_expolygons(&mut surfaces, &types, &mut thickness);
                got.push(format!("{:016x}", thickness.to_bits()));
                got.push(out.len().to_string());
                for e in &out {
                    got.push(e.contour.points.len().to_string());
                    for q in &e.contour.points {
                        got.push(q.x.to_string());
                        got.push(q.y.to_string());
                    }
                }
                got.push(surfaces.len().to_string());
                got.extend(surfaces.iter().map(|s| s.expolygon.contour.points.len().to_string()));
            }
            "G" => {
                ng += 1;
                let n = u(t[1]) as usize;
                let mut links: Vec<u32> = (0..n).map(|i| u(t[2 + i]) as u32).collect();
                let q = u(t[2 + n]) as usize;
                for i in 0..q {
                    let src = u(t[3 + n + i]) as u32;
                    got.push(group_id(&mut links, src).to_string());
                }
                got.extend(links.iter().map(|x| x.to_string()));
            }
            k => panic!("kind {k}"),
        }
        let want: Vec<String> = rhs.split_ascii_whitespace().map(|x| x.to_string()).collect();
        if got != want {
            bad += 1;
            if first.len() < 4 {
                first.push(format!("{} | got {}", row.chars().take(200).collect::<String>(), got.join(" ")));
            }
        }
    }
    eprintln!("LayerRegion helpers: {ne} extract, {ng} group_id cases, {bad} mismatches");
    assert_eq!((ne, ng), (3000, 3000));
    assert!(first.is_empty(), "{}", first.join("\n"));
}
