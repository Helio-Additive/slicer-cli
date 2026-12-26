//! Native parity of the five extrusion_paths_append overloads of ExtrusionEntity.hpp (595-646) against
//! vectors the pin's code wrote (tests/data/extrusion_entity_append/gen.cpp): the appended paths'
//! degrees, mm3_per_mm, width, height and points equal.
use libslic3r::extrusion_entity::{extrusion_paths_append, ExtrusionPath, ExtrusionRole};
use libslic3r::geometry::{Point, Polyline};
use std::io::Read;

#[test]
fn extrusion_paths_append_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/extrusion_entity_append/vectors.txt.gz", env!("CARGO_MANIFEST_DIR")))
        .expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let d = |s: &str| f64::from_bits(u64::from_str_radix(s, 16).unwrap());
    let f = |s: &str| f32::from_bits(u32::from_str_radix(s, 16).unwrap());
    let (mut cases, mut mismatches) = (0usize, 0usize);
    let mut first = Vec::new();
    for line in text.lines() {
        let (lhs, rhs) = line.split_once(" -> ").expect("arrow");
        let toks: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let overload: usize = toks[0].parse().unwrap();
        let (overhang, curva, mm3, w, h) = (d(toks[1]), toks[2].parse::<i32>().unwrap(), d(toks[3]), f(toks[4]), f(toks[5]));
        let m: usize = toks[6].parse().unwrap();
        let mut i = 7;
        let mut pls = Vec::new();
        for _ in 0..m {
            let n: usize = toks[i].parse().unwrap();
            i += 1;
            let pts: Vec<Point> = (0..n).map(|j| Point::new(toks[i + 2 * j].parse().unwrap(), toks[i + 2 * j + 1].parse().unwrap())).collect();
            i += 2 * n;
            pls.push(Polyline::from_points(pts));
        }
        let mut dst: Vec<ExtrusionPath> = Vec::new();
        let role = ExtrusionRole::Perimeter;
        match overload {
            0 => extrusion_paths_append(&mut dst, &pls[..], None, role, mm3, w, h),
            1 => extrusion_paths_append(&mut dst, &pls[..], Some((overhang, curva)), role, mm3, w, h),
            2 => extrusion_paths_append(&mut dst, pls, None, role, mm3, w, h),
            3 => extrusion_paths_append(&mut dst, pls, Some((overhang, curva)), role, mm3, w, h),
            _ => extrusion_paths_append(&mut dst, pls.into_iter().next().unwrap(), Some((overhang, curva)), role, mm3, w, h),
        }
        let mut got: Vec<String> = vec![dst.len().to_string()];
        for p in &dst {
            got.push(format!("{:016x}", p.overhang_degree.to_bits()));
            got.push(p.curve_degree.to_string());
            got.push(format!("{:016x}", p.mm3_per_mm.to_bits()));
            got.push(format!("{:08x}", (p.width as f32).to_bits()));
            got.push(format!("{:08x}", (p.height as f32).to_bits()));
            got.push(p.polyline.points.len().to_string());
            for q in &p.polyline.points {
                got.push(q.x.to_string());
                got.push(q.y.to_string());
            }
        }
        let want: Vec<String> = rhs.split_ascii_whitespace().map(str::to_string).collect();
        cases += 1;
        if got != want {
            mismatches += 1;
            if first.len() < 3 {
                first.push(line.chars().take(200).collect::<String>());
            }
        }
    }
    eprintln!("extrusion_paths_append: {cases} cases, {mismatches} mismatches");
    assert_eq!(cases, 1500);
    assert!(first.is_empty(), "{}", first.join("\n"));
}
