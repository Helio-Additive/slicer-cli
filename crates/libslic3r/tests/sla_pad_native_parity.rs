//! sla/pad.rs against the engine's compiled SLA/Pad (tests/data/sla_pad/gen.cpp): PadConfig::bottom_offset,
//! wing_distance, full_height, required_elevation and validate (Pad.hpp 64-80, Pad.cpp 526-536) on random
//! configurations, and sla::create_pad (Pad.cpp 516-524) on 20 support / model blueprint pairs, embedded and
//! not, the output mesh bit for bit (with TRIANGULATE_WALL_SQ_DST_FMA=0 the walls pick other diagonals in 7).
use libslic3r::geometry::{ExPolygon, ExPolygons, Point, Polygon};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::sla::pad::{create_pad, PadConfig};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn cfg_of(t: &[&str]) -> PadConfig {
    let mut c = PadConfig::default();
    c.wall_thickness_mm = hd(t[1]);
    c.wall_height_mm = hd(t[2]);
    c.max_merge_dist_mm = hd(t[3]);
    c.wall_slope = hd(t[4]);
    c.brim_size_mm = hd(t[5]);
    c.embed_object.object_gap_mm = hd(t[6]);
    c.embed_object.stick_stride_mm = hd(t[7]);
    c.embed_object.stick_width_mm = hd(t[8]);
    c.embed_object.stick_penetration_mm = hd(t[9]);
    c.embed_object.enabled = t[10] == "1";
    c.embed_object.everywhere = t[11] == "1";
    c
}

#[test]
fn sla_pad_matches_the_engine() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sla_pad/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let rows: Vec<&str> = text.lines().collect();
    let (mut q_cases, mut q_bad, mut invalid, mut pads, mut pad_bad, mut triangles) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let (mut faces_equal, mut embedded) = (0usize, 0usize);
    let mut first_bad: Option<String> = None;
    let mut i = 0;
    let read_expolys = |rows: &[&str], i: &mut usize, tag: &str| -> ExPolygons {
        let h: Vec<&str> = rows[*i].split_ascii_whitespace().collect();
        assert_eq!(h[0], tag);
        let n: usize = h[1].parse().unwrap();
        *i += 1;
        let mut out = ExPolygons::new();
        for _ in 0..n {
            let t: Vec<&str> = rows[*i].split_ascii_whitespace().collect();
            let np: usize = t[1].parse().unwrap();
            let pts: Vec<Point> = (0..np).map(|k| Point::new(t[2 + 2 * k].parse().unwrap(), t[3 + 2 * k].parse().unwrap())).collect();
            out.push(ExPolygon::new(Polygon::from_points(pts)));
            *i += 1;
        }
        out
    };
    while i < rows.len() {
        let g: Vec<&str> = rows[i].split_ascii_whitespace().collect();
        assert_eq!(g[0], "G");
        let cfg = cfg_of(&g);
        i += 1;
        let next: Vec<&str> = rows[i].split_ascii_whitespace().collect();
        if next[0] == "Q" {
            q_cases += 1;
            let got = [cfg.bottom_offset(), cfg.wing_distance(), cfg.full_height(), cfg.required_elevation()];
            let msg = rows[i].split_once('|').map(|(_, r)| r.trim_end_matches('|')).unwrap_or("");
            invalid += (!msg.is_empty()) as usize;
            if got.iter().zip(&next[1..5]).any(|(v, s)| v.to_bits() != hd(s).to_bits()) || cfg.validate() != msg {
                q_bad += 1;
            }
            i += 1;
            continue;
        }
        let sup = read_expolys(&rows, &mut i, "SB");
        let model = read_expolys(&rows, &mut i, "MB");
        let o: Vec<&str> = rows[i].split_ascii_whitespace().collect();
        assert_eq!(o[0], "O");
        let (nv, nf): (usize, usize) = (o[2].parse().unwrap(), o[3].parse().unwrap());
        i += 1;
        let want_v: Vec<[u32; 3]> = (0..nv)
            .map(|k| {
                let t: Vec<&str> = rows[i + k].split_ascii_whitespace().collect();
                [1, 2, 3].map(|c| u32::from_str_radix(t[c], 16).unwrap())
            })
            .collect();
        i += nv;
        let want_f: Vec<[i32; 3]> = (0..nf)
            .map(|k| {
                let t: Vec<&str> = rows[i + k].split_ascii_whitespace().collect();
                [1, 2, 3].map(|c| t[c].parse().unwrap())
            })
            .collect();
        i += nf;
        pads += 1;
        triangles += nf;
        let mut out = indexed_triangle_set::default();
        let thr = || {};
        let res = create_pad(&sup, &model, &mut out, &cfg, &thr);
        let got_v: Vec<[u32; 3]> = out.vertices.iter().map(|v| [v[0].to_bits(), v[1].to_bits(), v[2].to_bits()]).collect();
        let got_f: Vec<[i32; 3]> = out.indices.iter().map(|f| [f[0], f[1], f[2]]).collect();
        faces_equal += (got_f == want_f) as usize;
        embedded += cfg.embed_object.enabled as usize;
        if res.is_ok() != (o[1] == "1") || got_v != want_v || got_f != want_f {
            pad_bad += 1;
            if first_bad.is_none() {
                first_bad = Some(format!("pad {pads}: {} / {nv} vertices, {} / {nf} faces", got_v.len(), got_f.len()));
            }
        }
    }
    eprintln!(
        "PadConfig: {} of {q_cases} equal ({invalid} invalid); create_pad: {} of {pads} equal, \
         faces {faces_equal} of {pads} ({embedded} embedded, {triangles} triangles) {:?}",
        q_cases - q_bad,
        pads - pad_bad,
        first_bad
    );
    assert_eq!(q_bad, 0);
    assert_eq!(pad_bad, 0);
    assert_eq!((q_cases, pads), (500, 20));
    assert!(embedded > 0 && embedded < pads);
}
