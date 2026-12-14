//! triangle_mesh_slicer.rs `slice_facet_intersection_coord` (TriangleMeshSlicer.cpp 277-278 before the floor)
//! against the expression compiled with the engine's flags (tests/data/slice_facet_intersection/gen.cpp): 20,000
//! random edges and planes, the value bit for bit and the floored coordinate equal; the unfused sum (the gate's
//! earlier arm) is shown to differ.
use libslic3r::triangle_mesh_slicer::slice_facet_intersection_coord;
use std::io::Read;

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}
fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn slice_facet_intersection_matches_the_engine() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/slice_facet_intersection/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad, mut unfused_differs) = (0usize, 0usize, 0usize);
    for row in text.lines() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        assert_eq!((t[0], t[6]), ("E", "->"));
        let (ax, bx, az, bz, z) = (hf(t[1]), hf(t[2]), hf(t[3]), hf(t[4]), hf(t[5]));
        // TriangleMeshSlicer.cpp 261, as slice_facet computes it.
        let tt = (z as f64 - bz as f64) / (az as f64 - bz as f64);
        let (want_t, want_v, want_floor) = (hd(t[7]), hd(t[8]), t[9].parse::<i64>().unwrap());
        cases += 1;
        let v = slice_facet_intersection_coord(ax, bx, tt);
        if tt.to_bits() != want_t.to_bits() || v.to_bits() != want_v.to_bits() || v.floor() as i64 != want_floor {
            bad += 1;
        }
        let unfused = bx as f64 + (ax as f64 - bx as f64) * tt + 0.5;
        unfused_differs += (unfused.to_bits() != want_v.to_bits()) as usize;
    }
    eprintln!("slice_facet intersection: {} of {cases} equal (the unfused sum differs in {unfused_differs})", cases - bad);
    assert!(cases > 15000);
    assert!(unfused_differs > 0);
    assert_eq!(bad, 0);
}
