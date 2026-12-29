//! qhull-min geom_r.rs `qh_distplane` against qhull 2020.2 as the engine links it (tests/data/distplane/gen.cpp,
//! libqhullstatic_r): 3,000 distances of random points to random hyperplanes in dimension 2 to 10 (the unrolled cases
//! and the loop), 'Rn' in one case in four (qh_rand): the distance and qh.last_random, bit for bit.
use qhull_min::geom_r::qh_distplane;
use qhull_min::libqhull_r::{FacetT, QhT};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn distplane_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/distplane/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let dim: usize = t[1].parse().unwrap();
        let mut qh = QhT::qh_zero();
        qh.hull_dim = dim as i32;
        qh.RANDOMdist = t[2] == "1";
        qh.last_random = t[3].parse().unwrap();
        qh.RANDOMfactor = hd(t[4]);
        qh.MAXabs_coord = hd(t[5]);
        let facet = qh.facets.len();
        qh.facets.push(FacetT { offset: hd(t[6]), normal: (0..dim).map(|k| hd(t[7 + k])).collect(), ..Default::default() });
        let coords: Vec<f64> = (0..dim).map(|k| hd(t[7 + dim + k])).collect();
        let dist = qh_distplane(&mut qh, &coords, 0, facet);
        let got = format!(" {:016x} {}", dist.to_bits(), qh.last_random);
        cases += 1;
        if got != rhs {
            bad += 1;
            first.get_or_insert(format!("line {}: got{got} want{rhs}", ln + 1));
        }
    }
    eprintln!("distplane: {cases} distances, {bad} differ");
    assert_eq!(cases, 3000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
