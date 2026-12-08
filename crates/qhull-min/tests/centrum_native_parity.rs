//! qhull-min geom_r.rs `qh_getcenter`, `qh_getcentrum` (with `qh_distplane`, `qh_projectpoint`) against qhull 2020.2
//! as the engine links it (tests/data/centrum/gen.cpp, libqhullstatic_r): 3,000 facets of dimension 2 to 5 with 2 to 8
//! vertices, random normals and offsets: the center and the centrum, bit for bit.
use qhull_min::geom_r::{qh_getcenter, qh_getcentrum};
use qhull_min::libqhull_r::{FacetT, QhT};
use qhull_min::poly2_r::qh_newvertex;
use qhull_min::qset_r::{qh_setappend, qh_setnew};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn centrum_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/centrum/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad) = (0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let (dim, nv): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
        let mut qh = QhT::qh_zero();
        qh.hull_dim = dim as i32;
        let facet = qh.facets.len();
        qh.facets.push(FacetT { offset: hd(t[3]), normal: (0..dim).map(|k| hd(t[4 + k])).collect(), ..Default::default() });
        let coords: Vec<f64> = (0..nv * dim).map(|k| hd(t[4 + dim + k])).collect();
        let mut vertices = Some(qh_setnew(&mut qh.qhmem, nv as i32));
        for v in 0..nv {
            let vx = qh_newvertex(&mut qh, Some(v * dim));
            qh_setappend(&mut qh.qhmem, &mut vertices, vx);
        }
        qh.facets[facet].vertices = vertices;
        let center = qh_getcenter(&qh, &coords, qh.facets[facet].vertices.as_ref().unwrap());
        let centrum = qh_getcentrum(&mut qh, &coords, facet);
        let mut got: String = center.iter().map(|v| format!(" {:016x}", v.to_bits())).collect();
        got += " |";
        got += &centrum.iter().map(|v| format!(" {:016x}", v.to_bits())).collect::<String>();
        cases += 1;
        if got != rhs {
            bad += 1;
            first.get_or_insert(format!("line {}: got{got} want{rhs}", ln + 1));
        }
    }
    eprintln!("centrum: {cases} facets, {bad} differ");
    assert_eq!(cases, 3000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
