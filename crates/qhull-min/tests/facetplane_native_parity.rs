//! qhull-min geom_r.rs `qh_setfacetplane` (with `qh_sethyperplane_det` / `qh_sethyperplane_gauss`, geom2_r.rs
//! `qh_orientoutside`, poly_r.rs `qh_checkflipped`, random_r.rs `qh_randomfactor`) against qhull 2020.2 as the engine
//! links it (tests/data/facetplane/gen.cpp, libqhullstatic_r): 3,000 facets of dimension 2 to 5 ('Rn', 'd' / 'Qu',
//! statistics or joggle, nearly degenerate vertices, a random interior point): the normal, offset, upperdelaunay,
//! flipped, qh.max_outside, the Wnewvertexmax and Zsetplane statistics and qh.last_random, bit for bit.
use qhull_min::geom_r::qh_setfacetplane;
use qhull_min::libqhull_r::{QhT, REAL_MAX};
use qhull_min::mem_r::{qh_meminitbuffers, qh_memsetup, qh_memsize};
use qhull_min::poly2_r::qh_newvertex;
use qhull_min::poly_r::qh_newfacet;
use qhull_min::qset_r::{qh_setappend, qh_setnew};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn bd(v: f64) -> String {
    format!(" {:016x}", v.to_bits())
}

#[test]
fn setfacetplane_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/facetplane/vectors.txt.gz")).expect("vectors");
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
        qh.normal_size = dim as i32 * 8;
        qh.tracefacet_id = u32::MAX;
        qh.tracevertex_id = u32::MAX;
        qh.TRACEdist = REAL_MAX;
        qh_meminitbuffers(&mut qh.qhmem, 0, 8, 18, 0x10000, 0x20000);
        for sz in [48, 32, 72, 120] {
            qh_memsize(&mut qh.qhmem, sz);
        }
        let i = 16 + (dim as i32 - 1) * 8;
        qh_memsize(&mut qh.qhmem, i);
        qh_memsize(&mut qh.qhmem, dim as i32 * 8);
        qh_memsize(&mut qh.qhmem, i + 8);
        qh_memsetup(&mut qh.qhmem);
        let top = t[2] == "1";
        qh.RANDOMdist = t[3] == "1";
        qh.last_random = t[4].parse().unwrap();
        qh.RANDOMa = hd(t[5]);
        qh.RANDOMb = hd(t[6]);
        qh.DELAUNAY = t[7] == "1";
        qh.UPPERdelaunay = t[8] == "1";
        qh.PRINTstatistics = t[9] == "1";
        qh.JOGGLEmax = if t[10] == "1" { 1e-6 } else { REAL_MAX };
        qh.ALLOWrestart = false;
        qh.num_facets = t[11].parse().unwrap();
        let mut at = 12;
        let mut next = || {
            at += 1;
            hd(t[at - 1])
        };
        qh.DISTround = next();
        qh.MINdenom = next();
        qh.MINdenom_1 = next();
        qh.MINdenom_1_2 = next();
        qh.MINdenom_2 = next();
        qh.ANGLEround = next();
        qh.max_outside = next();
        qh.NEARzero = (0..dim).map(|_| next()).collect();
        qh.interior_point = (0..dim).map(|_| next()).collect();
        let coords: Vec<f64> = (0..dim * dim).map(|_| next()).collect();
        qh.facet_id = 0;
        qh.vertex_id = 0;
        let facet = qh_newfacet(&mut qh);
        qh.facets[facet].toporient = top;
        let mut vertices = Some(qh_setnew(&mut qh.qhmem, dim as i32));
        for v in 0..dim {
            let vx = qh_newvertex(&mut qh, Some(v * dim));
            qh_setappend(&mut qh.qhmem, &mut vertices, vx);
        }
        qh.facets[facet].vertices = vertices;
        qh_setfacetplane(&mut qh, &coords, facet).expect("no restart");
        let f = &qh.facets[facet];
        let mut got: String = f.normal.iter().map(|v| bd(*v)).collect();
        got += &bd(f.offset);
        got += &format!(" {} {}", f.upperdelaunay as i32, f.flipped as i32);
        got += &bd(qh.max_outside);
        got += &bd(qh.wnewvertexmax);
        got += &format!(" {} {}", qh.zsetplane, qh.last_random);
        cases += 1;
        if got != rhs {
            bad += 1;
            first.get_or_insert(format!("line {}: got{got} want{rhs}", ln + 1));
        }
    }
    eprintln!("setfacetplane: {cases} facets, {bad} differ");
    assert_eq!(cases, 3000);
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
