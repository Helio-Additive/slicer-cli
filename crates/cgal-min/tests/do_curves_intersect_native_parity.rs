//! `do_curves_intersect` over `Arr_segment_traits_2<Epeck>` against CGAL 5.4's
//! (tests/data/do_curves_intersect/gen.cpp): whether two of the segments meet in their interiors.

use std::io::Read;

use cgal_min::arr_segment_traits_2::Arr_segment_2;
use cgal_min::exact_predicates_exact_constructions_kernel::Point_2;
use cgal_min::surface_sweep_2_algorithms::do_curves_intersect;

fn h(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

#[test]
fn do_curves_intersect_matches_cgal() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/do_curves_intersect/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let (mut cases, mut positives) = (0usize, 0usize);
    for line in text.lines() {
        let mut t = line.split(' ');
        assert_eq!(t.next(), Some("c"));
        let n: usize = t.next().unwrap().parse().unwrap();
        let curves: Vec<Arr_segment_2> = (0..n)
            .map(|_| {
                let (x0, y0, x1, y1) = (h(t.next().unwrap()), h(t.next().unwrap()), h(t.next().unwrap()), h(t.next().unwrap()));
                Arr_segment_2::new(Point_2::new(x0, y0), Point_2::new(x1, y1))
            })
            .collect();
        assert_eq!(t.next(), Some("r"));
        let want = t.next() == Some("1");
        assert_eq!(do_curves_intersect(&curves), want, "case {cases}: {line}");
        positives += want as usize;
        cases += 1;
    }
    eprintln!("do_curves_intersect {cases} segment sets, {positives} intersecting");
    assert_eq!(cases, 300);
}
