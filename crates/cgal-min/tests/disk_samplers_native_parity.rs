//! CGAL 5.4's disk samplers (Surface_mesh_segmentation/internal/Disk_samplers.h) against CGAL
//! compiled with the engine's flags (tests/data/disk_samplers/gen.cpp): every Vogel (the SDF default)
//! and Polar sample bit for bit, which also checks that Rust's separate `cos` / `sin` give what
//! clang's folded `__sincos_stret` gives on their angles. On 96 Concentric angles they differ by an
//! ulp: those samples are a finding, checked against a separate-call replica (see the test's doc).

use std::collections::HashMap;
use std::io::Read;

use cgal_min::surface_mesh_segmentation::internal::disk_samplers::*;

/// Every Vogel (both arms) and polar sample is asserted bit-equal to CGAL 5.4's. A concentric sample
/// is asserted bit-equal to the pin's unless the vectors carry a "KD n k x y" line for it: the pin's
/// cos(Q) and sin(Q) are folded by clang into one `__sincos_stret` call that differs from separate
/// calls by an ulp there. For those samples the test asserts that the pin's sample and the port's
/// differ, that the port's equals the generator's separate-call replica, and that there are exactly
/// 96 of them. They are a FINDING, not a pass: `concentric_disk_sampling` is not exact and is not
/// evidence (cgal-min has no FFI to call `__sincos_stret`).
#[test]
fn disk_samplers_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/disk_samplers/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut separate: HashMap<(usize, usize), (String, String)> = HashMap::new();
    for line in text.lines().filter(|l| l.starts_with("KD ")) {
        let t: Vec<&str> = line.split(' ').collect();
        separate.insert((t[1].parse().unwrap(), t[2].parse().unwrap()), (t[3].to_string(), t[4].to_string()));
    }
    let (mut lines, mut samples, mut concentric_exact, mut findings) = (0usize, 0usize, 0usize, 0usize);
    for line in text.lines().filter(|l| !l.starts_with("KD ")) {
        let t: Vec<&str> = line.split(' ').collect();
        let n: usize = t[1].parse().unwrap();
        let mut s = Vec::new();
        match t[0] {
            "V" => vogel_disk_sampling(false, n, &mut s),
            "U" => vogel_disk_sampling(true, n, &mut s),
            "P" => polar_disk_sampling(n, &mut s),
            "K" => concentric_disk_sampling(n, &mut s),
            other => panic!("unknown tag {other}"),
        }
        assert_eq!(t[2].parse::<usize>().unwrap(), s.len(), "{line}");
        for (k, (x, y, w)) in s.iter().enumerate() {
            let want = (t[3 + 3 * k], t[4 + 3 * k], t[5 + 3 * k]);
            let got = (format!("{:x}", x.to_bits()), format!("{:x}", y.to_bits()), format!("{:x}", w.to_bits()));
            if t[0] == "K" {
                if let Some((sx, sy)) = separate.get(&(n, k)) {
                    // FINDING: the pin's sample comes from the folded sincos
                    assert_ne!((got.0.as_str(), got.1.as_str()), (want.0, want.1), "K n={n} sample {k}");
                    assert_eq!((got.0.as_str(), got.1.as_str()), (sx.as_str(), sy.as_str()), "K n={n} sample {k} (separate calls)");
                    assert_eq!(got.2.as_str(), want.2, "K n={n} sample {k} weight");
                    findings += 1;
                    continue;
                }
                concentric_exact += 1;
            }
            assert_eq!((got.0.as_str(), got.1.as_str(), got.2.as_str()), want, "{} n={} sample {}", t[0], n, k);
        }
        lines += 1;
        samples += s.len();
    }
    eprintln!(
        "disk_samplers_native_parity: {lines} sample sets, {samples} samples; Vogel (both) and Polar all equal; \
         Concentric {concentric_exact} equal; FINDING (not a pass): {findings} concentric samples differ from the pin \
         by the folded __sincos_stret and equal the separate-call replica"
    );
    assert_eq!(lines, 600);
    assert_eq!(findings, separate.len());
    assert_eq!(findings, 96);
}
