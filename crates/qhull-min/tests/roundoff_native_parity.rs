//! qhull-min global_r.rs `qh_option` (with `c_format_g`, C's "%2.2g") and geom2_r.rs `qh_detroundoff` /
//! `qh_detmaxoutside` against qhull 2020.2 as the engine links it (tests/data/roundoff/gen.cpp, libqhullstatic_r):
//! 1,500 qh_option calls (option names, ints, reals of every magnitude including exact ties, from random starts of
//! qh.qhull_options up to its 512-byte buffer) and 3,000 qh_detroundoff calls on random inputs (dimension 2 to 5,
//! merging options, joggle, 'En', 'Rn', 'Wn', 'Qc', 'Qi'): every field it writes and qh.qhull_options equal.
use qhull_min::geom2_r::qh_detroundoff;
use qhull_min::global_r::qh_option;
use qhull_min::libqhull_r::QhT;
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn unhex(s: &str) -> String {
    if s == "-" {
        return String::new();
    }
    (0..s.len() / 2).map(|k| u8::from_str_radix(&s[2 * k..2 * k + 2], 16).unwrap() as char).collect()
}

fn hex(s: &str) -> String {
    if s.is_empty() {
        return "-".into();
    }
    s.bytes().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn roundoff_matches_qhull() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/roundoff/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut no, mut nr, mut bad) = (0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let mut qh = QhT::qh_zero();
        let got;
        if t[0] == "O" {
            qh.qhull_optionlen = t[1].parse().unwrap();
            qh.qhull_options = unhex(t[3]);
            assert_eq!(qh.qhull_options.len(), t[2].parse::<usize>().unwrap());
            assert_eq!(t[4], "|");
            let name = unhex(t[5]);
            let ival: i32 = t[7].parse().unwrap();
            let r = hd(t[9]);
            qh_option(&mut qh, &name, if t[6] == "1" { Some(ival) } else { None }, if t[8] == "1" { Some(r) } else { None });
            got = format!(" {} {}", qh.qhull_optionlen, hex(&qh.qhull_options));
            no += 1;
        } else {
            assert_eq!(t[0], "R");
            let b = |k: usize| t[k] == "1";
            qh.hull_dim = t[1].parse().unwrap();
            qh.MAXabs_coord = hd(t[2]);
            qh.MAXsumcoord = hd(t[3]);
            qh.MAXwidth = hd(t[4]);
            qh.max_outside = hd(t[5]);
            qh.SETroundoff = b(6);
            qh.DISTround = hd(t[7]);
            qh.MINdenom_1 = hd(t[8]);
            qh.RANDOMdist = b(9);
            qh.RANDOMfactor = hd(t[10]);
            qh.premerge_cos = hd(t[11]);
            qh.postmerge_cos = hd(t[12]);
            qh.premerge_centrum = hd(t[13]);
            qh.postmerge_centrum = hd(t[14]);
            qh.MERGEexact = b(15);
            qh.PREmerge = b(16);
            qh.POSTmerge = b(17);
            qh.MERGING = b(18);
            qh.JOGGLEmax = hd(t[19]);
            qh.KEEPcoplanar = b(20);
            qh.KEEPinside = b(21);
            qh.KEEPnearinside = b(22);
            qh.MINvisible = hd(t[23]);
            qh.MAXcoplanar = hd(t[24]);
            qh.APPROXhull = b(25);
            qh.MINoutside = hd(t[26]);
            qh.BESToutside = b(27);
            qh.FORCEoutput = b(28);
            qh.qhull_options = "  Qt".into();
            qh.qhull_optionlen = 4;
            qh_detroundoff(&mut qh);
            let mut s = String::new();
            for v in [qh.DISTround, qh.MINdenom, qh.MINdenom_1_2, qh.MINdenom_2, qh.ANGLEround, qh.premerge_cos, qh.postmerge_cos] {
                s += &format!(" {:016x}", v.to_bits());
            }
            for v in [qh.premerge_centrum, qh.postmerge_centrum, qh.ONEmerge, qh.NEARinside] {
                s += &format!(" {:016x}", v.to_bits());
            }
            s += &format!(" {}", qh.KEEPnearinside as i32);
            for v in [qh.MINvisible, qh.MAXcoplanar, qh.MINoutside, qh.WIDEfacet, qh.max_vertex, qh.min_vertex, qh.MAXoutside] {
                s += &format!(" {:016x}", v.to_bits());
            }
            s += &format!(" {} {}", qh.qhull_optionlen, hex(&qh.qhull_options));
            got = s;
            nr += 1;
        }
        if got != rhs {
            bad += 1;
            if first.is_none() {
                eprintln!("first difference: line {}: got {got} want {rhs}", ln + 1);
            }
            first.get_or_insert(format!("line {}: got {got} want {rhs}", ln + 1));
        }
    }
    eprintln!("roundoff: {no} qh_option calls, {nr} qh_detroundoff calls, {bad} differ");
    assert_eq!((no, nr), (1500, 3000));
    assert_eq!(bad, 0, "{}", first.unwrap_or_default());
}
