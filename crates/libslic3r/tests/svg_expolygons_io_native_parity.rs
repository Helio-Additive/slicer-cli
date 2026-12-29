//! svg.rs dump_expolygon_to_json, dump_expolygons_to_json, load_expolygons_from_json, dump_expolygons_to_txt and
//! load_expolygons_from_txt against SVG.cpp 617-760 (tests/data/svg_expolygons_io/gen.cpp): over 200 sets of 0 to 3
//! ExPolygons, the text each dump writes (line for line and the trailing newline) and the ExPolygons each load reads
//! back from the pin's files.
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use libslic3r::svg::{dump_expolygon_to_json, dump_expolygons_to_json, dump_expolygons_to_txt, load_expolygons_from_json, load_expolygons_from_txt};
use std::io::Read;

fn parse_ex(t: &[i64]) -> Vec<ExPolygon> {
    let mut at = 1usize;
    let mut ring = |at: &mut usize| -> Polygon {
        let n = t[*at] as usize;
        let p = Polygon::from_points((0..n).map(|k| Point::new(t[*at + 1 + 2 * k], t[*at + 2 + 2 * k])).collect());
        *at += 1 + 2 * n;
        p
    };
    let mut out = Vec::new();
    for _ in 0..t[0] {
        let contour = ring(&mut at);
        let nh = t[at] as usize;
        at += 1;
        let holes = (0..nh).map(|_| ring(&mut at)).collect();
        out.push(ExPolygon { contour, holes });
    }
    out
}

fn pex(es: &[ExPolygon]) -> String {
    let mut s = format!("{}", es.len());
    for e in es {
        s.push_str(&format!(" {}", e.contour.points.len()));
        for p in &e.contour.points {
            s.push_str(&format!(" {} {}", p.x, p.y));
        }
        s.push_str(&format!(" {}", e.holes.len()));
        for h in &e.holes {
            s.push_str(&format!(" {}", h.points.len()));
            for p in &h.points {
                s.push_str(&format!(" {} {}", p.x, p.y));
            }
        }
    }
    s
}

#[derive(Default)]
struct Case {
    input: String,
    files: [Vec<String>; 3],
    ends: [Option<bool>; 3],
    lj: String,
    lt: String,
}

#[test]
fn svg_expolygons_io_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/svg_expolygons_io/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let mut cases: Vec<Case> = Vec::new();
    for row in text.lines() {
        let (tag, rest) = row.split_once(' ').unwrap_or((row, ""));
        match tag {
            "C" => cases.push(Case::default()),
            "I" => cases.last_mut().unwrap().input = rest.to_string(),
            "J1" => cases.last_mut().unwrap().files[0].push(rest.to_string()),
            "J2" => cases.last_mut().unwrap().files[1].push(rest.to_string()),
            "T" => cases.last_mut().unwrap().files[2].push(rest.to_string()),
            "J1E" => cases.last_mut().unwrap().ends[0] = Some(rest == "1"),
            "J2E" => cases.last_mut().unwrap().ends[1] = Some(rest == "1"),
            "TE" => cases.last_mut().unwrap().ends[2] = Some(rest == "1"),
            "LJ" => cases.last_mut().unwrap().lj = rest.to_string(),
            "LT" => cases.last_mut().unwrap().lt = rest.to_string(),
            _ => panic!("tag {tag}"),
        }
    }
    let dir = std::env::temp_dir().join(format!("svg_expolygons_io_native_parity_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (j1, j2, tx) = (dir.join("one.json"), dir.join("all.json"), dir.join("all.txt"));
    let (mut bad, mut first) = (0usize, Vec::new());
    for (c, case) in cases.iter().enumerate() {
        let t: Vec<i64> = case.input.split_ascii_whitespace().map(|s| s.parse().unwrap()).collect();
        let es = parse_ex(&t);
        let mut problems = Vec::new();
        let mut check = |k: usize, path: &std::path::Path, what: &str| {
            let got = std::fs::read_to_string(path).unwrap_or_default();
            let lines: Vec<String> = got.lines().map(|l| l.to_string()).collect();
            if lines != case.files[k] || case.ends[k] != Some(got.ends_with('\n')) {
                problems.push(format!("{what}: want {:?} got {:?}", case.files[k].iter().take(3).collect::<Vec<_>>(), lines.iter().take(3).collect::<Vec<_>>()));
            }
        };
        if !es.is_empty() {
            dump_expolygon_to_json(&es[0], j1.to_str().unwrap());
            check(0, &j1, "dumpExPolygonToJson");
        }
        dump_expolygons_to_json(&es, j2.to_str().unwrap());
        check(1, &j2, "dumpExPolygonsToJson");
        dump_expolygons_to_txt(&es, tx.to_str().unwrap());
        check(2, &tx, "dumpExPolygonsToTxt");
        // the loads read the pin's files
        let pin_json = case.files[1].join("\n") + if case.ends[1] == Some(true) { "\n" } else { "" };
        std::fs::write(&j2, pin_json).unwrap();
        let lj = pex(&load_expolygons_from_json(j2.to_str().unwrap()));
        if lj != case.lj {
            problems.push(format!("loadExPolygonsFromJson: want {} got {lj}", case.lj));
        }
        let pin_txt = case.files[2].join("\n") + if case.ends[2] == Some(true) { "\n" } else { "" };
        std::fs::write(&tx, pin_txt).unwrap();
        let lt = pex(&load_expolygons_from_txt(tx.to_str().unwrap()));
        if lt != case.lt {
            problems.push(format!("loadExPolygonsFromTxt: want {} got {lt}", case.lt));
        }
        if !problems.is_empty() {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("case {c}: {}", problems.join("; ")));
            }
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
    eprintln!("ExPolygons JSON / TXT: {} cases, {bad} differing", cases.len());
    assert_eq!(cases.len(), 200);
    assert!(first.is_empty(), "{bad} differing:\n{}", first.join("\n"));
}
