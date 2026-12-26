//! MaterialColorResources of bbs_3mf.cpp against the pin (R1048, bbs_3mf.cpp:925-1046): has_textures,
//! start_element, end_element, merge, resolve and, through the attribute strings, parse_numbers. Each case starts
//! from a color group map, gives XML events to a first resources object and, after `m`, to a second one, merges
//! the second into the first and resolves the map.
//!
//! `tests/data/bbs_3mf_material_colors/vectors.txt.gz` is the output of `gen.cpp` beside it (gzip -9n), which
//! compiles the pin's bbs_3mf.cpp into itself and links the engine's libslic3r.
use std::collections::BTreeMap;
use std::io::Read;

use libslic3r::format::bbs_3mf::MaterialColorResources;

fn read_vectors() -> String {
    let path = format!("{}/tests/data/bbs_3mf_material_colors/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(path).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

fn text(h: &str) -> String {
    if h == "-" {
        return String::new();
    }
    String::from_utf8((0..h.len()).step_by(2).map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap()).collect()).unwrap()
}

fn hex(v: &str) -> String {
    if v.is_empty() {
        "-".to_string()
    } else {
        v.bytes().map(|b| format!("{b:02x}")).collect()
    }
}

#[test]
fn bbs_3mf_material_colors_match_the_pin() {
    let vectors = read_vectors();
    let mut cases = 0;
    for line in vectors.lines() {
        let (input, want) = line.split_once(" -> ").unwrap();
        let (groups_part, events_part) = input.split_once(" |").unwrap();
        let mut g = groups_part.split(' ');
        assert_eq!(g.next(), Some("case"));
        let mut groups: BTreeMap<i32, Vec<String>> = BTreeMap::new();
        let n: usize = g.next().unwrap().parse().unwrap();
        for _ in 0..n {
            let id: i32 = g.next().unwrap().parse().unwrap();
            let m: usize = g.next().unwrap().parse().unwrap();
            groups.insert(id, (0..m).map(|_| text(g.next().unwrap())).collect());
        }
        let mut first = MaterialColorResources::default();
        let mut second = MaterialColorResources::default();
        let mut use_second = false;
        let mut e = events_part.split_whitespace();
        while let Some(kind) = e.next() {
            match kind {
                "m" => use_second = true,
                "e" => {
                    let name = text(e.next().unwrap());
                    if use_second { &mut second } else { &mut first }.end_element(&name);
                }
                "s" => {
                    let name = text(e.next().unwrap());
                    let n: usize = e.next().unwrap().parse().unwrap();
                    let attributes: Vec<(String, String)> =
                        (0..n).map(|_| (text(e.next().unwrap()), text(e.next().unwrap()))).collect();
                    if use_second { &mut second } else { &mut first }.start_element(&name, &attributes, &mut groups);
                }
                other => panic!("event {other}"),
            }
        }
        first.merge(&second);
        first.resolve(&mut groups);
        let mut got = vec![(first.has_textures() as i32).to_string(), groups.len().to_string()];
        for (id, colors) in &groups {
            got.push(id.to_string());
            got.push(colors.len().to_string());
            got.extend(colors.iter().map(|c| hex(c)));
        }
        assert_eq!(got.join(" "), want, "{line}");
        cases += 1;
    }
    assert_eq!(cases, 500);
}
