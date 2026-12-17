//! R1053: the enumerators and the integer and point types of the pin's clipper (src/clipper/clipper.hpp, namespace
//! ClipperLib, and its XYZ build clipper_z.hpp, namespace ClipperLib_Z) against `clipper.rs` as `libslic3r::clipper`
//! and `libslic3r::clipper_lib_z` compile it. Vectors: tests/data/clipper_enumerators/gen.cpp (slicer_cli's own build).
#![allow(non_snake_case)]

macro_rules! value_in {
    ($m:path, $name:expr) => {{
        use $m as c;
        use std::mem::size_of;
        match $name {
            "ctIntersection" => Some(c::ClipType::ctIntersection as i64),
            "ctUnion" => Some(c::ClipType::ctUnion as i64),
            "ctDifference" => Some(c::ClipType::ctDifference as i64),
            "ctXor" => Some(c::ClipType::ctXor as i64),
            "ptSubject" => Some(c::PolyType::ptSubject as i64),
            "ptClip" => Some(c::PolyType::ptClip as i64),
            "pftEvenOdd" => Some(c::PolyFillType::pftEvenOdd as i64),
            "pftNonZero" => Some(c::PolyFillType::pftNonZero as i64),
            "pftPositive" => Some(c::PolyFillType::pftPositive as i64),
            "pftNegative" => Some(c::PolyFillType::pftNegative as i64),
            "jtSquare" => Some(c::JoinType::jtSquare as i64),
            "jtRound" => Some(c::JoinType::jtRound as i64),
            "jtMiter" => Some(c::JoinType::jtMiter as i64),
            "etClosedPolygon" => Some(c::EndType::etClosedPolygon as i64),
            "etClosedLine" => Some(c::EndType::etClosedLine as i64),
            "etOpenButt" => Some(c::EndType::etOpenButt as i64),
            "etOpenSquare" => Some(c::EndType::etOpenSquare as i64),
            "etOpenRound" => Some(c::EndType::etOpenRound as i64),
            "sizeof_cInt" => Some(size_of::<c::cInt>() as i64),
            "cInt_is_signed" => Some((c::cInt::MIN < 0) as i64),
            "sizeof_IntPoint" => Some(size_of::<c::IntPoint>() as i64),
            "IntPoint_coordinates" => Some((size_of::<c::IntPoint>() / size_of::<c::cInt>()) as i64),
            _ => None,
        }
    }};
}

/// The enum an enumerator belongs to, by the prefix clipper.hpp gives its enumerators.
fn enum_of(variant: &str) -> &'static str {
    if variant.starts_with("pft") {
        "PolyFillType"
    } else if variant.starts_with("ct") {
        "ClipType"
    } else if variant.starts_with("pt") {
        "PolyType"
    } else if variant.starts_with("jt") {
        "JoinType"
    } else if variant.starts_with("et") {
        "EndType"
    } else {
        ""
    }
}

#[test]
fn clipper_enumerators_match_the_pin() {
    let text = include_str!("data/clipper_enumerators/vectors.txt");
    let (mut n, mut nz, mut scoped) = (0usize, 0usize, 0usize);
    let mut bad: Vec<String> = Vec::new();
    for line in text.lines() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        assert_eq!(t.len(), 3, "{line}");
        let want: i64 = t[2].parse().unwrap();
        // `EndType::etOpenButt`: the scoped spelling of the same enumerator
        let name = match t[1].split_once("::") {
            Some((ty, variant)) => {
                scoped += 1;
                assert_eq!(enum_of(variant), ty, "{line}");
                variant
            }
            None => t[1],
        };
        let got = match t[0] {
            "ClipperLib" => {
                n += 1;
                value_in!(libslic3r::clipper, name)
            }
            "ClipperLib_Z" => {
                nz += 1;
                value_in!(libslic3r::clipper_lib_z, name)
            }
            other => panic!("namespace {other}"),
        };
        if got != Some(want) {
            bad.push(format!("{line}: got {got:?}"));
        }
    }
    eprintln!("clipper enumerators: ClipperLib {n} ({scoped} scoped), ClipperLib_Z {nz}: {} differ", bad.len());
    assert_eq!((n, nz, scoped), (29, 22, 7));
    assert!(bad.is_empty(), "{bad:?}");
}
