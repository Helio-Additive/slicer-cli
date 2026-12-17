//! cut_utils.rs CutProgressRange (sub, report, canceled, map; CutUtils.hpp 27-61) and Cut::was_canceled /
//! set_progress against the engine's code (tests/data/cut_progress/gen.cpp): 400 ranges with up to twelve
//! operations each, every reported percent and message and every canceled() answer equal.
use libslic3r::cut_utils::{Cut, CutCancelCallback, CutProgressCallback, CutProgressRange, CutSetProgress};
use std::cell::{Cell, RefCell};
use std::io::Read;
use std::rc::Rc;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn cut_progress_matches_the_engine() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/cut_progress/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let last: Rc<RefCell<Option<(i32, String)>>> = Rc::new(RefCell::new(None));
    let flag = Rc::new(Cell::new(false));
    let last2 = last.clone();
    let cb: CutProgressCallback = Rc::new(move |percent: i32, msg: Option<&str>| {
        *last2.borrow_mut() = Some((percent, msg.unwrap_or("<null>").to_string()));
    });
    let flag2 = flag.clone();
    let cancel: CutCancelCallback = Rc::new(move || flag2.get());
    let mut r = CutProgressRange::new();
    let (mut ops, mut bad) = (0usize, 0usize);
    for row in text.lines() {
        let t: Vec<&str> = row.split_ascii_whitespace().collect();
        match t[0] {
            "N" => {
                r = if t[1] == "0" {
                    CutProgressRange::new()
                } else {
                    CutProgressRange::with_callbacks(Some(cb.clone()), if t[2] == "0" { None } else { Some(cancel.clone()) })
                };
            }
            "S" => {
                r = r.sub(hd(t[1]), hd(t[2]));
                ops += 1;
            }
            "R" => {
                ops += 1;
                *last.borrow_mut() = None;
                r.report(hd(t[1]), if t[2] == "1" { Some("step") } else { None });
                let got = last.borrow().clone();
                let want = if t[3] == "1" { Some((t[4].parse::<i32>().unwrap(), t[5].to_string())) } else { None };
                if got != want {
                    bad += 1;
                }
            }
            "C" => {
                ops += 1;
                flag.set(t[1] == "1");
                if r.canceled() != (t[2] == "1") {
                    bad += 1;
                }
            }
            "W" => {
                let mut cut = Cut::new();
                let w0 = cut.was_canceled();
                CutSetProgress::set_progress((Some(cb.clone()), Some(cancel.clone())), &mut cut);
                if (w0 as i32).to_string() != t[1] || (cut.was_canceled() as i32).to_string() != t[2] {
                    bad += 1;
                }
            }
            other => panic!("unexpected row {other}"),
        }
    }
    eprintln!("CutProgressRange: {} of {ops} operations equal", ops - bad);
    assert!(ops > 2000);
    assert_eq!(bad, 0);
}
