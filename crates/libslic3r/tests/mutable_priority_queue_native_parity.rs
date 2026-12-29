//! Native parity of MutablePriorityQueue (MutablePriorityQueue.hpp:8-165; crate::mutable_priority_queue):
//! make_mutable_priority_queue with ResetIndexWhenRemoved true and false, reserve, push, pop, top, remove,
//! update (through update_heap_up / update_heap_down), size, empty and the heap iteration, on random
//! operation sequences with tied keys, against vectors the pin's queue wrote
//! (tests/data/mutable_priority_queue/gen.cpp): after every operation the heap order and the index the
//! setter stored for every element.
use libslic3r::mutable_priority_queue::make_mutable_priority_queue;
use std::cell::RefCell;
use std::io::Read;
use std::rc::Rc;

#[derive(Clone, Copy)]
struct E {
    id: usize,
    key: i32,
}

#[test]
fn mutable_priority_queue_matches_the_pin() {
    let file = std::fs::File::open(format!("{}/tests/data/mutable_priority_queue/vectors.txt.gz", env!("CARGO_MANIFEST_DIR"))).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut ops_total, mut bad) = (0usize, 0usize, 0usize);
    let mut first = Vec::new();
    for row in text.lines() {
        let (lhs, rhs) = row.split_once(" -> ").expect("arrow");
        let t: Vec<i64> = lhs.split_ascii_whitespace().skip(1).map(|s| s.parse().unwrap()).collect();
        let reset = t[0] == 1;
        let nops = t[1] as usize;
        let pos: Rc<RefCell<Vec<i64>>> = Rc::new(RefCell::new(vec![-1; 16]));
        let p2 = pos.clone();
        let mut q = make_mutable_priority_queue(
            reset,
            move |e: &E, i: usize| {
                p2.borrow_mut()[e.id] = if i == usize::MAX { -1 } else { i as i64 };
            },
            |a: &E, b: &E| a.key < b.key,
        );
        q.reserve(8);
        let mut inq = vec![false; 16];
        let mut got: Vec<String> = Vec::new();
        for k in 0..nops {
            let (op, id, key) = (t[2 + 3 * k], t[3 + 3 * k] as usize, t[4 + 3 * k] as i32);
            match op {
                0 if !inq[id] => {
                    q.push(E { id, key });
                    inq[id] = true;
                }
                1 if !q.is_empty() => {
                    let top = q.top().expect("top").id;
                    inq[top] = false;
                    q.pop();
                }
                2 if inq[id] => {
                    let idx = pos.borrow()[id] as usize;
                    q.get_mut(idx).expect("element").key = key;
                    q.update(idx);
                }
                3 if inq[id] => {
                    let idx = pos.borrow()[id] as usize;
                    q.remove(idx);
                    inq[id] = false;
                }
                _ => {}
            }
            ops_total += 1;
            got.push(q.size().to_string());
            got.extend(q.iter().map(|e| e.id.to_string()));
            got.push(";".into());
            got.extend(pos.borrow().iter().map(|v| v.to_string()));
        }
        let want: Vec<String> = rhs.split_ascii_whitespace().map(|s| s.to_string()).collect();
        cases += 1;
        if got != want {
            bad += 1;
            if first.len() < 3 {
                first.push(format!("{} | got {}", row.chars().take(200).collect::<String>(), got.join(" ").chars().take(300).collect::<String>()));
            }
        }
    }
    eprintln!("MutablePriorityQueue: {cases} sequences, {ops_total} operations, {bad} mismatching sequences");
    assert_eq!(cases, 3000);
    assert!(first.is_empty(), "{bad} mismatches:\n{}", first.join("\n"));
}
