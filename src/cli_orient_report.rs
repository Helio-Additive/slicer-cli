//! src/cli_orient_report.cpp: the orientations the engine's Auto Orient weighed, read from its log lines, as one event.

use serde_json::{json, Value};

/// cli_orient_report.cpp 66-77 `read_numbers`: `count` numbers separated by blanks that are all of `text`.
fn read_numbers(text: &str, count: usize) -> Option<Vec<f64>> {
    let numbers: Option<Vec<f64>> = text
        .split_whitespace()
        // Not nan or inf, which the C++ stream does not read; the engine's -0.0000 is 0.
        .map(|word| word.parse::<f64>().ok().filter(|value| value.is_finite()).map(|value| if value == 0. { 0. } else { value }))
        .collect();
    numbers.filter(|numbers| numbers.len() == count)
}

/// cli_orient_report.cpp 84-114 `read_line`: "<key><x y z>, cost:<seven numbers>" (the pick's says "costs:") as a row.
fn read_line(message: &str, key: &str) -> Option<Value> {
    let at = message.find(key)?;
    if at != 0 && message.as_bytes()[at - 1] != b' ' {
        return None;
    }
    let line = &message[at + key.len()..];
    let cost = line.find(", cost")?;
    let colon = cost + line[cost..].find(':')?;
    let up = read_numbers(&line[..cost], 3)?;
    let values = read_numbers(&line[colon + 1..].replace(',', " "), 7)?;
    Some(json!({"orientation": up, "overhang": values[0], "bottom": values[1], "bottom_hull": values[2], "contour": values[3],
        "area_laf": values[4], "area_projected": values[5], "unprintability": values[6]}))
}

/// cli_orient_report.cpp 118-144 `orientations_weighed`: runs `orient` on `object`; `None` when its lines do not read.
pub(crate) fn orientations_weighed(object: &str, orient: impl FnOnce()) -> Option<Value> {
    let lines = libslic3r::orient::with_log(orient);
    let candidates: Vec<Value> = lines.iter().filter_map(|line| read_line(line, "orientation:")).collect();
    let best = lines.iter().filter_map(|line| read_line(line, "best:")).next_back()?;
    if candidates.is_empty() {
        return None;
    }
    let message = format!("--orient: the engine weighed {} orientations of '{object}'", candidates.len());
    Some(json!({"event": "orientation", "tag": "OrientationsWeighed", "object": object, "candidates": candidates, "best": best, "message": message}))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_of_the_engine_is_a_row() {
        let line = "[Orient.cpp:150 process] orientation:-0.0000  0.7071  0.7071, cost:1.5,\t2.0,\t3.0,\t4.0,\t5.0,\t0.0,\t6.0";
        assert_eq!(
            read_line(line, "orientation:"),
            Some(json!({"orientation": [0.0, 0.7071, 0.7071], "overhang": 1.5, "bottom": 2.0, "bottom_hull": 3.0, "contour": 4.0,
                "area_laf": 5.0, "area_projected": 0.0, "unprintability": 6.0}))
        );
        assert_eq!(read_line("best:0 0 1, costs:nan,\t2,\t3,\t4,\t5,\t0,\t6", "best:"), None);
    }
}
