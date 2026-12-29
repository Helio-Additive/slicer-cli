//! `--gcode-timing ORIGINAL OPTIMIZED`: the time estimates of two G-code files that are there (cli_gcode_timing.cpp).
use serde_json::json;
use libslic3r::gcode::g_code_processor::{ETimeMode, GCodeProcessor};
use libslic3r::multi_nozzle_utils::LayeredNozzleGroupResult;
use std::{fs::File, io::Read, path::Path, sync::Arc};

fn readable_input(path: &str) -> bool {
    if !Path::new(path).is_file() {
        return false;
    }
    let mut first = [0];
    File::open(path)
        .and_then(|mut f| f.read_exact(&mut first))
        .is_ok()
}

fn time_file(
    path: &str,
    seed: Option<Arc<LayeredNozzleGroupResult>>,
) -> Option<(f64, Option<Arc<LayeredNozzleGroupResult>>)> {
    let mut processor = GCodeProcessor::new();
    processor.set_quiet(true);
    if let Some(group) = seed {
        processor.initialize_from_shared_context(group);
    } else {
        processor.init_filament_maps_when_import_only_gcode();
    }
    processor.process_file(path, None).ok()?;
    let result = processor.result();
    let seconds = result.print_statistics.modes[ETimeMode::Normal as usize].time;
    if seconds.is_finite() && seconds > 0.0 {
        Some((f64::from(seconds), result.nozzle_group_result.clone()))
    } else {
        None
    }
}

/// Lines 258-272 `time_file` of the Orca engines: the printer's vendor is the caller's to say, before each file.
fn time_file_of_orca(path: &str, printer_vendor_bbl: bool) -> Option<f64> {
    let engine = crate::engine_choice::current();
    let seconds = if engine.is_orca() {
        use libslic3r_orca::gcode::g_code_processor::GCodeProcessor;
        let mut processor = GCodeProcessor::new(printer_vendor_bbl);
        processor.init_filament_maps_and_nozzle_type_when_import_only_gcode();
        processor.process_file(path).ok()?;
        processor.get_time(ETimeMode::Normal)
    } else {
        use libslic3r_snapmaker::gcode::g_code_processor::GCodeProcessor;
        let mut processor = GCodeProcessor::new(printer_vendor_bbl);
        processor.process_file(path).ok()?;
        f64::from(processor.get_time(ETimeMode::Normal))
    };
    (seconds.is_finite() && seconds > 0.0).then_some(seconds)
}

/// The words without `--engine NAME`, which the C++ programs do not have.
fn without_engine(args: &[String]) -> Vec<&str> {
    let mut words = args.iter().map(String::as_str);
    let mut kept = Vec::new();
    while let Some(word) = words.next() {
        match word {
            "--engine" | "-engine" => drop(words.next()),
            word if word.starts_with("--engine=") || word.starts_with("-engine=") => {}
            word => kept.push(word),
        }
    }
    kept
}

/// Lines 274-338 `run_gcode_timing_command`: the document on stdout and the exit status.
pub(crate) fn run(args: &[String]) -> u8 {
    let engine = crate::engine_choice::current();
    let mut document = json!({"schema_version": 1, "engine": engine.engine.front_end_names().engine, "engine_revision": engine.revision});
    let words = without_engine(args);
    let files = match (words.as_slice(), engine.is_bambu()) {
        (["--gcode-timing", original, optimized], true) => Ok((*original, *optimized, None)),
        (["--gcode-timing", _, _], false) => Err((64, "PRINTER_CONTEXT_REQUIRED")),
        (["--gcode-timing", original, optimized, "--printer-vendor-bbl", vendor @ ("true" | "false")], false) => Ok((*original, *optimized, Some(*vendor == "true"))),
        _ => Err((64, "CONFLICTING_ARGUMENTS")),
    };
    let timed = files.and_then(|(original, optimized, vendor)| {
        if !readable_input(original) || !readable_input(optimized) {
            return Err((1, "INPUT_UNREADABLE"));
        }
        let seconds = match vendor {
            Some(bbl) => time_file_of_orca(original, bbl).zip(time_file_of_orca(optimized, bbl)),
            None => time_file(original, None).and_then(|(first, group)| Some((first, time_file(optimized, group)?.0))),
        };
        seconds.ok_or((1, "TIMING_UNAVAILABLE"))
    });
    let status = match timed {
        Ok((original, optimized)) => {
            document["original_seconds"] = original.into();
            document["optimized_seconds"] = optimized.into();
            0
        }
        Err((status, code)) => {
            document["error_code"] = code.into();
            status
        }
    };
    println!("{}", libslic3r::app_slice::json_dump(&document));
    status
}
