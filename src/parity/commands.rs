//! The `slice` and `compare` commands of `slicer-parity`.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use tempfile::{NamedTempFile, TempDir};

use crate::engine_choice::EngineChoice;

use super::{
    config::JobConfig,
    cpp_engine::{default_cpp_binary, run_cpp_slice},
    locations::{materialize_input, prepare_output, write_json_to_location, PreparedOutput},
};

/// Which side of the comparison to run.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Side {
    /// The C++ program of the job's engine, run as a subprocess.
    Cpp,
    /// The Rust port (`crates/libslic3r`), run in-process.
    Rust,
}

pub struct SliceArgs {
    pub config: String,
    pub cpp_binary: Option<PathBuf>,
    pub verbose: bool,
    pub dry_run: bool,
    pub side: Side,
}

pub struct CompareArgs {
    pub config: String,
    pub cpp_binary: Option<PathBuf>,
    pub verbose: bool,
}

/// A job whose slicer config has been resolved to a temp file. Shared by the
/// `slice` and `compare` commands.
struct ResolvedJob {
    engine: &'static EngineChoice,
    input_kind: String,
    input_path: PathBuf,
    output: PreparedOutput,
    cpp_binary: PathBuf,
    /// Resolved flat settings bundle (STL inputs only); held alive so its
    /// on-disk path stays valid for the duration of slicing.
    temp_config: Option<NamedTempFile>,
    _temp_dirs: Vec<TempDir>,
}

impl ResolvedJob {
    /// Path to the resolved settings bundle, if one was produced (STL inputs).
    fn config_path(&self) -> Option<&Path> {
        self.temp_config.as_ref().map(NamedTempFile::path)
    }
}

/// Load the job config, find the input model, prepare the output location,
/// resolve the `slicer_cli` binary, and (for STL inputs) resolve the settings
/// into a temp file. Both engines are then given that same file.
fn resolve_job(config: &str, cpp_binary: Option<PathBuf>) -> Result<ResolvedJob, String> {
    let job = JobConfig::load_arg(config)?;
    let engine = EngineChoice::named(job.engine.as_deref().unwrap_or("bambu"))?;
    let mut temp_dirs = Vec::new();
    let input_location = job.input.location()?;
    let input_kind = job.input.kind(&input_location)?;
    let input_path = materialize_input(&input_location, "input", &mut temp_dirs)?;
    let output = prepare_output(&job.output.location()?)?;

    let cpp_binary = cpp_binary
        .or_else(|| job.cpp_binary.clone())
        .or_else(|| std::env::var_os("BAMBUSTUDIO_SLICER").filter(|_| engine.name == "bambu").map(PathBuf::from))
        .unwrap_or_else(|| default_cpp_binary(engine));

    let mut temp_config = None;
    let resolved_config_location = job.output.resolved_config_location()?;

    if input_kind == "stl" {
        let resolved = job
            .input_config(&mut temp_dirs)?
            .ok_or_else(|| "STL input requires input.config".to_owned())?;
        let mut file =
            NamedTempFile::new().map_err(|e| format!("create temp slicer config: {e}"))?;
        serde_json::to_writer_pretty(&mut file, &resolved)
            .map_err(|e| format!("write temp slicer config: {e}"))?;
        file.as_file_mut()
            .sync_all()
            .map_err(|e| format!("flush temp slicer config: {e}"))?;

        if let Some(location) = &resolved_config_location {
            write_json_to_location(location, &resolved)?;
        }
        temp_config = Some(file);
    } else if input_kind != "3mf" {
        return Err(format!("unsupported input type: {input_kind}"));
    }

    Ok(ResolvedJob {
        engine,
        input_kind,
        input_path,
        output,
        cpp_binary,
        temp_config,
        _temp_dirs: temp_dirs,
    })
}

/// Slice with the Rust engine. An STL takes the resolved settings bundle; a
/// Bambu Studio 3MF carries its own, which a resolved bundle overrides.
fn run_rust_slice(resolved: &ResolvedJob, output: &Path) -> Result<(), String> {
    resolved.engine.install()?;
    match resolved.input_kind.as_str() {
        "stl" => {
            let config_path = resolved
                .config_path()
                .ok_or_else(|| "rust engine requires a resolved slicer config".to_owned())?;
            libslic3r::app_slice::slice_to_gcode(&resolved.input_path, config_path, output)
        }
        _ => libslic3r::app_slice::slice_3mf_to_gcode(
            &resolved.input_path,
            resolved.config_path(),
            output,
        ),
    }
    .map_err(|e| format!("rust engine slice failed: {e:#}"))
}

pub fn slice(args: SliceArgs) -> Result<u8, String> {
    let resolved = resolve_job(&args.config, args.cpp_binary.clone())?;

    match args.side {
        Side::Cpp => run_cpp_slice(
            resolved.engine,
            &resolved.cpp_binary,
            &resolved.input_path,
            resolved.config_path(),
            &resolved.output.local_path,
            args.verbose,
            args.dry_run,
        ),
        Side::Rust => {
            if args.dry_run {
                println!(
                    "rust-engine slice {} --output {}",
                    resolved.input_path.display(),
                    resolved.output.requested
                );
                return Ok(0);
            }
            if let Some(parent) = resolved.output.local_path.parent() {
                std::fs::create_dir_all(parent)
                    .map_err(|e| format!("create {}: {e}", parent.display()))?;
            }
            run_rust_slice(&resolved, &resolved.output.local_path)?;
            Ok(0)
        }
    }
}

/// Slice the same job with both engines (C++ subprocess, Rust in-process) and
/// print a diff of the two G-code outputs. Exit status 0 when they are
/// byte-identical, 1 when they differ.
pub fn compare(args: CompareArgs) -> Result<u8, String> {
    let resolved = resolve_job(&args.config, args.cpp_binary.clone())?;

    let tmp = TempDir::new().map_err(|e| format!("create temp dir for compare: {e}"))?;
    let cpp_out = tmp.path().join("cpp.gcode");
    let rust_out = tmp.path().join("rust.gcode");

    // C++ engine (subprocess). Wall-clock timed for slice-time parity (R387).
    // The subprocess time includes process spawn/teardown, which the in-process
    // Rust path does not pay; treat the ratio as an order-of-magnitude guide, not
    // a microbenchmark. Set COMPARE_TIMING_RUNS=N to take the min over N Rust runs.
    let cpp_start = std::time::Instant::now();
    let cpp_code = run_cpp_slice(
        resolved.engine,
        &resolved.cpp_binary,
        &resolved.input_path,
        resolved.config_path(),
        &cpp_out,
        args.verbose,
        false,
    )?;
    let cpp_secs = cpp_start.elapsed().as_secs_f64();
    if cpp_code != 0 {
        return Err(format!("{} exited with code {cpp_code}", resolved.engine.cpp_program));
    }

    // Rust engine (in-process). Optionally re-run to report the best-of-N time,
    // which suppresses first-run cold-cache noise when comparing against C++.
    let timing_runs: u32 = std::env::var("COMPARE_TIMING_RUNS")
        .ok()
        .and_then(|v| v.parse().ok())
        .filter(|&n| n >= 1)
        .unwrap_or(1);
    let mut rust_secs = f64::INFINITY;
    for _ in 0..timing_runs {
        let rust_start = std::time::Instant::now();
        run_rust_slice(&resolved, &rust_out)?;
        rust_secs = rust_secs.min(rust_start.elapsed().as_secs_f64());
    }

    let cpp_gcode = std::fs::read(&cpp_out)
        .map_err(|e| format!("read C++ gcode {}: {e}", cpp_out.display()))?;
    let rust_gcode = std::fs::read(&rust_out)
        .map_err(|e| format!("read rust gcode {}: {e}", rust_out.display()))?;

    if let Ok(keep) = std::env::var("COMPARE_KEEP_DIR") {
        let keep = Path::new(&keep);
        std::fs::create_dir_all(keep).map_err(|e| format!("create {}: {e}", keep.display()))?;
        std::fs::write(keep.join(format!("{}.gcode", resolved.engine.name)), &cpp_gcode)
            .and_then(|()| std::fs::write(keep.join("rust.gcode"), &rust_gcode))
            .map_err(|e| format!("write G-code into {}: {e}", keep.display()))?;
    }

    let report = diff_gcode(resolved.engine.name, &cpp_gcode, &rust_gcode);
    print!("{report}");
    print!("{}", timing_report(resolved.engine.name, cpp_secs, rust_secs, timing_runs));

    if cpp_gcode == rust_gcode {
        Ok(0)
    } else {
        Ok(1)
    }
}

/// Format the slice-time parity section: per-engine wall-clock and the
/// rust/C++ ratio. Complements the physical-equivalence diff — a toolpath can
/// be shape-correct yet far slower, which the user tracks separately (R387).
fn timing_report(cpp: &str, cpp_secs: f64, rust_secs: f64, rust_runs: u32) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();
    let _ = writeln!(out, "--- slice time (wall-clock) ---");
    let _ = writeln!(
        out,
        "{:<15} {cpp_secs:.3}s  (subprocess, incl. spawn)",
        format!("{cpp} (C++)")
    );
    let runs_note = if rust_runs > 1 {
        format!("  (best of {rust_runs})")
    } else {
        String::new()
    };
    let _ = writeln!(out, "rust            {rust_secs:.3}s{runs_note}");
    if cpp_secs > 0.0 && rust_secs.is_finite() {
        let ratio = rust_secs / cpp_secs;
        let verdict = if ratio <= 1.10 {
            "at parity (<=1.10x)"
        } else if ratio <= 2.0 {
            "slower"
        } else {
            "much slower"
        };
        let _ = writeln!(out, "ratio rust/{cpp} {ratio:.2}x  ({verdict})");
    }
    out
}

/// Build the comparison report string for two G-code byte buffers.
fn diff_gcode(cpp: &str, cpp_bytes: &[u8], rust: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    use std::fmt::Write as _;

    let cpp_text = String::from_utf8_lossy(cpp_bytes);
    let rust_text = String::from_utf8_lossy(rust);
    let cpp_lines: Vec<&str> = cpp_text.lines().collect();
    let rust_lines: Vec<&str> = rust_text.lines().collect();

    let cpp_sha = hex(&Sha256::digest(cpp_bytes));
    let rust_sha = hex(&Sha256::digest(rust));
    let identical = cpp_bytes == rust;

    let mut out = String::new();
    let _ = writeln!(out, "=== G-code comparison: {cpp} (C++) vs rust ===");
    let _ = writeln!(
        out,
        "total lines     {cpp}={}  rust={}",
        cpp_lines.len(),
        rust_lines.len()
    );
    let _ = writeln!(out, "sha256 {cpp:<8}{cpp_sha}");
    let _ = writeln!(out, "sha256 rust     {rust_sha}");
    let _ = writeln!(
        out,
        "byte-identical  {}",
        if identical { "YES" } else { "NO" }
    );

    // First differing line + count of differing lines.
    let max_lines = cpp_lines.len().max(rust_lines.len());
    let mut first_diff: Option<usize> = None;
    let mut diff_count = 0usize;
    for i in 0..max_lines {
        let n = cpp_lines.get(i).copied();
        let r = rust_lines.get(i).copied();
        if n != r {
            if first_diff.is_none() {
                first_diff = Some(i);
            }
            diff_count += 1;
        }
    }
    let _ = writeln!(out, "differing lines {diff_count}");
    match first_diff {
        Some(i) => {
            let _ = writeln!(out, "first divergence at line {}", i + 1);
            let _ = writeln!(
                out,
                "  {cpp}: {}",
                cpp_lines.get(i).copied().unwrap_or("<EOF>")
            );
            let _ = writeln!(
                out,
                "  rust:   {}",
                rust_lines.get(i).copied().unwrap_or("<EOF>")
            );
        }
        None => {
            let _ = writeln!(out, "first divergence none (line sequences match)");
        }
    }

    // Parsed summary diff.
    let _ = writeln!(out, "--- parsed summary ---");
    summary_field(&mut out, cpp, "total filament length", &cpp_lines, &rust_lines);
    summary_field(&mut out, cpp, "total layer number", &cpp_lines, &rust_lines);

    let cpp_features = feature_counts(&cpp_lines);
    let rust_features = feature_counts(&rust_lines);
    let _ = writeln!(out, "FEATURE tag counts ({cpp} vs rust):");
    let mut all_tags: Vec<&String> = cpp_features.keys().chain(rust_features.keys()).collect();
    all_tags.sort();
    all_tags.dedup();
    if all_tags.is_empty() {
        let _ = writeln!(out, "  (no ; FEATURE: tags found)");
    }
    for tag in all_tags {
        let n = cpp_features.get(tag).copied().unwrap_or(0);
        let r = rust_features.get(tag).copied().unwrap_or(0);
        let flag = if n == r { "" } else { "  <-- differs" };
        let _ = writeln!(out, "  {tag:<24} {cpp}={n:<6} rust={r}{flag}");
    }

    out
}

/// Print the first matching `; <label>` value from each side.
fn summary_field(out: &mut String, cpp: &str, label: &str, cpp_lines: &[&str], rust: &[&str]) {
    use std::fmt::Write as _;
    let needle = format!("; {label}");
    let find = |lines: &[&str]| -> Option<String> {
        lines
            .iter()
            .find(|l| l.trim_start().starts_with(&needle))
            .map(|l| l.trim().to_string())
    };
    let n = find(cpp_lines);
    let r = find(rust);
    let _ = writeln!(out, "{label}:");
    let _ = writeln!(out, "  {cpp}: {}", n.as_deref().unwrap_or("<absent>"));
    let _ = writeln!(out, "  rust:   {}", r.as_deref().unwrap_or("<absent>"));
}

/// Count `; FEATURE: <name>` tags by name.
fn feature_counts(lines: &[&str]) -> BTreeMap<String, usize> {
    let mut counts: BTreeMap<String, usize> = BTreeMap::new();
    for l in lines {
        let t = l.trim_start();
        if let Some(rest) = t.strip_prefix("; FEATURE:") {
            *counts.entry(rest.trim().to_string()).or_insert(0) += 1;
        }
    }
    counts
}

/// Lowercase hex encoding of a byte slice.
fn hex(bytes: &[u8]) -> String {
    let mut s = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        s.push_str(&format!("{b:02x}"));
    }
    s
}
