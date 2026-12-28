//! The staging folders of runs that are gone (cli_run_cleanup.cpp, cli_staging_folders.cpp).
//!
//! A run of the C++ programs marks its folders with its process id, `<folder>.owner`. This program's folders have the names of
//! theirs and no marker: a sweep of theirs does not know `slicer_cli-rust` as a program of the package and would take a marked
//! folder from a run that is alive, while it leaves one without a marker alone for an hour, as this sweep does.

use libslic3r::utils::get_process_name;
use std::path::{Path, PathBuf};
use std::time::Duration;

/// Lines 27-39 `is_staging_folder_name`.
fn is_staging_folder_name(name: &str) -> bool {
    const PREFIXES: [&str; 9] = [
        "slicer_cli_load-", "slicer_cli_preset-", "slicer_cli_export-", "slicer_cli_percent-", "slicer_cli_named-", "slicer_cli_plate-",
        "slicer_cli_list-", "slicer_cli_project-", "slicer_cli_presets-",
    ];
    PREFIXES.iter().any(|prefix| name.starts_with(prefix))
}

/// Lines 41-62 `is_engine_binary_name`, with this program among them.
fn is_engine_binary_name(name: &str) -> bool {
    let name = name.trim_start_matches(['/', '\\']).to_ascii_lowercase();
    let name = name.strip_suffix(".exe").unwrap_or(&name);
    matches!(name, "slicer_cli" | "slicer_cli-orcaslicer" | "slicer_cli-snapmaker" | "slicer_cli-rust")
}

/// Lines 64-100 `staging_owner_alive`: whether the process is a running one of this package.
fn staging_owner_alive(pid: i32) -> bool {
    // A process that is gone has no name, as one this process may not ask about.
    let name = if pid > 0 { get_process_name(pid) } else { String::new() };
    !name.is_empty() && (name == get_process_name(0) || is_engine_binary_name(&name))
}

/// Lines 102-111: how old a folder without a marker must be: one that recent may be a live run's.
const LOCKLESS_FOLDER_MIN_AGE: Duration = Duration::from_secs(3600);

fn beside(folder: &Path, suffix: &str) -> PathBuf {
    let mut name = folder.as_os_str().to_owned();
    name.push(suffix);
    name.into()
}

/// cli_preset_staging.cpp 52-63 `remove_staging_folder`: the markers before the folder.
fn remove_staging_folder(folder: &Path) {
    let _ = std::fs::remove_file(beside(folder, ".owner"));
    let _ = std::fs::remove_file(beside(folder, ".owner.tmp"));
    let _ = std::fs::remove_dir_all(folder);
}

/// Lines 113-165 `sweep_stale_staging_folders`: removes the folders of runs that are gone from the temporary folder.
pub fn sweep_stale_staging_folders() {
    sweep(&std::env::temp_dir(), &staging_owner_alive);
}

fn sweep(temporary: &Path, alive: &dyn Fn(i32) -> bool) {
    let Ok(entries) = std::fs::read_dir(temporary) else { return };
    for entry in entries.flatten() {
        let folder = entry.path();
        // The markers of other runs' folders stand beside them.
        if !is_staging_folder_name(&entry.file_name().to_string_lossy()) || !folder.is_dir() {
            continue;
        }
        let stale = match std::fs::read_to_string(beside(&folder, ".owner")) {
            // A damaged marker is no owner's.
            Ok(pid) => !alive(pid.trim().parse().unwrap_or(0)),
            Err(_) => folder.metadata().and_then(|data| data.modified()).is_ok_and(|when| when.elapsed().is_ok_and(|age| age >= LOCKLESS_FOLDER_MIN_AGE)),
        };
        if stale {
            remove_staging_folder(&folder);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn folders_of_runs_that_are_gone_are_removed() {
        let temporary = tempfile::tempdir().unwrap();
        let at = |name: &str| temporary.path().join(name);
        for name in ["slicer_cli_load-dead", "slicer_cli_load-live", "slicer_cli_load-damaged", "slicer_cli_export-young", "slicer_cli_plate-old", "other-dead"] {
            std::fs::create_dir(at(name)).unwrap();
            std::fs::write(at(name).join("file"), "x").unwrap();
        }
        for (name, pid) in [("slicer_cli_load-dead", "11"), ("slicer_cli_load-live", "12"), ("slicer_cli_load-damaged", "?"), ("other-dead", "11")] {
            std::fs::write(at(&format!("{name}.owner")), pid).unwrap();
        }
        let old = std::time::SystemTime::now() - Duration::from_secs(4000);
        std::fs::File::open(at("slicer_cli_plate-old")).unwrap().set_modified(old).unwrap();
        sweep(temporary.path(), &|pid| pid == 12);
        let mut left: Vec<String> = std::fs::read_dir(temporary.path()).unwrap().map(|entry| entry.unwrap().file_name().to_string_lossy().into_owned()).collect();
        left.sort();
        assert_eq!(left, ["other-dead", "other-dead.owner", "slicer_cli_export-young", "slicer_cli_load-live", "slicer_cli_load-live.owner"]);
    }

    #[test]
    fn this_process_owns_its_folders() {
        assert!(staging_owner_alive(std::process::id() as i32));
        assert!(!staging_owner_alive(0));
        assert!(is_engine_binary_name("/slicer_cli-rust") && is_engine_binary_name("\\SLICER_CLI.EXE") && !is_engine_binary_name("/slicer_cli-x"));
    }
}
