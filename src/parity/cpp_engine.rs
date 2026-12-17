use std::{
    ffi::{OsStr, OsString},
    fs,
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

use crate::engine_choice::EngineChoice;

/// Runs the C++ program built from `engine`.
pub fn run_cpp_slice(
    engine: &EngineChoice,
    cpp_binary: &Path,
    input: &Path,
    config: Option<&Path>,
    output: &Path,
    verbose: bool,
    dry_run: bool,
) -> Result<u8, String> {
    let cpp_binary = cpp_binary.canonicalize().map_err(|e| {
        let variable = if engine.name == "bambu" { " or BAMBUSTUDIO_SLICER" } else { "" };
        format!(
            "{} (the {} engine) was not found at {}: {e}\n\
             Build it as docs/building.md says (cmake -S . -B build-{name} -DENGINE={name}), take it \
             from a release package, or name it with --cpp-binary{variable}.",
            engine.cpp_program, engine.app, cpp_binary.display(), name = engine.name,
        )
    })?;

    if let Some(parent) = output.parent() {
        fs::create_dir_all(parent).map_err(|e| format!("create {}: {e}", parent.display()))?;
    }

    let mut cmd = Command::new(&cpp_binary);
    if let Some(config) = config {
        cmd.arg("--config").arg(config);
    }
    cmd.arg("--output").arg(output);
    if verbose {
        cmd.arg("--verbose");
    }
    cmd.arg(input);

    if dry_run {
        println!("{}", render_command(&cmd));
        return Ok(0);
    }

    let status = cmd
        .stdin(Stdio::null())
        .status()
        .map_err(|e| format!("run the C++ program: {e}"))?;

    Ok(status.code().unwrap_or(1) as u8)
}

/// Where the C++ program of `engine` is looked for: beside this program under its packaged name,
/// then in the build trees of docs/building.md (`build-<engine>`, and CI's `build`).
pub fn default_cpp_binary(engine: &EngineChoice) -> PathBuf {
    let exe = |name: &str| if cfg!(windows) { format!("{name}.exe") } else { name.to_owned() };
    if let Some(dir) = std::env::current_exe().ok().as_deref().and_then(Path::parent) {
        let sibling = dir.join(exe(engine.cpp_program));
        if sibling.is_file() {
            return sibling;
        }
    }
    // Packaging renames the OrcaSlicer program; its build tree calls it slicer_cli.
    let built = exe(if engine.name == "orca" { "slicer_cli" } else { engine.cpp_program });
    let documented = PathBuf::from(format!("build-{}", engine.name)).join(&built);
    if documented.is_file() {
        return documented;
    }
    PathBuf::from("build").join(built)
}

fn render_command(command: &Command) -> String {
    let mut parts = Vec::new();
    parts.push(shell_quote(command.get_program()));
    parts.extend(command.get_args().map(shell_quote));
    parts.join(" ")
}

fn shell_quote(arg: &OsStr) -> String {
    let s = arg.to_string_lossy();
    if s.chars()
        .all(|c| c.is_ascii_alphanumeric() || matches!(c, '/' | '.' | '_' | '-' | ':'))
    {
        s.into_owned()
    } else {
        let mut quoted = OsString::from("'");
        quoted.push(s.replace('\'', "'\\''"));
        quoted.push("'");
        quoted.to_string_lossy().into_owned()
    }
}
