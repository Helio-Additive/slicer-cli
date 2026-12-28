//! Which of the three engines this run slices as: `--engine bambu|orca|snapmaker`.
//!
//! The C++ builds one program per engine (`-DENGINE=`, CMakeLists.txt). This program carries all
//! three: the shared `libslic3r`, and `libslic3r-bambu`, `-orca` and `-snapmaker` with what each
//! does its own way. The crates cannot be named from inside `libslic3r` (they are built on it), so
//! the table is here, and the one chosen is handed to `libslic3r::engine::install` before anything
//! else runs: the option table itself is the engine's.
use crate::engine_cli::{CLI_INVALID_PARAMS, PROGRAM};
use libslic3r::engine::Engine;

/// One engine of the table.
pub struct EngineChoice {
    /// The value of `--engine`, the same word CMake's `ENGINE` takes.
    pub name: &'static str,
    /// The crate's answers to what the shared code asks.
    pub engine: &'static dyn Engine,
    /// The app, as the C++ front end names it in sentences (`kThisApp`, cli_command_line.cpp 37-46).
    pub app: &'static str,
    /// The C++ program built from the same source pin.
    pub cpp_program: &'static str,
    /// The source pin of the port, as `ENGINE_COMMIT` of the C++ build (CMakeLists.txt 1228).
    pub revision: &'static str,
    /// Whether the port follows this engine's slicing yet. A run with one that does not is refused.
    pub slices: bool,
}

/// The engines in this program. The first is the default.
pub static ENGINES: [EngineChoice; 3] = [
    EngineChoice {
        name: "bambu",
        engine: &libslic3r_bambu::ENGINE,
        app: "BambuStudio",
        cpp_program: "slicer_cli",
        revision: "7aff212",
        slices: true,
    },
    EngineChoice {
        name: "orca",
        engine: &libslic3r_orca::ENGINE,
        app: "OrcaSlicer",
        cpp_program: "slicer_cli-orcaslicer",
        revision: "74449c7",
        slices: false,
    },
    EngineChoice {
        name: "snapmaker",
        engine: &libslic3r_snapmaker::ENGINE,
        app: "Snapmaker Orca",
        cpp_program: "slicer_cli-snapmaker",
        revision: "4e2cec3",
        slices: false,
    },
];

impl EngineChoice {
    /// `ENGINE_BAMBU` of the C++ front end.
    pub fn is_bambu(&self) -> bool {
        self.name == "bambu"
    }

    /// `ENGINE_ORCA` without `ENGINE_SNAPMAKER`: OrcaSlicer itself.
    pub fn is_orca(&self) -> bool {
        self.name == "orca"
    }

    /// `ENGINE_SNAPMAKER`.
    pub fn is_snapmaker(&self) -> bool {
        self.name == "snapmaker"
    }

    /// The engine of that name.
    pub fn named(name: &str) -> Result<&'static Self, String> {
        ENGINES.iter().find(|e| e.name == name).ok_or_else(|| {
            let names = ENGINES.iter().map(|e| e.name).collect::<Vec<_>>().join(", ");
            format!("'{name}' is not an engine of {PROGRAM}; use one of: {names}")
        })
    }

    /// Makes this process slice as this engine.
    pub fn install(&self) -> Result<(), String> {
        libslic3r::engine::install(self.engine).map_err(|refused| refused.to_string())
    }

    /// Why this engine does not run yet, when the port does not follow its slicing. Its G-code would be
    /// Bambu Studio's under another program's name, or none. `UNFINISHED_ENGINE=1` lets it run, for work
    /// on the port; `slicer-parity` always does.
    pub fn unfinished(&self) -> Result<(), (String, i32)> {
        if self.slices || libslic3r::opt_in_gate("UNFINISHED_ENGINE") {
            return Ok(());
        }
        Err((
            format!("Error: --engine {}: {PROGRAM} does not slice as {} yet; use {}", self.name, self.app, self.cpp_program),
            CLI_INVALID_PARAMS,
        ))
    }
}

/// The engine this process runs: the installed one, or the default before one is chosen.
pub fn current() -> &'static EngineChoice {
    libslic3r::engine::installed()
        .and_then(|engine| ENGINES.iter().find(|e| e.engine.slic3r_app_key() == engine.slic3r_app_key() && e.engine.slic3r_version() == engine.slic3r_version()))
        .unwrap_or(&ENGINES[0])
}

/// The value of `--engine` on the command line, the default when it is not given. Read before the
/// command line is parsed, which needs the engine's option table; the parser takes the flag again and
/// passes over it. The last one given counts, as for every other flag. A word is another flag's value
/// after one that has a value in every engine; the print settings are not known here, so
/// `--SETTING --engine NAME` names an engine.
pub fn chosen(args: &[String]) -> Result<&'static EngineChoice, (String, i32)> {
    use crate::cli_command_line::{split_option, takes_value_in_every_engine};
    let mut engine = &ENGINES[0];
    if let Some(of_run_file) = crate::run_config::engine_of_run_file(args).map_err(|refusal| (format!("Error: {}", refusal.message), 1))? {
        engine = of_run_file;
    }
    if !args.iter().any(|word| split_option(word).is_some_and(|(flag, _)| flag == "engine")) {
        return Ok(engine);
    }
    let mut words = args.iter().map(String::as_str);
    while let Some(word) = words.next() {
        if word == "--" {
            break;
        }
        let Some((flag, inline)) = split_option(word) else { continue };
        if flag == "engine" {
            let value = inline.or_else(|| words.next()).ok_or_else(|| ("Error: --engine needs a value".to_owned(), 1))?;
            engine = EngineChoice::named(value).map_err(|sentence| (format!("Error: --engine: {sentence}"), CLI_INVALID_PARAMS))?;
        } else if inline.is_none() && takes_value_in_every_engine(flag) {
            words.next();
        }
    }
    Ok(engine)
}

/// For unit tests of what `run` does after it has installed the engine: the default one.
#[cfg(test)]
pub fn install_default() {
    ENGINES[0].install().unwrap();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn name(words: &[&str]) -> Result<&'static str, (String, i32)> {
        chosen(&words.iter().map(|w| (*w).to_owned()).collect::<Vec<_>>()).map(|e| e.name)
    }

    #[test]
    fn the_flag_names_one_of_the_three() {
        assert_eq!(name(&["m.stl"]), Ok("bambu"));
        assert_eq!(name(&["--engine", "orca", "m.stl"]), Ok("orca"));
        assert_eq!(name(&["m.stl", "--engine=snapmaker"]), Ok("snapmaker"));
        assert_eq!(name(&["-engine", "orca", "--engine", "bambu"]), Ok("bambu"));
        let (sentence, code) = name(&["--engine", "prusa"]).unwrap_err();
        assert_eq!(sentence, "Error: --engine: 'prusa' is not an engine of slicer_cli-rust; use one of: bambu, orca, snapmaker");
        assert_eq!(code, CLI_INVALID_PARAMS);
        assert_eq!(name(&["--engine"]).unwrap_err().0, "Error: --engine needs a value");
    }

    #[test]
    fn a_value_or_a_model_is_not_read_as_the_flag() {
        assert_eq!(name(&["-o", "--engine", "orca"]), Ok("bambu"));
        assert_eq!(name(&["--", "--engine", "orca"]), Ok("bambu"));
    }

    #[test]
    fn an_engine_that_is_not_ported_is_refused_with_its_program() {
        assert_eq!(ENGINES[0].unfinished(), Ok(()));
        let (sentence, code) = ENGINES[2].unfinished().unwrap_err();
        assert_eq!(sentence, "Error: --engine snapmaker: slicer_cli-rust does not slice as Snapmaker Orca yet; use slicer_cli-snapmaker");
        assert_eq!(code, CLI_INVALID_PARAMS);
    }

    #[test]
    fn every_engine_answers_as_itself() {
        // version.inc of each pin: SLIC3R_APP_KEY.
        let keys: Vec<_> = ENGINES.iter().map(|e| (e.name, e.engine.slic3r_app_key())).collect();
        assert_eq!(keys, [("bambu", "BambuStudio"), ("orca", "OrcaSlicer"), ("snapmaker", libslic3r_snapmaker::libslic3r_version::SLIC3R_APP_KEY)]);
    }
}
