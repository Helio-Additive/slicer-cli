//! src/cli_failure_reason.cpp, and how the slice mode words the plate that failed (src/cli_result_json.cpp
//! `set_outcome_failure`).

use super::plate_checks::PlateRefusal;
use super::{cli_error_sentence, ConfigRefusal, ExportSlicingError, GcodePathConflictRefusal, PostSliceRefusal, ProjectRefusal, ValidationRefusal};
use crate::utils::CLI_SLICING_ERROR;

/// What a run that failed gives the command line.
pub type SliceError = anyhow::Error;

/// `engine_reason_remedy`: what changes a failure the engine has only its own words for.
fn engine_reason_remedy(text: &str) -> Option<&'static str> {
    let text = text.to_lowercase();
    let has = |words: &[&str]| words.iter().any(|word| text.contains(word));
    // An object whose first layer prints nothing, or that floats.
    if has(&["empty initial layer", "empty first layer", "without supports", "floating regions", "enable support generation"]) {
        return Some("Turn supports on (enable_support = 1, --enable-support=1), or cut the object's bottom flat.");
    }
    // Layers with nothing to print between two heights.
    if has(&["empty layer between"]) {
        return Some("Turn supports on (enable_support = 1, --enable-support=1) for a part that starts in the air, or thicken the parts too thin to print at those heights.");
    }
    // Nothing left to print after slicing.
    if has(&["no object can be printed", "no layers were detected"]) {
        return Some("Check the model's size: scale it (--scale), or read it as inches (--convert-unit).");
    }
    // A tower too big for its bed has its own advice: no other place helps it.
    (has(&["prime tower is"]) && !has(&["make the tower smaller"])).then_some("Move the prime tower with --wipe-tower-x and --wipe-tower-y, or turn it off with --enable-prime-tower=0.")
}

/// `add_engine_reason` for the plate's first reason.
pub(super) fn engine_reason(what: &str) -> String {
    let mut text = what.trim().to_owned();
    if let Some(remedy) = engine_reason_remedy(&text) {
        text += if text.ends_with('.') { " " } else { ". " };
        text += remedy;
    }
    text
}

/// The reasons the load of the run's inputs left in the outcome (`add_failure_reason`).
static LOAD_REASONS: std::sync::Mutex<String> = std::sync::Mutex::new(String::new());

/// `add_failure_reason` before a plate is reached: what may make the plates of the run fail.
pub fn add_failure_reason(sentence: String) {
    let mut reasons = LOAD_REASONS.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    if !reasons.is_empty() && !sentence.is_empty() {
        reasons.push(' ');
    }
    reasons.push_str(&sentence);
}

pub(super) fn load_reasons() -> String {
    LOAD_REASONS.lock().unwrap_or_else(|poisoned| poisoned.into_inner()).clone()
}

/// The outcome of a plate that failed: the code, `error_string` and `error_reason` of result.json.
pub struct FailureOutcome {
    pub code: i32,
    pub error_string: String,
    pub error_reason: String,
    /// The step that refused the plate has said the outcome's string on stderr already.
    pub said: bool,
}

impl FailureOutcome {
    /// `set_outcome_failure(outcome, code, detail)`
    pub(super) fn new(code: i32, detail: &str) -> Self {
        let mut error_string = cli_error_sentence(code).to_owned();
        if !detail.is_empty() {
            error_string += &format!(" {detail}");
        }
        if let Some(remedy) = engine_reason_remedy(detail).filter(|remedy| !error_string.contains(remedy)) {
            error_string += &format!(" {remedy}");
        }
        Self { code, error_string, error_reason: String::new(), said: false }
    }

    /// An exception of the engine that set no code (src/cli_slice_run.cpp:276-286).
    fn exception(what: &str) -> Self {
        let mut error_reason = engine_reason(what);
        let earlier = load_reasons();
        if !earlier.is_empty() {
            error_reason = format!("{error_reason} {earlier}");
        }
        Self { error_reason: error_reason.clone(), ..Self::new(CLI_SLICING_ERROR, &error_reason) }
    }
}

/// The outcome of a plate the slice mode stopped at; `None` for an error without one of its own.
pub fn failure_outcome(error: &anyhow::Error) -> Option<FailureOutcome> {
    error.chain().find_map(|error| {
        if let Some(refusal) = error.downcast_ref::<ProjectRefusal>() {
            return Some(FailureOutcome { said: true, ..FailureOutcome::new(refusal.code, &refusal.why) });
        }
        if let Some(refusal) = error.downcast_ref::<super::run_steps::RunStepRefusal>() {
            return Some(FailureOutcome { said: true, ..FailureOutcome::new(refusal.code, refusal.outcome_message()) });
        }
        if let Some(refusal) = error.downcast_ref::<super::ModelLoadRefusal>() {
            return Some(FailureOutcome { said: true, ..FailureOutcome::new(refusal.code, refusal.detail.as_deref().unwrap_or_default()) });
        }
        if let Some(refusal) = error.downcast_ref::<super::ArrangeRefusal>() {
            return Some(FailureOutcome { said: true, ..FailureOutcome::new(refusal.code(), &refusal.detail) });
        }
        if let Some(refusal) = error.downcast_ref::<ConfigRefusal>() {
            return Some(FailureOutcome::new(refusal.return_code(), &refusal.sentence));
        }
        if let Some(refusal) = error.downcast_ref::<ValidationRefusal>() {
            return Some(FailureOutcome::new(refusal.return_code(), &refusal.sentence));
        }
        if let Some(refusal) = error.downcast_ref::<PlateRefusal>() {
            return Some(FailureOutcome::new(refusal.code, &refusal.sentence));
        }
        if let Some(refusal) = error.downcast_ref::<PostSliceRefusal>() {
            let error_reason = if refusal.code == CLI_SLICING_ERROR { refusal.detail.clone() } else { String::new() };
            let outcome = FailureOutcome { error_reason, ..FailureOutcome::new(refusal.code, &refusal.detail) };
            // src/cli_plate_arrange.cpp `fail_if_objects_outside_bed`: the sentence without the one of the code.
            return Some(if refusal.without_the_code { FailureOutcome { error_string: refusal.detail.clone(), ..outcome } } else { outcome });
        }
        if let Some(refusal) = error.downcast_ref::<GcodePathConflictRefusal>() {
            return Some(FailureOutcome::new(crate::utils::CLI_GCODE_PATH_CONFLICTS, &refusal.detail()));
        }
        if let Some(refusal) = error.downcast_ref::<ExportSlicingError>() {
            return Some(FailureOutcome::exception(&refusal.message));
        }
        if let Some(crate::Error::ProcessRuntime(refusal)) = error.downcast_ref::<crate::Error>() {
            return Some(FailureOutcome::exception(&refusal.message));
        }
        if let Some(crate::Error::Process(refusal)) = error.downcast_ref::<crate::Error>() {
            return Some(FailureOutcome::exception(&refusal.message));
        }
        None
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_exception_of_the_engine_names_what_changes_it() {
        let error = anyhow::Error::new(ExportSlicingError { kind: "N6Slic3r12SlicingErrorE", message: "No object can be printed. Maybe too small".to_owned() }).context("Failed to export G-code");
        let outcome = failure_outcome(&error).expect("an outcome");
        assert_eq!(outcome.code, CLI_SLICING_ERROR);
        assert_eq!(
            outcome.error_reason,
            "No object can be printed. Maybe too small. Check the model's size: scale it (--scale), or read it as inches (--convert-unit)."
        );
        // The remedy is said once.
        assert_eq!(outcome.error_string, format!("Failed slicing the model. {}", outcome.error_reason));
    }
}
