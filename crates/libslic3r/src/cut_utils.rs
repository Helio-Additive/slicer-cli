//! Placeholder module for cut_utils.rs
//!
//! C++ Reference:
//! - CutUtils.hpp
//! - CutUtils.cpp
//!
//! **STATUS:** partial: CutProgressRange, Groove, Cut's progress members and Part (R1044); the rest are placeholders
//!
//! This file was auto-generated to maintain structural parity with libslic3r.
//! Each type and function needs to be ported from the C++ source.

use crate::Result;

/// CutUtils.hpp 16 `using CutProgressCallback = std::function<void(int percent, const char *message)>;`
pub type CutProgressCallback = std::rc::Rc<dyn Fn(i32, Option<&str>)>;
/// CutUtils.hpp 21 `using CutCancelCallback = std::function<bool()>;`
pub type CutCancelCallback = std::rc::Rc<dyn Fn() -> bool>;

/// CutUtils.hpp 27-61 `class CutProgressRange`: a progress callback and a cancel callback with the percent range
/// `[m_from, m_to]` of the whole that this part of the cut covers (R1044).
#[derive(Clone)]
pub struct CutProgressRange {
    m_progress: Option<CutProgressCallback>,
    m_cancel: Option<CutCancelCallback>,
    m_from: f64,
    m_to: f64,
}

impl Default for CutProgressRange {
    fn default() -> Self {
        CutProgressRange::new()
    }
}

impl std::fmt::Debug for CutProgressRange {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "CutProgressRange({}..{})", self.m_from, self.m_to)
    }
}

impl CutProgressRange {
    /// CutUtils.hpp 30 `CutProgressRange() = default;` (`m_from { 0. }`, `m_to { 100. }`)
    pub fn new() -> Self {
        CutProgressRange { m_progress: None, m_cancel: None, m_from: 0., m_to: 100. }
    }

    /// CutUtils.hpp 31-33 `CutProgressRange(CutProgressCallback progress, CutCancelCallback cancel)`
    pub fn with_callbacks(progress: Option<CutProgressCallback>, cancel: Option<CutCancelCallback>) -> Self {
        CutProgressRange { m_progress: progress, m_cancel: cancel, m_from: 0., m_to: 100. }
    }

    /// CutUtils.hpp 35-41 `CutProgressRange sub(double from, double to) const`: the part `[from, to]` (local
    /// percents) of this range.
    pub fn sub(&self, from: f64, to: f64) -> CutProgressRange {
        let mut out = self.clone();
        out.m_from = self.map(from);
        out.m_to = self.map(to);
        out
    }

    /// CutUtils.hpp 43-47 `void report(double local_percent, const char *message = nullptr) const`: the callback
    /// with `int(map(local_percent))`.
    pub fn report(&self, local_percent: f64, message: Option<&str>) {
        if let Some(progress) = &self.m_progress {
            progress(self.map(local_percent) as i32, message);
        }
    }

    /// CutUtils.hpp 49 `bool canceled() const { return m_cancel && m_cancel(); }`
    pub fn canceled(&self) -> bool {
        match &self.m_cancel {
            Some(cancel) => cancel(),
            None => false,
        }
    }

    /// CutUtils.hpp 52-55 `double map(double local_percent) const`: `m_from + min(max(local_percent, 0.), 100.) *
    /// (m_to - m_from) / 100.` (std::max / std::min: `(a < b) ? b : a`, `(b < a) ? b : a`).
    pub fn map(&self, local_percent: f64) -> f64 {
        let lo = if local_percent < 0. { 0. } else { local_percent };
        let clamped = if 100. < lo { 100. } else { lo };
        self.m_from + clamped * (self.m_to - self.m_from) / 100.
    }
}

/// CutUtils.hpp 63 `const float CUT_TOLERANCE = 0.1f;`
pub const CUT_TOLERANCE: f32 = 0.1;

/// CutUtils.hpp 64-76 `struct Groove`
#[derive(Debug, Clone)]
pub struct Groove {
    pub depth: f32,
    pub width: f32,
    pub flaps_angle: f32,
    pub angle: f32,
    pub depth_init: f32,
    pub width_init: f32,
    pub flaps_angle_init: f32,
    pub angle_init: f32,
    pub depth_tolerance: f32,
    pub width_tolerance: f32,
}

impl Groove {
    /// The member initializers of CutUtils.hpp 66-75.
    pub fn new() -> Self {
        Groove {
            depth: 0.,
            width: 0.,
            flaps_angle: 0.,
            angle: 0.,
            depth_init: 0.,
            width_init: 0.,
            flaps_angle_init: 0.,
            angle_init: 0.,
            depth_tolerance: CUT_TOLERANCE,
            width_tolerance: CUT_TOLERANCE,
        }
    }
}

/// CutUtils.hpp 78-123 `class Cut`: here only its progress members; the cut itself (perform_with_plane, ...)
/// is model.rs's for now (FIDELITY-NOTE: not moved into this file yet).
#[derive(Debug, Clone)]
pub struct Cut {
    m_progress: CutProgressRange,
    m_canceled: bool,
}

impl Cut {
    pub fn new() -> Self {
        Cut { m_progress: CutProgressRange::new(), m_canceled: false }
    }

    /// CutUtils.hpp 114 `bool was_canceled() const { return m_canceled; }`
    pub fn was_canceled(&self) -> bool {
        self.m_canceled
    }

    /// The progress range set_progress() left (for the cut functions and tests).
    pub fn progress(&self) -> &CutProgressRange {
        &self.m_progress
    }
}

/// The arguments of one `Cut::set_progress` overload.
pub trait CutSetProgress {
    fn set_progress(self, cut: &mut Cut);
}

/// CutUtils.cpp 380-383 `void Cut::set_progress(CutProgressCallback progress, CutCancelCallback cancel)`
impl CutSetProgress for (Option<CutProgressCallback>, Option<CutCancelCallback>) {
    fn set_progress(self, cut: &mut Cut) {
        cut.m_progress = CutProgressRange::with_callbacks(self.0, self.1);
    }
}

/// CutUtils.hpp 113 `void set_progress(CutProgressRange progress) { m_progress = std::move(progress); }`
impl CutSetProgress for (CutProgressRange,) {
    fn set_progress(self, cut: &mut Cut) {
        cut.m_progress = self.0;
    }
}

/// CutUtils.hpp 92-96 `struct Cut::Part`
#[derive(Debug, Clone)]
pub struct Part {
    pub selected: bool,
    pub is_modifier: bool,
}

impl Part {
    pub fn new() -> Self {
        Part { selected: false, is_modifier: false }
    }
}

/// Placeholder function
/// CutUtils.hpp
pub fn finalize() -> Result<()> {
    Ok(())
}

/// Placeholder function
/// CutUtils.hpp
pub fn cut() -> Result<()> {
    Ok(())
}

/// Placeholder function
/// CutUtils.hpp
pub fn post_process() -> Result<()> {
    Ok(())
}
