//! libqhull_r.h / libqhull_r.c (qhull 2020.2): the qhull context `qhT`, with the fields the ported functions read
//! (it grows with the port), and `qh_joggle_restart`. qhull's `longjmp(qh->restartexit, ...)` is the error value
//! [`QhRestart`], which the caller returns to the point that restarts qhull.
use crate::mem_r::QhMemT;

/// `realT`: double (user_r.h, REALfloat 0).
pub type RealT = f64;
/// `REALmax`: `DBL_MAX`.
pub const REAL_MAX: RealT = f64::MAX;

/// `longjmp(qh->restartexit, qh_ERRprec)`: qhull restarts (with joggled input).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QhRestart;

/// `qhT` (libqhull_r.h), the fields read so far.
#[derive(Clone, Debug)]
#[allow(non_snake_case)]
pub struct QhT {
    /// `IStracing`: 'Tn' trace execution, 0=none
    pub IStracing: i32,
    /// `MERGEexact`: true 'Qx' if exact merges
    pub MERGEexact: bool,
    /// `PREmerge`: true if merging during buildhull
    pub PREmerge: bool,
    /// `NEARzero`: hull_dim array for near zero in gausselim
    pub NEARzero: Vec<RealT>,
    /// `ALLOWrestart`: true if qh_joggle_restart can use qh.restartexit
    pub ALLOWrestart: bool,
    /// `JOGGLEmax`: set 'QJn' if randomly joggle input
    pub JOGGLEmax: RealT,
    /// `MINdenom_1`: min. abs. value for 1/x
    pub MINdenom_1: RealT,
    /// `MINdenom`: use divzero if denominator < MINdenom
    pub MINdenom: RealT,
    /// `qhmem`
    pub qhmem: QhMemT,
}

impl QhT {
    /// `qh_zero(qh, errfile)` (global_r.c 2263-2267): every field 0, FALSE, NULL; `NOerrexit` True; `qh_meminit`.
    pub fn qh_zero() -> Self {
        QhT {
            IStracing: 0,
            MERGEexact: false,
            PREmerge: false,
            NEARzero: Vec::new(),
            ALLOWrestart: false,
            JOGGLEmax: 0.0,
            MINdenom_1: 0.0,
            MINdenom: 0.0,
            qhmem: crate::mem_r::qh_meminit(),
        }
    }
}

/// `qh_joggle_restart(qh, reason)` (libqhull_r.c 898-907): if joggle ('QJn') is set and qhull may restart,
/// restart it.
pub fn qh_joggle_restart(qh: &QhT, _reason: &str) -> Result<(), QhRestart> {
    if qh.JOGGLEmax < REAL_MAX / 2.0 && qh.ALLOWrestart && !qh.PREmerge && !qh.MERGEexact {
        // trace0((qh, qh->ferr, 26, "qh_joggle_restart: qhull restart because of %s\n", reason));
        return Err(QhRestart);
    }
    Ok(())
}
