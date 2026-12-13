//! libqhullcpp Qhull.h / Qhull.cpp (qhull 2020.2): `orgQhull::Qhull`, the C++ interface libslic3r calls
//! (TriangleMesh.cpp 1744-1758: `runQhull("", 3, n, coordinates, "Qt")`, then `facetList()`).
use crate::libqhull_r::{QhRestart, QhT, RealT, QH_ERRNONE, QH_ERRQHULL};
use crate::qhull_facet::QhullFacet;

/// `s_unsupported_options` (Qhull.cpp 34): the options qh_checkflags refuses for the C++ interface.
pub const S_UNSUPPORTED_OPTIONS: &str = " Fd TI ";

/// `orgQhull::QhullError` (QhullError.h): what `Qhull::runQhull` throws when qhull exits with an error
/// (`maybeThrowQhullMessage`, QhullQh.cpp 167-189); the message text is not kept.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QhullError {
    /// `errorCode()`: the qh_errexit code (qh_ERRinput .. qh_ERRdebug), or 10027 for a second runQhull.
    pub error_code: i32,
}

/// `orgQhull::Qhull` (Qhull.h): owns the qhull context (`QhullQh`, a qhT) and, here, the input coordinates qhull
/// reads through qh.first_point (the caller's array in C, which libslic3r keeps alive while it reads the facets).
#[derive(Clone, Debug)]
pub struct Qhull {
    qh_qh: QhT,
    points: Vec<RealT>,
    origin_point: Vec<RealT>,
    run_called: bool,
}

impl Default for Qhull {
    fn default() -> Self {
        Self::new()
    }
}

impl Qhull {
    /// `Qhull::Qhull()` (Qhull.cpp 40-47) with `allocateQhullQh()` and `QhullQh::QhullQh()` (QhullQh.cpp 43-56):
    /// qh_meminit, qh_initstatistics (qhull-min keeps no statistics), qh_initqhull_start2, ISqhullQh.
    pub fn new() -> Self {
        let mut qh = QhT::qh_zero(); // qh_meminit(this, NULL)
        crate::global_r::qh_initqhull_start2(&mut qh);
        qh.ISqhullQh = true;
        Qhull { qh_qh: qh, points: Vec::new(), origin_point: Vec::new(), run_called: false }
    }

    /// `disableOutputStream()` (Qhull.h): qhull's messages are not printed by qhull-min anyway.
    pub fn disable_output_stream(&mut self) {}

    /// The qhull context (`qh()`), read by the facet and vertex accessors.
    pub fn qh(&self) -> &QhT {
        &self.qh_qh
    }

    /// The coordinates qhull read (`qh.first_point`), `point_dimension` per point.
    pub fn points(&self) -> &[RealT] {
        &self.points
    }

    /// `Qhull::runQhull(inputComment, pointDimension, pointCount, pointCoordinates, qhullCommand)`
    /// (Qhull.cpp 288-342), "derived from qh_new_qhull": "qhull " + command through qh_checkflags and qh_initflags,
    /// qh_init_B on the coordinates, qh_qhull, qh_check_output, qh_prepare_output ('Tv' adds qh_check_points, not
    /// ported: a panic). An error exit of qhull (the longjmp to the QH_TRY_ of this function) is the QhullError it
    /// throws. NOT PORTED (a panic): halfspace intersection ('H', with `initializeFeasiblePoint` and
    /// qh_sethalfspace_all).
    pub fn run_qhull(
        &mut self,
        input_comment: &str,
        point_dimension: i32,
        point_count: i32,
        point_coordinates: &[RealT],
        qhull_command: &str,
    ) -> Result<(), QhullError> {
        if self.run_called {
            return Err(QhullError { error_code: 10027 }); // "Qhull error: runQhull called twice.  Only one call allowed."
        }
        self.run_called = true;
        let command = format!("qhull {qhull_command}");
        // QH_TRY_(qh_qh): qh->NOerrexit is true after qh_initqhull_start2
        let status = if self.qh_qh.NOerrexit {
            self.qh_qh.NOerrexit = false;
            match self.run_body(input_comment, point_dimension, point_count, point_coordinates, &command) {
                Ok(()) => QH_ERRNONE,
                Err(QhRestart) => {
                    let code = self.qh_qh.last_errcode;
                    if code == QH_ERRNONE { QH_ERRQHULL } else { code }
                }
            }
        } else {
            -1 // QH_TRY_ERROR
        };
        self.qh_qh.NOerrexit = true;
        for _ in 0..self.qh_qh.hull_dim {
            self.origin_point.push(0.0); // origin_point << 0.0
        }
        // maybeThrowQhullMessage(QH_TRY_status)
        if status != QH_ERRNONE {
            return Err(QhullError { error_code: status });
        }
        Ok(())
    }

    fn run_body(&mut self, input_comment: &str, point_dimension: i32, point_count: i32, point_coordinates: &[RealT], command: &str) -> Result<(), QhRestart> {
        let qh = &mut self.qh_qh;
        crate::global_r::qh_checkflags(qh, command, S_UNSUPPORTED_OPTIONS)?;
        crate::global_r::qh_initflags(qh, command)?;
        let mut rbox = input_comment.to_string();
        rbox.truncate(255); // strncat(qh_qh->rbox_command, inputComment2, sizeof(qh_qh->rbox_command)-1)
        qh.rbox_command = rbox;
        if qh.DELAUNAY {
            qh.PROJECTdelaunay = true; // qh_init_B() calls qh_projectinput()
        }
        if qh.HALFspace {
            panic!("qhull-min: Qhull::runQhull's halfspace intersection ('H') is not ported");
        }
        let n = (point_count.max(0) as usize) * point_dimension.max(0) as usize;
        self.points = point_coordinates[..n.min(point_coordinates.len())].to_vec();
        crate::global_r::qh_init_b(qh, point_count, point_dimension, false)?;
        crate::libqhull_r::qh_qhull(qh, &mut self.points)?;
        crate::poly2_r::qh_check_output(qh, &self.points)?;
        crate::io_r::qh_prepare_output(qh, &self.points)?;
        if qh.VERIFYoutput && !qh.FORCEoutput && qh.STOPadd == 0 && qh.STOPcone == 0 && qh.STOPpoint == 0 {
            panic!("qhull-min: qh_check_points ('Tv') is not ported");
        }
        Ok(())
    }

    /// `facetList()` (Qhull.cpp 191-195): the facets from qh.facet_list to qh.facet_tail, in list order.
    pub fn facet_list(&self) -> Vec<QhullFacet<'_>> {
        let qh = &self.qh_qh;
        let mut out = Vec::new();
        let mut f = qh.facet_list;
        while f != 0 && f != qh.facet_tail {
            out.push(QhullFacet::new(self, f));
            f = qh.facets[f].next;
        }
        out
    }
}
