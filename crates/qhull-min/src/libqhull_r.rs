//! libqhull_r.h / libqhull_r.c (qhull 2020.2): the qhull context `qhT`, with the fields the ported functions read
//! (it grows with the port), and `qh_joggle_restart`. qhull's `longjmp(qh->restartexit, ...)` is the error value
//! [`QhRestart`], which the caller returns to the point that restarts qhull.
use crate::mem_r::QhMemT;

/// `realT`: double (user_r.h, REALfloat 0).
pub type RealT = f64;
/// `REALmax`: `DBL_MAX`.
pub const REAL_MAX: RealT = f64::MAX;
/// `REALmin`: `DBL_MIN`.
pub const REAL_MIN: RealT = f64::MIN_POSITIVE;
/// `REALepsilon`: `DBL_EPSILON`.
pub const REAL_EPSILON: RealT = f64::EPSILON;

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
    /// `hull_dim`: dimension of hull, set by initbuffers
    pub hull_dim: i32,
    /// `max_outside`: max distance of points outside facets
    pub max_outside: RealT,
    /// `MAXabs_coord`: max absolute coordinate
    pub MAXabs_coord: RealT,
    /// `MAXwidth`: max width of points
    pub MAXwidth: RealT,
    /// `MAXsumcoord`: max sum of abs coordinates
    pub MAXsumcoord: RealT,
    /// `min_vertex`: min distance of vertex below facets
    pub min_vertex: RealT,
    /// `WAScoplanar`: True if qh_check_maxout found coplanar points
    pub WAScoplanar: bool,
    /// `ZEROcentrum`: True if 'C-0' or 'C-0 Qx' and not post-merging or 'A-n'
    pub ZEROcentrum: bool,
    /// `ZEROall_ok`: True if qh_checkzero always succeeds
    pub ZEROall_ok: bool,
    /// `MINlastcoord`: min. last coordinate for 'Qbb'
    pub MINlastcoord: RealT,
    /// `MAXlastcoord`: max. last coordinate for 'Qbb'
    pub MAXlastcoord: RealT,
    /// `SCALElast`: true 'Qbb' if scale last coord to max prev coord
    pub SCALElast: bool,
    /// `GOODpointp`: the actual point ('QGn'), as the offset of its first coordinate
    pub GOODpointp: Option<usize>,
    /// `RANDOMdist`: true 'Rn' if randomly change distplane by n
    pub RANDOMdist: bool,
    /// `RANDOMfactor`: maximum random perturbation
    pub RANDOMfactor: RealT,
    /// `ALLpoints`: true 'Qs' if search all points for initial simplex
    pub ALLpoints: bool,
    /// `RANDOMoutside`: true 'Qr' if select a random outside point
    pub RANDOMoutside: bool,
    /// `num_points`: number of input points
    pub num_points: i32,
    /// `first_point`: array of input points (the offset of the first coordinate of the first point)
    pub first_point: usize,
    /// `other_points`: additional points (point handles: coordinate offset + 1)
    pub other_points: Option<crate::qset_r::SetT>,
    /// `last_random`: Last random number from qh_rand (random_r.c)
    pub last_random: i32,
    /// `normal_size`: size in bytes for facet normals and point coords
    pub normal_size: i32,
    /// `RANDOMa`: qh_randomfactor is randr * RANDOMa + RANDOMb
    pub RANDOMa: RealT,
    /// `RANDOMb`
    pub RANDOMb: RealT,
    /// `old_randomdist`: save RANDOMdist flag during io, tracing, or statistics
    pub old_randomdist: bool,
    /// `PRINTstatistics`: true 's' if printing statistics to stderr
    pub PRINTstatistics: bool,
    /// `TRACElevel`: 'TPn' set IStracing for point(s)
    pub TRACElevel: i32,
    /// `TRACEdist`: 'TWn' start tracing when merge distance too big
    pub TRACEdist: RealT,
    /// `DELAUNAY`: true 'd' or 'v' if computing DELAUNAY triangulation
    pub DELAUNAY: bool,
    /// `UPPERdelaunay`: true 'Qu' if computing furthest-site Delaunay
    pub UPPERdelaunay: bool,
    /// `furthest_id`: pointid of furthest point, for tracing
    pub furthest_id: i32,
    /// `interior_point`: center point of the initial simplex
    pub interior_point: Vec<RealT>,
    /// `wnewvertexmax`: `qh.qhstat.stats[Wnewvertexmax].r`: max. distance of a new vertex to a facet (qh_initstatistics: -REALmax)
    pub wnewvertexmax: RealT,
    /// `qhstat.stats[Zsetplane].i`: the number of hyperplanes set (read by qh_maxsimplex's error message choice)
    pub zsetplane: i32,
    /// `SETroundoff`: true 'En' if qh.DISTround is predefined
    pub SETroundoff: bool,
    /// `MINdenom_1_2`: min. abs. val for 1/x that allows normalization
    pub MINdenom_1_2: RealT,
    /// `MINdenom_2`: use divzero if denominator < MINdenom_2
    pub MINdenom_2: RealT,
    /// `ANGLEround`: max round off error for angles
    pub ANGLEround: RealT,
    /// `premerge_cos`: 'A-n' cos_max when pre merging
    pub premerge_cos: RealT,
    /// `postmerge_cos`: 'An'  cos_max when post merging
    pub postmerge_cos: RealT,
    /// `premerge_centrum`: 'C-n' centrum_radius when pre merging.  Default is round-off
    pub premerge_centrum: RealT,
    /// `postmerge_centrum`: 'Cn' centrum_radius when post merging.  Default is round-off
    pub postmerge_centrum: RealT,
    /// `POSTmerge`: true if merging after buildhull ('Cn' or 'An')
    pub POSTmerge: bool,
    /// `MERGING`: true if exact-, pre- or post-merging, with angle and centrum tests
    pub MERGING: bool,
    /// `ONEmerge`: max distance for merging simplicial facets
    pub ONEmerge: RealT,
    /// `NEARinside`: max distance for qh_nearcoplanar()
    pub NEARinside: RealT,
    /// `KEEPcoplanar`: true 'Qc' if keeping nearest facet for coplanar points
    pub KEEPcoplanar: bool,
    /// `KEEPinside`: true 'Qi' if keeping nearest facet for inside points
    pub KEEPinside: bool,
    /// `KEEPnearinside`: true if near-inside points in coplanarset
    pub KEEPnearinside: bool,
    /// `MINvisible`: min. distance for a facet to be visible
    pub MINvisible: RealT,
    /// `MAXcoplanar`: max distance below a facet to be coplanar
    pub MAXcoplanar: RealT,
    /// `WIDEfacet`: size of wide facet for skipping ridge in area computation and locking centrum
    pub WIDEfacet: RealT,
    /// `BESToutside`: true 'Qf' if partition points into best outsideset
    pub BESToutside: bool,
    /// `max_vertex`: maximum distance (>0) from vertex to a facet, before roundoff, updated by qh_mergefacet
    pub max_vertex: RealT,
    /// `MAXoutside`: max target for qh.max_outside/f.maxoutside, base for qh_RATIO...
    pub MAXoutside: RealT,
    /// `qhull_options`: descriptive list of options (`char qhull_options[512]`)
    pub qhull_options: String,
    /// `qhull_optionlen`: length of last line
    pub qhull_optionlen: i32,
    /// `DISTround`: max round off error for distances
    pub DISTround: RealT,
    /// `MINoutside`: Qhull's minimum outside distance ('Wn' or 'Cn')
    pub MINoutside: RealT,
    /// `FORCEoutput`: true 'Po' if forcing output despite degeneracies
    pub FORCEoutput: bool,
    /// `APPROXhull`: true 'Wn' if MINoutside set
    pub APPROXhull: bool,
    /// `facet_list`: first facet
    pub facet_list: FacetId,
    /// `facet_tail`: end of facet_list (dummy facet with id 0 and next==NULL)
    pub facet_tail: FacetId,
    /// `facet_next`: next facet for buildhull()
    pub facet_next: FacetId,
    /// `newfacet_list`: list of new facets to end of facet_list
    pub newfacet_list: FacetId,
    /// `visible_list`: list of visible facets preceding newfacet_list
    pub visible_list: FacetId,
    /// `num_visible`: current number of visible facets
    pub num_visible: i32,
    /// `tracefacet_id`: set at init, then can print whenever
    pub tracefacet_id: u32,
    /// `tracefacet`: set in newfacet/mergefacet, undone in delfacet and qh_errexit
    pub tracefacet: FacetId,
    /// `tracevertex_id`
    pub tracevertex_id: u32,
    /// `tracevertex`
    pub tracevertex: VertexId,
    /// `vertex_list`: list of all vertices, to vertex_tail
    pub vertex_list: VertexId,
    /// `vertex_tail`: end of vertex_list (dummy vertex with ID 0, next NULL)
    pub vertex_tail: VertexId,
    /// `newvertex_list`: list of vertices in newfacet_list, to vertex_tail
    pub newvertex_list: VertexId,
    /// `num_facets`: current number of facets
    pub num_facets: i32,
    /// `num_vertices`: current number of vertices
    pub num_vertices: i32,
    /// `facet_id`: ID of next, new facet from newfacet()
    pub facet_id: u32,
    /// `ridge_id`: ID of next, new ridge from newridge()
    pub ridge_id: u32,
    /// `vertex_id`: ID of next, new vertex from newvertex()
    pub vertex_id: u32,
    /// The facets (C allocates each with qh_memalloc; a facet pointer is its index here; 0 is NULL).
    pub facets: Vec<FacetT>,
    /// The vertices (index; 0 is NULL).
    pub vertices: Vec<VertexT>,
    /// The ridges (index; 0 is NULL).
    pub ridges: Vec<RidgeT>,
}

/// A `facetT *`: an index into `QhT::facets`, 0 being NULL.
pub type FacetId = usize;
/// A `vertexT *`: an index into `QhT::vertices`, 0 being NULL.
pub type VertexId = usize;
/// A `ridgeT *`: an index into `QhT::ridges`, 0 being NULL.
pub type RidgeId = usize;

/// `facetT` (libqhull_r.h), the fields used so far (more come with the functions that read them).
#[derive(Clone, Debug, Default)]
pub struct FacetT {
    /// `furthestdist`: distance to furthest point of outsideset (!qh_COMPUTEfurthest)
    pub furthestdist: RealT,
    /// `maxoutside`: max computed distance of point to facet (qh_MAXoutside)
    pub maxoutside: RealT,
    /// `offset`: exact offset of hyperplane from origin
    pub offset: RealT,
    /// `normal`: normal of hyperplane, hull_dim coefficients
    pub normal: Vec<RealT>,
    /// `previous`: previous facet in the facet_list or NULL
    pub previous: FacetId,
    /// `next`: next facet in the facet_list or facet_tail
    pub next: FacetId,
    /// `vertices`
    pub vertices: Option<crate::qset_r::SetT>,
    /// `ridges`
    pub ridges: Option<crate::qset_r::SetT>,
    /// `neighbors`
    pub neighbors: Option<crate::qset_r::SetT>,
    /// `outsideset`
    pub outsideset: Option<crate::qset_r::SetT>,
    /// `coplanarset`
    pub coplanarset: Option<crate::qset_r::SetT>,
    /// `visitid`
    pub visitid: u32,
    /// `id`: unique identifier from qh.facet_id, 1..qh.facet_id, 0 is sentinel
    pub id: u32,
    /// `newfacet`: True if facet on qh.newfacet_list (new/qh.first_newfacet or merged)
    pub newfacet: bool,
    /// `visible`: True if visible facet (will be deleted)
    pub visible: bool,
    /// `toporient`: True if created with top orientation
    pub toporient: bool,
    /// `simplicial`: True if simplicial facet, ->ridges may be implicit
    pub simplicial: bool,
    /// `good`: True if a facet marked good for output
    pub good: bool,
    /// `flipped`: True if facet is flipped
    pub flipped: bool,
    /// `upperdelaunay`: True if facet is upper envelope of Delaunay triangulation
    pub upperdelaunay: bool,
}

/// `vertexT` (libqhull_r.h), the fields used so far.
#[derive(Clone, Debug, Default)]
pub struct VertexT {
    /// `next`: next vertex in vertex_list or vertex_tail
    pub next: VertexId,
    /// `previous`: previous vertex in vertex_list or NULL, for C++ interface
    pub previous: VertexId,
    /// `point`: hull_dim coordinates (coordT): here the offset of its first coordinate in the point array
    pub point: Option<usize>,
    /// `neighbors`: neighboring facets of vertex, qh_vertexneighbors()
    pub neighbors: Option<crate::qset_r::SetT>,
    /// `id`: unique identifier, 1..qh.vertex_id,  0 for sentinel, printed as 'r%d'
    pub id: u32,
    /// `visitid`
    pub visitid: u32,
    /// `newfacet`: True if vertex is in a new facet
    pub newfacet: bool,
}

/// `ridgeT` (libqhull_r.h), the fields used so far.
#[derive(Clone, Debug, Default)]
pub struct RidgeT {
    /// `vertices`
    pub vertices: Option<crate::qset_r::SetT>,
    /// `top`: top facet for ridge
    pub top: FacetId,
    /// `bottom`: bottom facet for ridge
    pub bottom: FacetId,
    /// `id`: unique identifier.  Same size as vertex_id, printed as 'r%d'
    pub id: u32,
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
            hull_dim: 0,
            max_outside: 0.0,
            MAXabs_coord: 0.0,
            MAXwidth: 0.0,
            MAXsumcoord: 0.0,
            min_vertex: 0.0,
            WAScoplanar: false,
            ZEROcentrum: false,
            ZEROall_ok: false,
            MINlastcoord: 0.0,
            MAXlastcoord: 0.0,
            SCALElast: false,
            GOODpointp: None,
            RANDOMdist: false,
            RANDOMfactor: 0.0,
            ALLpoints: false,
            RANDOMoutside: false,
            num_points: 0,
            first_point: 0,
            other_points: None,
            last_random: 0,
            normal_size: 0,
            RANDOMa: 0.0,
            RANDOMb: 0.0,
            old_randomdist: false,
            PRINTstatistics: false,
            TRACElevel: 0,
            TRACEdist: 0.0,
            DELAUNAY: false,
            UPPERdelaunay: false,
            furthest_id: 0,
            interior_point: Vec::new(),
            wnewvertexmax: -REAL_MAX,
            zsetplane: 0,
            SETroundoff: false,
            MINdenom_1_2: 0.0,
            MINdenom_2: 0.0,
            ANGLEround: 0.0,
            premerge_cos: 0.0,
            postmerge_cos: 0.0,
            premerge_centrum: 0.0,
            postmerge_centrum: 0.0,
            POSTmerge: false,
            MERGING: false,
            ONEmerge: 0.0,
            NEARinside: 0.0,
            KEEPcoplanar: false,
            KEEPinside: false,
            KEEPnearinside: false,
            MINvisible: 0.0,
            MAXcoplanar: 0.0,
            WIDEfacet: 0.0,
            BESToutside: false,
            max_vertex: 0.0,
            MAXoutside: 0.0,
            qhull_options: String::new(),
            qhull_optionlen: 0,
            DISTround: 0.0,
            MINoutside: 0.0,
            FORCEoutput: false,
            APPROXhull: false,
            facet_list: 0,
            facet_tail: 0,
            facet_next: 0,
            newfacet_list: 0,
            visible_list: 0,
            num_visible: 0,
            tracefacet_id: 0,
            tracefacet: 0,
            tracevertex_id: 0,
            tracevertex: 0,
            vertex_list: 0,
            vertex_tail: 0,
            newvertex_list: 0,
            num_facets: 0,
            num_vertices: 0,
            facet_id: 0,
            ridge_id: 0,
            vertex_id: 0,
            facets: vec![FacetT::default()],
            vertices: vec![VertexT::default()],
            ridges: vec![RidgeT::default()],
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
