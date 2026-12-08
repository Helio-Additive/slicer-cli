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
    /// `first_newfacet`: the first facet id of qh.newfacet_list, 0 if none
    pub first_newfacet: u32,
    /// `NEWfacets`: True while visible facets invalid due to new or merge
    pub NEWfacets: bool,
    /// `NEWtentative`: True while new facets are tentative due to !MERGEpinched or ONLYgood
    pub NEWtentative: bool,
    /// `VERTEXneighbors`: True if maintaining vertex neighbors
    pub VERTEXneighbors: bool,
    /// `vertex_visit`: unique ID for searching vertices, reset with qh_buildtracing
    pub vertex_visit: u32,
    /// `visit_id`: unique ID for searching neighborhoods
    pub visit_id: u32,
    /// `ONLYgood`: true 'Qg' if process points with good visible or horizon facets
    pub ONLYgood: bool,
    /// `NARROWhull`: set in qh_initialhull if angle < qh_MAXnarrow
    pub NARROWhull: bool,
    /// `NOnarrow`: true 'Q10' if no special processing for narrow distributions
    pub NOnarrow: bool,
    /// `RERUN`: number of rerun's
    pub RERUN: i32,
    /// `PRINTprecision`: false 'Pp' if not reporting precision problems
    pub PRINTprecision: bool,
    /// `ATinfinity`: true 'Qz' if point num_points-1 is \"at-infinity\"
    pub ATinfinity: bool,
    /// `CHECKduplicates`: true 'Q15' if qh_maybe_duplicateridges after each qh_mergefacet
    pub CHECKduplicates: bool,
    /// `CHECKfrequently`: true 'Tc' if checking frequently
    pub CHECKfrequently: bool,
    /// `CENTERtype`: the type of facet->center (qh_CENTER)
    pub CENTERtype: i32,
    /// `del_vertices`: vertices to partition and delete with visible facets
    pub del_vertices: Option<crate::qset_r::SetT>,
    /// `degen_mergeset`: temporary set of degenerate and redundant merges
    pub degen_mergeset: Option<crate::qset_r::SetT>,
    /// `zprocessed`: `qh.qhstat.stats[Zprocessed].i`: points processed
    pub zprocessed: i32,
    /// `findbestnew`: True if partitioning calls qh_findbestnew
    pub findbestnew: bool,
    /// `findbest_notsharp`: True if new facets are at least 90 degrees from neighboring facets
    pub findbest_notsharp: bool,
    /// `coplanarfacetset`: set of coplanar facets for searching qh_findbesthorizon()
    pub coplanarfacetset: Option<crate::qset_r::SetT>,
    /// `TEMPsize`: size for small, temporary sets (in quick mem)
    pub TEMPsize: i32,
    /// `num_outside`: number of points in outsidesets (for tracing and RANDOMoutside)
    pub num_outside: i32,
    /// `repart_facetid`: previous facetid to prevent recursive qh_partitioncoplanar+qh_partitionpoint
    pub repart_facetid: u32,
    /// `coplanar_apex`: point that failed to form a cone of facets (qh_buildcone_onlygood), as its offset
    pub coplanar_apex: Option<usize>,
    /// `TRACEpoint`: 'TPn' start tracing when point n is a vertex, use qh_IDunknown (-1) after qh_buildhull and qh_postmerge
    pub TRACEpoint: i32,
    /// `STOPcone`: 'TCn' 1+n for stopping after cone for point n
    pub STOPcone: i32,
    /// `STOPpoint`: 'TVn' 'TV-n' 1+n for stopping after/before(-) adding point n
    pub STOPpoint: i32,
    /// `GOODvertexp`: the actual point ('QVn'), as its offset
    pub GOODvertexp: Option<usize>,
    /// `input_dim`: dimension of input, set by initbuffers
    pub input_dim: i32,
    /// `lower_threshold`: don't print if facet->normal[k]<=lower_threshold[k]
    pub lower_threshold: Vec<RealT>,
    /// `upper_threshold`: don't print if facet->normal[k] >=upper_threshold[k]
    pub upper_threshold: Vec<RealT>,
    /// `lower_bound`: scale point[k] to new lower bound
    pub lower_bound: Vec<RealT>,
    /// `upper_bound`: scale point[k] to new upper bound
    pub upper_bound: Vec<RealT>,
    /// `ztotmerge`: `qh.qhstat.stats[Ztotmerge].i`: the number of merges (qh_USEfindbestnew)
    pub ztotmerge: i32,
    /// `PICKfurthest`: true 'Q9' if process furthest of furthest points
    pub PICKfurthest: bool,
    /// `VIRTUALmemory`: true 'Q7' if depth-first processing in buildhull
    pub VIRTUALmemory: bool,
    /// `TRInormals`: true 'Q11' if triangulate duplicates ->normal and ->center
    pub TRInormals: bool,
    /// `traceridge`: set in newridge or mergeridge, cleared in delridge
    pub traceridge: RidgeId,
    /// `vertex_mergeset`: temporary set of vertex merges
    pub vertex_mergeset: Option<crate::qset_r::SetT>,
    /// `hash_table`: hash table for matching ridges in qh_matchfacets, size is setsize()
    pub hash_table: Option<crate::qset_r::SetT>,
    /// `facet_mergeset`: temporary set of merges to be done (merge handles)
    pub facet_mergeset: Option<crate::qset_r::SetT>,
    /// The merges (`mergeT *` is an index; 0 is NULL).
    pub merges: Vec<MergeT>,
    /// `VERIFYoutput`: true 'Tv' if verify output at end of qhull
    pub VERIFYoutput: bool,
    /// `NOerrexit`: true if qh.errexit is not available, cleared after setjmp
    pub NOerrexit: bool,
    /// `GOODclosest`: closest facet to GOODthreshold in qh_findgood
    pub GOODclosest: FacetId,
    /// `ONLYmax`: true 'Qm' if only process points that increase max_outside
    pub ONLYmax: bool,
    /// `maxoutdone`: set qh_check_maxout(), cleared by qh_addpoint()
    pub maxoutdone: bool,
    /// `PRINTsummary`: true 's' if printing summary to stderr
    pub PRINTsummary: bool,
    /// `PRINTout[qh_PRINTEND]`: list of output formats to print
    pub PRINTout: [i32; QH_PRINTEND],
    /// `ALLOWwide`: true 'Q12' if allow wide facets and wide dupridges, c.f. qh_WIDEmaxoutside
    pub ALLOWwide: bool,
    /// `traceridge_id`: ridge to trace, -1 for none (an unsigned id)
    pub traceridge_id: u32,
    /// `centrum_radius`: max centrum radius for convexity ('Cn' + 2*qh.DISTround)
    pub centrum_radius: RealT,
    /// `cos_max`: max cosine for convexity (roundoff added)
    pub cos_max: RealT,
    /// `SKIPconvex`: true 'Q6' if skip convexity testing during pre-merge
    pub SKIPconvex: bool,
    /// `POSTmerging`: true when post merging
    pub POSTmerging: bool,
    /// `ANGLEmerge`: true 'Q1' if sort potential merges by type/angle instead of type/distance
    pub ANGLEmerge: bool,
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

/// A `facetT *`: an index into `QhT::facets`, 0 being NULL; 1 and 2 are the sentinels below.
pub type FacetId = usize;
/// `qh_DUPLICATEridge` (poly_r.h 46): `(facetT *)1L`, a neighbor marking a duplicate ridge.
pub const QH_DUPLICATERIDGE: FacetId = 1;
/// `qh_MERGEridge` (poly_r.h 58): `(facetT *)2L`, a neighbor marking a merged ridge.
pub const QH_MERGERIDGE: FacetId = 2;
/// `qh_IDnone` (libqhull_r.h): a NULL point.
pub const QH_IDNONE: i32 = -3;
/// `qh_PRINTnone` (libqhull_r.h 150).
pub const QH_PRINTNONE: i32 = 0;
/// `qh_PRINTsummary` (libqhull_r.h 159).
pub const QH_PRINTSUMMARY: i32 = 24;
/// `qh_PRINTEND` (libqhull_r.h 161).
pub const QH_PRINTEND: usize = 29;
/// `qh_IDinterior`: qh.interior_point.
pub const QH_IDINTERIOR: i32 = -2;
/// `qh_IDunknown`: a point not in qh.first_point nor qh.other_points.
pub const QH_IDUNKNOWN: i32 = -1;
/// `qh_AScentrum` (libqhull_r.h 134): facet->center is a centrum.
pub const QH_ASCENTRUM: i32 = 2;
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
    /// `f`: the union of `area` (a double), `replace`, `samecycle`, `newcycle`, `trivisible`, `triowner` (facet
    /// pointers): its eight bytes (a pointer is the facet's index)
    pub f: u64,
    /// `center`: set according to qh.CENTERtype (shared by the facets of a triangulated facet, which compare the
    /// pointers: an `Rc` here)
    pub center: Option<std::rc::Rc<Vec<RealT>>>,
    /// `nummerge`: number of merges (9 bits in C, at most qh_MAXnummerge)
    pub nummerge: u32,
    /// `notfurthest`: True if last point of outsideset is not furthest
    pub notfurthest: bool,
    /// `coplanarhorizon`: True if horizon facet is coplanar at last use
    pub coplanarhorizon: bool,
    /// `mergehorizon`: True if will merge into horizon (its first neighbor w/ f.coplanarhorizon)
    pub mergehorizon: bool,
    /// `keepcentrum`: True if keep old centrum after a merge, or marks owner for ->tricoplanar
    pub keepcentrum: bool,
    /// `tested`: True if facet convexity has been tested (false after merge)
    pub tested: bool,
    /// `tricoplanar`: True if TRIangulate and simplicial and coplanar with a neighbor
    pub tricoplanar: bool,
    /// `seen`: used to perform operations only once, like visitid
    pub seen: bool,
    /// `seen2`
    pub seen2: bool,
    /// `dupridge`: True if facet has one or more dupridge in a new facet (qh_matchneighbor)
    pub dupridge: bool,
    /// `newmerge`: True if facet is newly merged for reducevertices
    pub newmerge: bool,
    /// `degenerate`: True if facet is degenerate (degen_mergeset or ->tested)
    pub degenerate: bool,
    /// `redundant`: True if facet is redundant (degen_mergeset)
    pub redundant: bool,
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
    /// `seen`: used to perform operations only once
    pub seen: bool,
    /// `seen2`
    pub seen2: bool,
    /// `deleted`: True if vertex on qh.del_vertices
    pub deleted: bool,
    /// `partitioned`: True if vertex->point partitioned into coplanar facets
    pub partitioned: bool,
    /// `delridge`: True if vertex was on a deleted ridge
    pub delridge: bool,
}

/// `mergeT` (merge_r.h 86-96).
#[derive(Clone, Debug, Default)]
pub struct MergeT {
    /// `angle`: cosine of angle between normals of facet1 and facet2, null value and right angle is 0.0, coplanar is 1.0,
    /// narrow is -1.0
    pub angle: RealT,
    /// `distance`: absolute value of distance between vertices, centrum and facet, or vertex and facet
    pub distance: RealT,
    /// `facet1`: will merge facet1 into facet2
    pub facet1: FacetId,
    /// `facet2`
    pub facet2: FacetId,
    /// `vertex1`: will merge vertext1 into vertex2 for MRGsubridge or MRGvertices
    pub vertex1: VertexId,
    /// `vertex2`
    pub vertex2: VertexId,
    /// `ridge1`: the duplicate ridges resolved by MRGvertices
    pub ridge1: RidgeId,
    /// `ridge2`: merge is deleted if either ridge is deleted (qh_delridge)
    pub ridge2: RidgeId,
    /// `mergetype`
    pub mergetype: i32,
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
    /// `seen`: used to perform operations only once
    pub seen: bool,
    /// `tested`: True when ridge is tested for convexity by centrum or opposite vertices
    pub tested: bool,
    /// `nonconvex`: True if getmergeset detected a non-convex neighbor
    pub nonconvex: bool,
    /// `mergevertex`: True if pending qh_appendvertexmerge due to qh_maybe_duplicateridge
    pub mergevertex: bool,
    /// `simplicialtop`: True if top was simplicial (original vertices)
    pub simplicialtop: bool,
    /// `simplicialbot`: True if bottom was simplicial (original vertices)
    pub simplicialbot: bool,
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
            first_newfacet: 0,
            NEWfacets: false,
            NEWtentative: false,
            VERTEXneighbors: false,
            vertex_visit: 0,
            visit_id: 0,
            ONLYgood: false,
            NARROWhull: false,
            NOnarrow: false,
            RERUN: 0,
            PRINTprecision: false,
            ATinfinity: false,
            CHECKduplicates: false,
            CHECKfrequently: false,
            CENTERtype: 0,
            del_vertices: None,
            degen_mergeset: None,
            zprocessed: 0,
            findbestnew: false,
            findbest_notsharp: false,
            coplanarfacetset: None,
            TEMPsize: 0,
            num_outside: 0,
            repart_facetid: 0,
            coplanar_apex: None,
            TRACEpoint: 0,
            STOPcone: 0,
            STOPpoint: 0,
            GOODvertexp: None,
            input_dim: 0,
            lower_threshold: Vec::new(),
            upper_threshold: Vec::new(),
            lower_bound: Vec::new(),
            upper_bound: Vec::new(),
            ztotmerge: 0,
            PICKfurthest: false,
            VIRTUALmemory: false,
            TRInormals: false,
            traceridge: 0,
            vertex_mergeset: None,
            hash_table: None,
            facet_mergeset: None,
            merges: vec![MergeT::default()],
            VERIFYoutput: false,
            NOerrexit: true,
            GOODclosest: 0,
            ONLYmax: false,
            maxoutdone: false,
            PRINTsummary: false,
            PRINTout: [QH_PRINTNONE; QH_PRINTEND],
            ALLOWwide: false,
            traceridge_id: 0,
            centrum_radius: 0.0,
            cos_max: 0.0,
            SKIPconvex: false,
            POSTmerging: false,
            ANGLEmerge: false,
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
            // slots 0 (NULL), 1 (qh_DUPLICATEridge) and 2 (qh_MERGEridge) are not facets
            facets: vec![FacetT::default(), FacetT::default(), FacetT::default()],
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

/// `qh_RATIOcoplanaroutside` (user_r.h 820): a coplanar point that far above qh.MAXoutside is repartitioned.
pub const QH_RATIOCOPLANAROUTSIDE: RealT = 30.0;

/// `qh_partitionpoint(qh, point, facet)` (libqhull_r.c): assigns a point (the offset of its first coordinate) to the
/// outside set of the facet it is farthest above (qh_findbestnew or qh_findbest from facet), else as a coplanar or
/// inside point (qh_partitioncoplanar); keeps qh.facet_next before a facet given its first outside point.
pub fn qh_partitionpoint(qh: &mut QhT, coords: &[RealT], point: usize, facet: FacetId) -> Result<(), QhRestart> {
    use crate::qset_r::{qh_setappend, qh_setappend2ndlast, qh_setlast};
    let mut isoutside = false;
    let mut isnewoutside = false;
    let mut numpart = 0;
    let (bestfacet, mut bestdist) = if qh.findbestnew {
        let bo = qh.BESToutside;
        crate::geom_r::qh_findbestnew(qh, coords, point, facet, bo, Some(&mut isoutside), &mut numpart)
    } else {
        let bo = qh.BESToutside;
        crate::geom_r::qh_findbest(qh, coords, point, facet, bo, true, false, Some(&mut isoutside), &mut numpart)
    };
    // zinc_(Ztotpartition); zzadd_(Zpartition, numpart);
    if qh.facets[bestfacet].visible {
        panic!("qhull internal error (qh_partitionpoint): cannot partition p{} of f{} into visible facet f{}", crate::poly2_r::qh_pointid(qh, Some(point)), qh.facets[facet].id, qh.facets[bestfacet].id);
    }
    if qh.NARROWhull {
        if qh.DELAUNAY && !isoutside && bestdist >= -qh.MAXcoplanar {
            qh_joggle_restart(qh, "nearly incident point (narrow hull)")?;
        }
        if qh.KEEPnearinside {
            if bestdist >= -qh.NEARinside {
                isoutside = true;
            }
        } else if bestdist >= -qh.MAXcoplanar {
            isoutside = true;
        }
    }
    if isoutside {
        let empty = qh.facets[bestfacet].outsideset.is_none() || qh_setlast(qh.facets[bestfacet].outsideset.as_ref()) == 0;
        if empty {
            let mut set = qh.facets[bestfacet].outsideset.take();
            qh_setappend(&mut qh.qhmem, &mut set, point + 1);
            qh.facets[bestfacet].outsideset = set;
            if !qh.NARROWhull || bestdist > qh.MINoutside {
                isnewoutside = true;
            }
            qh.facets[bestfacet].furthestdist = bestdist; // #if !qh_COMPUTEfurthest
        } else {
            let previousdist = qh.facets[bestfacet].furthestdist;
            let mut set = qh.facets[bestfacet].outsideset.take();
            if previousdist < bestdist {
                qh_setappend(&mut qh.qhmem, &mut set, point + 1);
                qh.facets[bestfacet].furthestdist = bestdist;
                if qh.NARROWhull && previousdist < qh.MINoutside && bestdist >= qh.MINoutside {
                    isnewoutside = true;
                }
            } else {
                qh_setappend2ndlast(&mut qh.qhmem, &mut set, point + 1);
            }
            qh.facets[bestfacet].outsideset = set;
        }
        if isnewoutside && qh.facet_next != bestfacet {
            if qh.facets[bestfacet].newfacet {
                if qh.facets[qh.facet_next].newfacet {
                    qh.facet_next = qh.newfacet_list; // make sure it's after qh.facet_next
                }
            } else {
                crate::poly_r::qh_removefacet(qh, bestfacet); // make sure it's after qh.facet_next
                crate::poly_r::qh_appendfacet(qh, bestfacet);
                if qh.newfacet_list != 0 {
                    qh.facets[bestfacet].newfacet = true;
                }
            }
        }
        qh.num_outside += 1;
    } else if qh.DELAUNAY || bestdist >= -qh.MAXcoplanar {
        // for 'd', bestdist skips upperDelaunay facets
        if qh.DELAUNAY {
            qh_joggle_restart(qh, "nearly incident point")?;
        }
        // allow coplanar points with joggle, may be interior; zzinc_(Zcoplanarpart)
        if (qh.KEEPcoplanar as i32 + qh.KEEPnearinside as i32) != 0 || bestdist > qh.max_outside {
            let allnew = qh.findbestnew;
            qh_partitioncoplanar(qh, coords, point, bestfacet, Some(&mut bestdist), allnew)?;
        }
    } else if qh.KEEPnearinside && bestdist >= -qh.NEARinside {
        // zinc_(Zpartnear)
        let allnew = qh.findbestnew;
        qh_partitioncoplanar(qh, coords, point, bestfacet, Some(&mut bestdist), allnew)?;
    } else {
        // zinc_(Zpartinside)
        if qh.KEEPinside {
            let allnew = qh.findbestnew;
            qh_partitioncoplanar(qh, coords, point, bestfacet, Some(&mut bestdist), allnew)?;
        }
    }
    Ok(())
}

/// `qh_partitioncoplanar(qh, point, facet, dist, allnew)` (libqhull_r.c): a coplanar or inside point: raises
/// qh.max_outside, repartitions it as an outside point when it is far above a twisted or hidden facet, and keeps it in
/// the facet's coplanar set ('Qc', 'Qi', near-inside), the farthest last.
pub fn qh_partitioncoplanar(qh: &mut QhT, coords: &[RealT], point: usize, facet: FacetId, dist: Option<&mut RealT>, allnew: bool) -> Result<(), QhRestart> {
    use crate::qset_r::{qh_setappend, qh_setappend2ndlast, qh_setlast};
    let mut numpart = 0;
    let mut isoutside = false;
    let mut repartition = false;
    qh.WAScoplanar = true;
    let given = dist.is_some();
    let (bestfacet, bestdist) = if let Some(d) = dist {
        (facet, *d)
    } else {
        let (bf, bd) = if allnew {
            crate::geom_r::qh_findbestnew(qh, coords, point, facet, true, Some(&mut isoutside), &mut numpart)
        } else {
            let d = qh.DELAUNAY;
            crate::geom_r::qh_findbest(qh, coords, point, facet, true, false, d, Some(&mut isoutside), &mut numpart)
        };
        // zinc_(Ztotpartcoplanar); zzadd_(Zpartcoplanar, numpart);
        if !qh.DELAUNAY && !qh.KEEPinside {
            // for 'd', bestdist skips upperDelaunay facets
            if qh.KEEPnearinside {
                if bd < -qh.NEARinside {
                    qh.repart_facetid = 0; // zinc_(Zcoplanarinside)
                    return Ok(());
                }
            } else if bd < -qh.MAXcoplanar {
                qh.repart_facetid = 0;
                return Ok(());
            }
        }
        (bf, bd)
    };
    if qh.facets[bestfacet].visible {
        panic!("qhull internal error (qh_partitioncoplanar): cannot partition coplanar p{} of f{} into visible facet f{}", crate::poly2_r::qh_pointid(qh, Some(point)), qh.facets[facet].id, qh.facets[bestfacet].id);
    }
    if bestdist > qh.max_outside {
        if !given && facet != bestfacet {
            // can't be recursive from qh_partitionpoint since facet != bestfacet; zinc_(Zpartangle)
            let (n1, n2) = (qh.facets[facet].normal.clone(), qh.facets[bestfacet].normal.clone());
            let angle = crate::geom_r::qh_getangle(qh, &n1, &n2);
            if angle < 0.0 {
                let vs = qh.facets[bestfacet].vertices.clone().expect("vertices");
                let _nearest = crate::geom2_r::qh_vertex_bestdist(qh, coords, &vs);
                // typically due to deleted vertex and coplanar facets; zinc_(Zpartcorner)
                repartition = true;
            }
        }
        if !repartition && bestdist > qh.MAXoutside * QH_RATIOCOPLANAROUTSIDE {
            let vs = qh.facets[bestfacet].vertices.clone().expect("vertices");
            let nearest = crate::geom2_r::qh_vertex_bestdist(qh, coords, &vs);
            if qh.facets[facet].id == qh.facets[bestfacet].id {
                if qh.facets[facet].id == qh.repart_facetid {
                    panic!("Qhull internal error (qh_partitioncoplanar): infinite loop due to recursive call to qh_partitionpoint.  Repartition point p{} from f{} as a outside point", crate::poly2_r::qh_pointid(qh, Some(point)), qh.facets[facet].id);
                }
                qh.repart_facetid = qh.facets[facet].id; // reset after call to qh_partitionpoint
            }
            if Some(point) == qh.coplanar_apex {
                // otherwise may loop indefinitely, the point is well above a facet, yet near a vertex
                panic!("Qhull topology error (qh_partitioncoplanar): can not repartition coplanar point p{} from f{} as outside point above f{}", crate::poly2_r::qh_pointid(qh, Some(point)), qh.facets[facet].id, qh.facets[bestfacet].id);
            }
            if nearest < 2.0 * qh.MAXoutside * QH_RATIOCOPLANAROUTSIDE {
                // zinc_(Zparttwisted)
                eprintln!("Qhull precision warning: repartition coplanar point p{} from f{} as an outside point above twisted facet f{}", crate::poly2_r::qh_pointid(qh, Some(point)), qh.facets[facet].id, qh.facets[bestfacet].id);
            } else {
                // zinc_(Zparthidden)
                eprintln!("Qhull precision warning: repartition coplanar point p{} from f{} as an outside point above hidden facet f{}", crate::poly2_r::qh_pointid(qh, Some(point)), qh.facets[facet].id, qh.facets[bestfacet].id);
            }
            repartition = true;
        }
        if repartition {
            let oldfindbest = qh.findbestnew;
            qh.findbestnew = false;
            qh_partitionpoint(qh, coords, point, bestfacet)?;
            qh.findbestnew = oldfindbest;
            qh.repart_facetid = 0;
            return Ok(());
        }
        qh.repart_facetid = 0;
        qh.max_outside = bestdist;
        // bestdist > qh->TRACEdist || qh->IStracing >= 3: trace output and qh_errprint "DISTANT"
    }
    if (qh.KEEPcoplanar as i32 + qh.KEEPinside as i32 + qh.KEEPnearinside as i32) != 0 {
        let oldfurthest = qh_setlast(qh.facets[bestfacet].coplanarset.as_ref());
        let mut dist2 = 0.0;
        if oldfurthest != 0 {
            // zinc_(Zcomputefurthest)
            dist2 = crate::geom_r::qh_distplane(qh, coords, oldfurthest - 1, bestfacet);
        }
        let mut set = qh.facets[bestfacet].coplanarset.take();
        if oldfurthest == 0 || dist2 < bestdist {
            qh_setappend(&mut qh.qhmem, &mut set, point + 1);
        } else {
            qh_setappend2ndlast(&mut qh.qhmem, &mut set, point + 1);
        }
        qh.facets[bestfacet].coplanarset = set;
    }
    Ok(())
}

/// `qh_partitionall(qh, vertices, points, numpoints)` (libqhull_r.c): partitions all points but the vertices (and
/// the good point / vertex) into the outside sets of the initial facets, each point to the first facet it is
/// qh_DISToutside above (the farthest last); with 'Qf', merging or 'Qc' / 'Qi', the rest through qh_partitionpoint
/// with qh_findbestnew. `points` is the offset of the first point in `coords`.
pub fn qh_partitionall(qh: &mut QhT, coords: &[RealT], vertices: &crate::qset_r::SetT, points: usize, numpoints: usize) -> Result<(), QhRestart> {
    use crate::poly2_r::qh_pointid;
    use crate::qset_r::{qh_setappend, qh_setfree, qh_setnew, qh_settemp, qh_settempfree, qh_settruncate};
    let mut bestdist = -REAL_MAX;
    let mut pointset = Some(qh_settemp(&mut qh.qhmem, numpoints as i32));
    qh.num_outside = 0;
    {
        let ps = pointset.as_mut().expect("pointset");
        let dim = qh.hull_dim as usize;
        for i in 0..numpoints {
            ps.e[i] = points + i * dim + 1;
        }
        qh_settruncate(ps, numpoints as i32);
    }
    for vertex in vertices.elements() {
        let id = qh_pointid(qh, qh.vertices[vertex].point);
        if id >= 0 {
            pointset.as_mut().expect("pointset").e[id as usize] = 0;
        }
    }
    let id = qh_pointid(qh, qh.GOODpointp);
    if id >= 0 && qh.STOPcone - 1 != id && -qh.STOPpoint - 1 != id {
        pointset.as_mut().expect("pointset").e[id as usize] = 0;
    }
    if qh.GOODvertexp.is_some() && qh.ONLYgood && !qh.MERGING {
        // matches qhull()
        let id = qh_pointid(qh, qh.GOODvertexp);
        if id >= 0 {
            pointset.as_mut().expect("pointset").e[id as usize] = 0;
        }
    }
    if !qh.BESToutside {
        // matches conditional for qh_partitionpoint below
        let distoutside = crate::geom_r::qh_distoutside(qh); // multiple of qh.MINoutside & qh.max_outside
        // zval_(Ztotpartition)= qh->num_points - qh->hull_dim - 1;
        let mut remaining = qh.num_facets;
        let mut point_end = numpoints as i32;
        let mut facet = qh.facet_list;
        while facet != 0 && qh.facets[facet].next != 0 {
            let size = point_end / remaining + 100;
            remaining -= 1;
            qh.facets[facet].outsideset = Some(qh_setnew(&mut qh.qhmem, size));
            let mut bestpoint = 0usize;
            point_end = 0;
            // FOREACHpoint_i_(qh, pointset)
            let n = crate::qset_r::qh_setsize(pointset.as_ref()) as usize;
            for point_i in 0..n {
                let point = pointset.as_ref().expect("pointset").e[point_i];
                if point != 0 {
                    // zzinc_(Zpartitionall)
                    let dist = crate::geom_r::qh_distplane(qh, coords, point - 1, facet);
                    if dist < distoutside {
                        pointset.as_mut().expect("pointset").e[point_end as usize] = point;
                        point_end += 1;
                    } else {
                        qh.num_outside += 1;
                        if bestpoint == 0 {
                            bestpoint = point;
                            bestdist = dist;
                        } else if dist > bestdist {
                            let mut set = qh.facets[facet].outsideset.take();
                            qh_setappend(&mut qh.qhmem, &mut set, bestpoint);
                            qh.facets[facet].outsideset = set;
                            bestpoint = point;
                            bestdist = dist;
                        } else {
                            let mut set = qh.facets[facet].outsideset.take();
                            qh_setappend(&mut qh.qhmem, &mut set, point);
                            qh.facets[facet].outsideset = set;
                        }
                    }
                }
            }
            if bestpoint != 0 {
                let mut set = qh.facets[facet].outsideset.take();
                qh_setappend(&mut qh.qhmem, &mut set, bestpoint);
                qh.facets[facet].outsideset = set;
                qh.facets[facet].furthestdist = bestdist; // #if !qh_COMPUTEfurthest
            } else {
                let mut set = qh.facets[facet].outsideset.take();
                qh_setfree(&mut qh.qhmem, &mut set);
                qh.facets[facet].outsideset = set;
            }
            qh_settruncate(pointset.as_mut().expect("pointset"), point_end);
            facet = qh.facets[facet].next;
        }
    }
    // if !qh->BESToutside, pointset contains points not assigned to outsideset
    if qh.BESToutside || qh.MERGING || qh.KEEPcoplanar || qh.KEEPinside || qh.KEEPnearinside {
        qh.findbestnew = true;
        let n = crate::qset_r::qh_setsize(pointset.as_ref()) as usize;
        for point_i in 0..n {
            let point = pointset.as_ref().expect("pointset").e[point_i];
            if point != 0 {
                let fl = qh.facet_list;
                qh_partitionpoint(qh, coords, point - 1, fl)?;
            }
        }
        qh.findbestnew = false;
    }
    // zzadd_(Zpartitionall, zzval_(Zpartition)); zzval_(Zpartition)= 0;
    qh_settempfree(&mut qh.qhmem, &mut pointset);
    // qh->IStracing >= 4: qh_printfacetlist (output)
    Ok(())
}

/// `qh_furthestout(qh, facet)` (libqhull_r.c): recomputes facet's furthest outside distance. (As in qhull 2020.2, the
/// loop leaves `point` NULL, so the furthest point is not moved to the end: `qh_setdel` / `qh_setappend` of NULL.)
pub fn qh_furthestout(qh: &mut QhT, coords: &[RealT], facet: FacetId) {
    let mut bestpoint = 0;
    let mut bestdist = -REAL_MAX;
    for point in qh.facets[facet].outsideset.clone().map(|s| s.elements()).unwrap_or_default() {
        let dist = crate::geom_r::qh_distplane(qh, coords, point - 1, facet);
        // zinc_(Zcomputefurthest)
        if dist > bestdist {
            bestpoint = point;
            bestdist = dist;
        }
    }
    if bestpoint != 0 {
        let point = 0; // FOREACHpoint_ ends with point NULL
        crate::qset_r::qh_setdel(qh.facets[facet].outsideset.as_mut(), point);
        let mut set = qh.facets[facet].outsideset.take();
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut set, point);
        qh.facets[facet].outsideset = set;
        qh.facets[facet].furthestdist = bestdist; // #if !qh_COMPUTEfurthest
    }
    qh.facets[facet].notfurthest = false;
}

/// `qh_furthestnext(qh)` (poly2_r.c): moves the facet with the furthest outside point to qh.facet_next ('Q9').
pub fn qh_furthestnext(qh: &mut QhT) {
    let mut bestfacet = 0;
    let mut bestdist = -REAL_MAX;
    let mut facet = qh.facet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        if qh.facets[facet].outsideset.is_some() {
            let dist = qh.facets[facet].furthestdist; // #if !qh_COMPUTEfurthest
            if dist > bestdist {
                bestfacet = facet;
                bestdist = dist;
            }
        }
        facet = qh.facets[facet].next;
    }
    if bestfacet != 0 {
        crate::poly_r::qh_removefacet(qh, bestfacet);
        let mut next = qh.facet_next;
        crate::poly2_r::qh_prependfacet(qh, bestfacet, &mut next);
        qh.facet_next = next;
    }
}

/// `qh_nextfurthest(qh, visible)` (libqhull_r.c): the next point to add (removed from its facet's outside set) and
/// its facet, from qh.facet_next on (skipping empty outside sets, and coplanar ones of a narrow hull); 'Qr' picks a
/// random outside point, 'Q7' the last facet's; None when no outside point is left.
pub fn qh_nextfurthest(qh: &mut QhT, coords: &[RealT]) -> Option<(usize, FacetId)> {
    use crate::qset_r::{qh_setdelnth, qh_setdellast, qh_setfree, qh_setlast, qh_setsize};
    let mut loopcount = 0;
    loop {
        let mut facet = qh.facet_next;
        if facet == qh.facet_tail {
            return None;
        }
        let lc = loopcount;
        loopcount += 1;
        if facet == 0 || lc > qh.num_facets {
            panic!("qhull internal error (qh_nextfurthest): null facet or infinite loop detected for qh.facet_next facet_tail");
        }
        if qh.facets[facet].outsideset.is_none() {
            qh.facet_next = qh.facets[facet].next;
            continue;
        }
        let size = qh.facets[facet].outsideset.as_ref().expect("outsideset").returnsize();
        if size == 0 {
            let mut set = qh.facets[facet].outsideset.take();
            qh_setfree(&mut qh.qhmem, &mut set);
            qh.facet_next = qh.facets[facet].next;
            continue;
        }
        if qh.NARROWhull {
            if qh.facets[facet].notfurthest {
                qh_furthestout(qh, coords, facet);
            }
            let _furthest = qh_setlast(qh.facets[facet].outsideset.as_ref());
            let dist = qh.facets[facet].furthestdist; // #if !qh_COMPUTEfurthest
            if dist < qh.MINoutside {
                // remainder of outside set is coplanar for qh_outcoplanar
                qh.facet_next = qh.facets[facet].next;
                continue;
            }
        }
        if !qh.RANDOMoutside && !qh.VIRTUALmemory {
            if qh.PICKfurthest {
                qh_furthestnext(qh); // qh.facet_list
                facet = qh.facet_next;
            }
            let p = qh_setdellast(qh.facets[facet].outsideset.as_mut());
            return Some((p - 1, facet));
        }
        if qh.RANDOMoutside {
            let mut outcoplanar = 0;
            if qh.NARROWhull {
                let mut f = qh.facet_list;
                while f != 0 && qh.facets[f].next != 0 {
                    if f == qh.facet_next {
                        break;
                    }
                    if qh.facets[f].outsideset.is_some() {
                        outcoplanar += qh_setsize(qh.facets[f].outsideset.as_ref());
                    }
                    f = qh.facets[f].next;
                }
            }
            let mut randr = crate::random_r::qh_rand(qh) as RealT;
            randr /= crate::random_r::QH_RANDOMMAX + 1.0;
            randr = ((qh.num_outside - outcoplanar) as RealT * randr).floor();
            let mut idx = randr as i32;
            let mut f = qh.facet_next;
            while f != 0 && qh.facets[f].next != 0 {
                if qh.facets[f].outsideset.is_some() {
                    let size = qh.facets[f].outsideset.as_ref().expect("outsideset").returnsize();
                    if size == 0 {
                        let mut set = qh.facets[f].outsideset.take();
                        qh_setfree(&mut qh.qhmem, &mut set);
                    } else if size > idx {
                        let p = qh_setdelnth(qh.facets[f].outsideset.as_mut().expect("outsideset"), idx);
                        return Some((p - 1, f));
                    } else {
                        idx -= size;
                    }
                }
                f = qh.facets[f].next;
            }
            panic!("qhull internal error (qh_nextfurthest): num_outside {} is too low by at least {}, or a random real {randr} >= 1.0", qh.num_outside, idx + 1);
        } else {
            // VIRTUALmemory
            let facet = qh.facets[qh.facet_tail].previous;
            let furthest = qh_setdellast(qh.facets[facet].outsideset.as_mut());
            if furthest == 0 {
                if qh.facets[facet].outsideset.is_some() {
                    let mut set = qh.facets[facet].outsideset.take();
                    qh_setfree(&mut qh.qhmem, &mut set);
                }
                crate::poly_r::qh_removefacet(qh, facet);
                let mut list = qh.facet_list;
                crate::poly2_r::qh_prependfacet(qh, facet, &mut list);
                qh.facet_list = list;
                continue;
            }
            return Some((furthest - 1, facet));
        }
    }
}

/// `qh_findhorizon(qh, point, facet, goodvisible, goodhorizon)` (libqhull_r.c): the facets visible from the point
/// (starting at facet, each moved to the end of qh.facet_list as qh.visible_list), the horizon facets (coplanar ones
/// marked, raising qh.max_outside / max_vertex with merging); returns (goodvisible, goodhorizon). An empty horizon or
/// a coplanar horizon may restart qhull with joggle; an empty horizon otherwise ends it.
pub fn qh_findhorizon(qh: &mut QhT, coords: &[RealT], point: usize, facet: FacetId) -> Result<(i32, i32), QhRestart> {
    use crate::geom_r::{maximize_, minimize_};
    let mut numhorizon = 0;
    let (mut goodvisible, mut goodhorizon) = (0, 0);
    // zinc_(Ztotvisible);
    crate::poly_r::qh_removefacet(qh, facet); // visible_list at end of qh->facet_list
    crate::poly_r::qh_appendfacet(qh, facet);
    qh.num_visible = 1;
    if qh.facets[facet].good {
        goodvisible += 1;
    }
    qh.visible_list = facet;
    qh.facets[facet].visible = true;
    qh.facets[facet].f = 0; // f.replace= NULL
    qh.visit_id = qh.visit_id.wrapping_add(1);
    // FORALLvisible_facets
    let mut visible = qh.visible_list;
    while visible != 0 && qh.facets[visible].visible {
        if qh.facets[visible].tricoplanar && !qh.TRInormals {
            panic!("qhull internal error (qh_findhorizon): does not work for tricoplanar facets.  Use option 'Q11'");
        }
        if crate::qset_r::qh_setsize(qh.facets[visible].neighbors.as_ref()) == 0 {
            panic!("qhull internal error (qh_findhorizon): visible facet f{} does not have neighbors", qh.facets[visible].id);
        }
        qh.facets[visible].visitid = qh.visit_id;
        for neighbor in qh.facets[visible].neighbors.clone().map(|s| s.elements()).unwrap_or_default() {
            if qh.facets[neighbor].visitid == qh.visit_id {
                continue;
            }
            qh.facets[neighbor].visitid = qh.visit_id;
            // zzinc_(Znumvisibility);
            let dist = crate::geom_r::qh_distplane(qh, coords, point, neighbor);
            if dist > qh.MINvisible {
                crate::poly_r::qh_removefacet(qh, neighbor); // append to end of qh->visible_list
                crate::poly_r::qh_appendfacet(qh, neighbor);
                qh.facets[neighbor].visible = true;
                qh.facets[neighbor].f = 0;
                qh.num_visible += 1;
                if qh.facets[neighbor].good {
                    goodvisible += 1;
                }
            } else {
                if dist >= -qh.MAXcoplanar {
                    qh.facets[neighbor].coplanarhorizon = true;
                    qh_joggle_restart(qh, "coplanar horizon")?;
                    if qh.MERGING {
                        if dist > 0.0 {
                            maximize_(&mut qh.max_outside, dist);
                            maximize_(&mut qh.max_vertex, dist);
                            maximize_(&mut qh.facets[neighbor].maxoutside, dist); // #if qh_MAXoutside
                        } else {
                            minimize_(&mut qh.min_vertex, dist); // due to merge later
                        }
                    }
                } else {
                    qh.facets[neighbor].coplanarhorizon = false;
                }
                numhorizon += 1;
                if qh.facets[neighbor].good {
                    goodhorizon += 1;
                }
            }
        }
        visible = qh.facets[visible].next;
    }
    if numhorizon == 0 {
        qh_joggle_restart(qh, "empty horizon")?;
        panic!("qhull topology error (qh_findhorizon): empty horizon for p{}.  It was above all facets.", crate::poly2_r::qh_pointid(qh, Some(point)));
    }
    Ok((goodvisible, goodhorizon))
}

/// `qh_partitionvisible(qh, allpoints, numoutside)` (libqhull_r.c): repartitions the outside points of the visible
/// facets onto their replacements (qh_getreplacement, else qh.newfacet_list), their coplanar points with 'Qc' / 'Qi' /
/// near-inside, and the points of deleted vertices; returns the number of outside points moved. With 'Qm', raises
/// qh.MINoutside to qh.max_vertex first.
pub fn qh_partitionvisible(qh: &mut QhT, coords: &[RealT], allpoints: bool) -> Result<i32, QhRestart> {
    let mut numoutside = 0;
    if qh.ONLYmax {
        let mv = qh.max_vertex;
        crate::geom_r::maximize_(&mut qh.MINoutside, mv);
    }
    let mut visible = qh.visible_list;
    while visible != 0 && qh.facets[visible].visible {
        let next = qh.facets[visible].next;
        if qh.facets[visible].outsideset.is_none() && qh.facets[visible].coplanarset.is_none() {
            visible = next;
            continue;
        }
        let mut newfacet = crate::poly_r::qh_getreplacement(qh, visible);
        if newfacet == 0 {
            newfacet = qh.newfacet_list;
        }
        if qh.facets[newfacet].next == 0 {
            panic!("qhull topology error (qh_partitionvisible): all new facets deleted as\n       degenerate facets. Can not continue.");
        }
        if let Some(os) = qh.facets[visible].outsideset.clone() {
            let size = crate::qset_r::qh_setsize(Some(&os));
            numoutside += size;
            qh.num_outside -= size;
            for point in os.elements() {
                qh_partitionpoint(qh, coords, point - 1, newfacet)?;
            }
        }
        if let Some(cs) = qh.facets[visible].coplanarset.clone() {
            if (qh.KEEPcoplanar as i32 + qh.KEEPinside as i32 + qh.KEEPnearinside as i32) != 0 {
                for point in cs.elements() {
                    if allpoints {
                        // not used
                        qh_partitionpoint(qh, coords, point - 1, newfacet)?;
                    } else {
                        let allnew = qh.findbestnew;
                        qh_partitioncoplanar(qh, coords, point - 1, newfacet, None, allnew)?;
                    }
                }
            }
        }
        visible = next;
    }
    let delsize = crate::qset_r::qh_setsize(qh.del_vertices.as_ref());
    if delsize > 0 {
        for vertex in qh.del_vertices.clone().map(|s| s.elements()).unwrap_or_default() {
            if let Some(point) = qh.vertices[vertex].point {
                if !qh.vertices[vertex].partitioned {
                    if qh.newfacet_list == 0 || qh.newfacet_list == qh.facet_tail {
                        panic!("qhull internal error (qh_partitionvisible): all new facets deleted or none defined.  Can not partition deleted v{}.", qh.vertices[vertex].id);
                    }
                    let nl = qh.newfacet_list;
                    if allpoints {
                        // not used
                        qh_partitionpoint(qh, coords, point, nl)?;
                    } else {
                        qh_partitioncoplanar(qh, coords, point, nl, None, true)?; // search all new facets
                    }
                    qh.vertices[vertex].partitioned = true;
                }
            }
        }
    }
    Ok(numoutside)
}
