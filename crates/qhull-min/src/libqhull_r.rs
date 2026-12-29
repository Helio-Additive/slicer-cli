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
    /// `build_cnt`: number of calls to qh_initbuild
    pub build_cnt: i32,
    /// `mergereport`: Ztotmerge at last report
    pub mergereport: i32,
    /// `REPORTfreq2`: tracemerging reporting frequency
    pub REPORTfreq2: i32,
    /// `AVOIDold`: true 'Q4' if avoid old->new merges
    pub AVOIDold: bool,
    /// `TRACEmerge`: merge to trace, 0 for none ('TMn')
    pub TRACEmerge: i32,
    /// `MERGEindependent`: true if merging independent sets of coplanar facets. 'Q2' disables
    pub MERGEindependent: bool,
    /// `MERGEvertices`: true if merging redundant vertices, 'Q3' disables or qh.hull_dim > qh_DIMmergeVertex
    pub MERGEvertices: bool,
    /// Not in qhT: the number of `qsort` calls on 7 or more merges or vertices with equal keys. qhull's comparators
    /// never return 0, so the C library orders such ties (macOS and glibc differently); the port's insertion sort
    /// agrees with macOS's qsort below 7 elements only. A diagnostic for tests; it changes nothing.
    pub qsort_ties: i32,
    /// `hasTriangulation`: true if triangulation created by qh_triangulate
    pub hasTriangulation: bool,
    /// `isRenameVertex`: true during qh_merge_pinchedvertices, disables duplicate ridge vertices in qh_checkfacet
    pub isRenameVertex: bool,
    /// `MERGEpinched`: true 'Q14' if merging pinched vertices due to dupridge
    pub MERGEpinched: bool,
    /// `DROPdim`: drops dim 'GDn' for 4-d -> 3-d output
    pub DROPdim: i32,
    /// `SPLITthresholds`: true if upper_/lower_threshold defines a region else qh.GOODthresholds
    pub SPLITthresholds: bool,
    /// `TESTvneighbors`: true 'Qv' if test vertex neighbors at end
    pub TESTvneighbors: bool,
    /// `QHULLfinished`: True after qhull() is finished
    pub QHULLfinished: bool,
    /// `DOcheckmax`: true if calling qh_check_maxout (!qh.SKIPcheckmax && qh.MERGING)
    pub DOcheckmax: bool,
    /// `TRIangulate`: true 'Qt' if triangulate non-simplicial facets
    pub TRIangulate: bool,
    /// `GETarea`: true 'Fa', 'FA', 'FS', 'PAn', 'PFn' if compute facet area/Voronoi volume in io_r.c
    pub GETarea: bool,
    /// `KEEParea`: 'PAn' number of largest facets to keep
    pub KEEParea: i32,
    /// `KEEPmerge`: 'PMn' number of facets to keep with most merges
    pub KEEPmerge: i32,
    /// `KEEPminArea`: 'PFn' minimum facet area to keep
    pub KEEPminArea: RealT,
    /// `PRINTgood`: true 'Pg' if printing good facets
    pub PRINTgood: bool,
    /// `num_good`: number of good facets (after findgood_all or findgood)
    pub num_good: i32,
    /// `totarea`: 'FA' total facet area computed by qh_getarea, hasAreaVolume
    pub totarea: RealT,
    /// `totvol`: 'FA' total volume computed by qh_getarea, hasAreaVolume
    pub totvol: RealT,
    /// `hasAreaVolume`: true if totarea, totvol was defined by qh_getarea
    pub hasAreaVolume: bool,
    /// `AREAfactor`: 1/(hull_dim-1)! for converting det's to area
    pub AREAfactor: RealT,
    /// `last_errcode`: last error exit code from qh_errexit, reset in quick_qhull
    pub last_errcode: i32,
    /// `TRACElastrun`: qh.TRACElevel applies to last qh.RERUN
    pub TRACElastrun: i32,
    /// `qhull_optionsiz`: size of qhull_options at qh_build_withrestart
    pub qhull_optionsiz: usize,
    /// `input_points`: the original coordinates of qh.first_point's points when 'QJ' joggles a copy (C keeps a
    /// pointer to the input and mallocs the copy; the port keeps the copy in the caller's coordinates)
    pub input_points: Option<Vec<RealT>>,
    /// `last_low`: qh_scalelast parameters for qh_setdelaunay
    pub last_low: RealT,
    /// `last_high`
    pub last_high: RealT,
    /// `last_newhigh`
    pub last_newhigh: RealT,
    /// `GOODvertex`: 1+n, good facet if vertex for point n, -n if not ('QVn')
    pub GOODvertex: i32,
    /// `GOODpoint`: 1+n for good facet if visible to point n, -n for not visible ('QGn')
    pub GOODpoint: i32,
    /// `GOODthreshold`: true if qh.lower_threshold/upper_threshold defined ('Pd' / 'PD')
    pub GOODthreshold: bool,
    /// `STOPadd`: 'TAn' 1+n for stop after adding n vertices
    pub STOPadd: i32,
    /// `REPORTfreq`: 'TFn' buildtracing reports every n facets
    pub REPORTfreq: i32,
    /// `lastreport`: last qh.facet_id reported by qh_buildtracing
    pub lastreport: u32,
    /// `retry_addpoint`: number of retries of qh_addpoint due to merging pinched vertices
    pub retry_addpoint: i32,
    /// `VORONOI`: true 'v' if computing Voronoi diagram, also sets qh.DELAUNAY
    pub VORONOI: bool,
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
    /// `NOpremerge`: true 'Q0' if no defaults for C-0 or Qx
    pub NOpremerge: bool,
    /// `HALFspace`: true 'Hn,n,n' if halfspace intersection
    pub HALFspace: bool,
    /// `PROJECTinput`: number of projected dimensions 'bn:0Bn:0'
    pub PROJECTinput: i32,
    /// `PROJECTdelaunay`: true if DELAUNAY, no readpoints() and need projectinput() for Delaunay in qh_init_B
    pub PROJECTdelaunay: bool,
    /// `SCALEinput`: true 'Qbk' if scaling input
    pub SCALEinput: bool,
    /// `ROTATErandom`: 'QRn' n<-1 random seed, n==-1 time is seed, n==0 random rotation by time, n>0 rotate input
    pub ROTATErandom: i32,
    /// `SKIPcheckmax`: true 'Q5' if skip qh_check_maxout, qh_check_points may fail
    pub SKIPcheckmax: bool,
    /// `NOnearinside`: true 'Q8' if ignore near-inside points when partitioning, qh_check_points may fail
    pub NOnearinside: bool,
    /// `ALLOWwarning`: true 'Qw' if allow option warnings
    pub ALLOWwarning: bool,
    /// `ALLOWshort`: true 'Qa' allow input with fewer or more points than coordinates
    pub ALLOWshort: bool,
    /// `TESTpoints`: 'QTn' num of test points after qh.num_points.  Test points always coplanar.
    pub TESTpoints: i32,
    /// `qhull_command[256]`: command line that invoked this program
    pub qhull_command: String,
    /// `rbox_command[256]`: command line that produced the input points
    pub rbox_command: String,
    /// `qhull[sizeof("qhull")]`: "qhull" for checking ownership while debugging
    pub qhull: String,
    /// `PRINTneighbors`: true 'PG' if print neighbors of good facets
    pub PRINTneighbors: bool,
    /// `PRINTtransparent`: true 'Gt' if print transparent outer ridges
    pub PRINTtransparent: bool,
    /// `PRINTdim`: print dimension for Geomview output
    pub PRINTdim: i32,
    /// `PRINTcoplanar`: true 'Gp' if print coplanar points
    pub PRINTcoplanar: bool,
    /// `PRINTspheres`: true 'Gv' if print vertices as spheres
    pub PRINTspheres: bool,
    /// `PRINTcentrums`: true 'Gc' if printing centrums
    pub PRINTcentrums: bool,
    /// `PRINTdots`: true 'Ga' if printing all points as dots
    pub PRINTdots: bool,
    /// `PRINTridges`: true 'Gr' if print ridges
    pub PRINTridges: bool,
    /// `PRINTnoplanes`: true 'Gn' if printing no planes
    pub PRINTnoplanes: bool,
    /// `DOintersections`: true 'Gh' if print hyperplane intersections
    pub DOintersections: bool,
    /// `center_size`: size in bytes for Voronoi centers
    pub center_size: i32,
    /// `run_id`: non-zero, random identifier for this instance of qhull
    pub run_id: i32,
    /// `outside_err`: application's epsilon for coplanar points
    pub outside_err: RealT,
    /// `PRINTradius`: radius for printing as spheres and points
    pub PRINTradius: RealT,
    /// `POINTSmalloc`: true if qh.first_point/num_points allocated
    pub POINTSmalloc: bool,
    /// `ISqhullQh`: Set by Qhull.cpp on initialization
    pub ISqhullQh: bool,
    /// `lastcpu`: last value of clock() reported by qh_buildtracing (not compared)
    pub lastcpu: RealT,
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
/// `qh_ASvoronoi` (libqhull_r.h 133): f.center is the Voronoi center
pub const QH_ASVORONOI: i32 = 1;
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
    /// `mergeridge`: True if merge was due to a dupridge (qh_mark_dupridges)
    pub mergeridge: bool,
    /// `mergeridge2`: True if merge was due to a dupridge, and facet is the second facet of the pair
    pub mergeridge2: bool,
    /// `cycledone`: True if mergecycle_all already done
    pub cycledone: bool,
    /// `isarea`: True if f.area is defined (its bits in f)
    pub isarea: bool,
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
    /// `mergevertex2`: True if merged into this vertex by a MRGvertices merge that was dropped (qh_drop_mergevertex)
    pub mergevertex2: bool,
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
            build_cnt: 0,
            mergereport: 0,
            REPORTfreq2: 0,
            AVOIDold: false,
            TRACEmerge: 0,
            MERGEindependent: false,
            MERGEvertices: false,
            qsort_ties: 0,
            hasTriangulation: false,
            isRenameVertex: false,
            MERGEpinched: false,
            DROPdim: -1,
            SPLITthresholds: false,
            TESTvneighbors: false,
            QHULLfinished: false,
            DOcheckmax: false,
            TRIangulate: false,
            GETarea: false,
            KEEParea: 0,
            KEEPmerge: 0,
            KEEPminArea: REAL_MAX,
            PRINTgood: false,
            num_good: 0,
            totarea: 0.0,
            totvol: 0.0,
            hasAreaVolume: false,
            AREAfactor: 0.0,
            last_errcode: 0,
            TRACElastrun: 0,
            qhull_optionsiz: 0,
            input_points: None,
            last_low: REAL_MAX,
            last_high: REAL_MAX,
            last_newhigh: REAL_MAX,
            GOODvertex: 0,
            GOODpoint: 0,
            GOODthreshold: false,
            STOPadd: 0,
            REPORTfreq: 0,
            lastreport: 0,
            retry_addpoint: 0,
            VORONOI: false,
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
            NOpremerge: false,
            HALFspace: false,
            PROJECTinput: 0,
            PROJECTdelaunay: false,
            SCALEinput: false,
            ROTATErandom: 0,
            SKIPcheckmax: false,
            NOnearinside: false,
            ALLOWwarning: false,
            ALLOWshort: false,
            TESTpoints: 0,
            qhull_command: String::new(),
            rbox_command: String::new(),
            qhull: String::new(),
            PRINTneighbors: false,
            PRINTtransparent: false,
            PRINTdim: 0,
            PRINTcoplanar: false,
            PRINTspheres: false,
            PRINTcentrums: false,
            PRINTdots: false,
            PRINTridges: false,
            PRINTnoplanes: false,
            DOintersections: false,
            center_size: 0,
            run_id: 0,
            outside_err: 0.0,
            PRINTradius: 0.0,
            POINTSmalloc: false,
            ISqhullQh: false,
            lastcpu: 0.0,
        }
    }
}

/// `qh_ERRnone` .. `qh_ERRdebug` (libqhull_r.h 199-210): the exit codes of qh_errexit.
pub const QH_ERRNONE: i32 = 0;
pub const QH_ERRINPUT: i32 = 1;
pub const QH_ERRSINGULAR: i32 = 2;
pub const QH_ERRPREC: i32 = 3;
pub const QH_ERRMEM: i32 = 4;
pub const QH_ERRQHULL: i32 = 5;
pub const QH_ERROTHER: i32 = 6;
pub const QH_ERRTOPOLOGY: i32 = 7;
pub const QH_ERRWIDE: i32 = 8;
pub const QH_ERRDEBUG: i32 = 9;

/// `qh_errexit(qh, exitcode, facet, ridge)` (user_r.c 213-253) as far as a caller sees it: the error is reported
/// (printed by qhull, not here), qh.last_errcode is set and qhull leaves through `longjmp(qh->errexit, exitcode)`.
/// Here the longjmp is the error value [`QhRestart`] with qh.last_errcode non-zero, which every caller returns
/// unchanged (qh_build_withrestart does not restart on it), up to the QH_TRY_ of `Qhull::runQhull`, which throws.
pub fn qh_errexit(qh: &mut QhT, exitcode: i32) -> QhRestart {
    qh.last_errcode = exitcode;
    QhRestart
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

/// `qh_buildcone_onlygood(qh, apex, goodhorizon)` (libqhull_r.c 460-490): with 'Qg', keeps the tentative cone only if
/// a new facet is good (qh_findgood) or qh.GOODclosest is set (else deletes it and the apex), then attaches it.
pub fn qh_buildcone_onlygood(qh: &mut QhT, coords: &[RealT], apex: VertexId, goodhorizon: i32) -> Result<bool, QhRestart> {
    crate::poly_r::qh_makenewplanes(qh, coords)?;
    let nl = qh.newfacet_list;
    if crate::poly2_r::qh_findgood(qh, coords, nl, goodhorizon) == 0 && qh.GOODclosest == 0 {
        let mut newfacet = qh.newfacet_list;
        while newfacet != 0 && qh.facets[newfacet].next != 0 {
            let nextfacet = qh.facets[newfacet].next;
            crate::poly_r::qh_delfacet(qh, newfacet);
            newfacet = nextfacet;
        }
        crate::poly2_r::qh_delvertex(qh, apex);
        crate::poly2_r::qh_resetlists(qh, false, true); // !good outside points dropped from hull
        return Ok(false);
    }
    crate::poly_r::qh_attachnewfacets(qh);
    crate::poly_r::qh_matchnewfacets(qh, coords)?; // ignore returned value.  qh_forcedmerges will merge dupridges if any
    crate::poly_r::qh_update_vertexneighbors_cone(qh);
    Ok(true)
}

/// `qh_buildcone_mergepinched(qh, apex, facet, retryfacet)` (libqhull_r.c 500-545): with 'Q14', when a dupridge of
/// the tentative cone would be wide, merges the pinched vertices instead (the cone and apex deleted; a coplanar apex
/// partitioned, else qh_all_vertexmerges) and returns (true, retry facet); else attaches the cone.
pub fn qh_buildcone_mergepinched(qh: &mut QhT, coords: &[RealT], apex: VertexId, facet: FacetId) -> Result<(bool, FacetId), QhRestart> {
    let mut retryfacet = 0;
    let maxdupdist = crate::poly_r::qh_matchnewfacets(qh, coords)?;
    if maxdupdist > crate::merge_r::QH_RATIOTRYPINCHED * qh.ONEmerge {
        // one or more dupridges with a wide merge
        crate::merge_r::qh_initmergesets(qh);
        let (found, iscoplanar) = crate::merge_r::qh_getpinchedmerges(qh, coords, apex, maxdupdist);
        if found {
            let mut newfacet = qh.newfacet_list;
            while newfacet != 0 && qh.facets[newfacet].next != 0 {
                let nextfacet = qh.facets[newfacet].next;
                crate::poly_r::qh_delfacet(qh, newfacet);
                newfacet = nextfacet;
            }
            let apexpoint = qh.vertices[apex].point.expect("point");
            let apexpointid = crate::poly2_r::qh_pointid(qh, Some(apexpoint));
            crate::poly2_r::qh_delvertex(qh, apex);
            crate::poly2_r::qh_resetlists(qh, false, true);
            if iscoplanar {
                qh.facets[facet].notfurthest = true;
                let allnew = qh.findbestnew;
                qh_partitioncoplanar(qh, coords, apexpoint, facet, None, allnew)?;
            } else {
                retryfacet = crate::merge_r::qh_all_vertexmerges(qh, coords, apexpointid, facet)?;
            }
            crate::merge_r::qh_freemergesets(qh); // errors if not empty
            return Ok((true, retryfacet));
        }
        // MRGridge are better than vertex merge, but may report an error
        crate::merge_r::qh_freemergesets(qh);
    }
    crate::poly_r::qh_attachnewfacets(qh);
    crate::poly_r::qh_makenewplanes(qh, coords)?;
    crate::poly_r::qh_update_vertexneighbors_cone(qh);
    Ok((false, retryfacet))
}

/// `qh_buildcone(qh, furthest, facet, goodhorizon, retryfacet)` (libqhull_r.c 401-445): the cone of new facets from
/// the visible facets to furthest (tentative with 'Q14' or 'Qg'); the apex, or 0 if 'Qg' found no good facet or
/// 'Q14' merged pinched vertices instead (with the retry facet).
pub fn qh_buildcone(qh: &mut QhT, coords: &[RealT], furthest: usize, facet: FacetId, goodhorizon: i32) -> Result<(VertexId, FacetId), QhRestart> {
    let mut retryfacet = 0;
    qh.first_newfacet = qh.facet_id;
    qh.NEWtentative = qh.MERGEpinched || qh.ONLYgood; // cleared by qh_attachnewfacets or qh_resetlists
    let apex = crate::poly2_r::qh_makenewfacets(qh, furthest); // attaches new facets if !qh.NEWtentative
    if qh.ONLYgood {
        // qh.MERGEpinched is false by QH6362
        if !qh_buildcone_onlygood(qh, coords, apex, goodhorizon)? {
            qh.facets[facet].notfurthest = true;
            return Ok((0, retryfacet));
        }
    } else if qh.MERGEpinched {
        let (merged, rf) = qh_buildcone_mergepinched(qh, coords, apex, facet)?;
        retryfacet = rf;
        if merged {
            return Ok((0, retryfacet));
        }
    } else {
        // qh_makenewfacets attached new facets to the horizon
        crate::poly_r::qh_matchnewfacets(qh, coords)?; // ignore returned value.  qh_forcedmerges will merge dupridges if any
        crate::poly_r::qh_makenewplanes(qh, coords)?;
        crate::poly_r::qh_update_vertexneighbors_cone(qh);
    }
    // Wnewbalance statistics
    Ok((apex, retryfacet))
}

/// `qh_buildtracing(qh, furthest, facet)` (libqhull_r.c 664-736): the state of the build's tracing: 'TPn' / 'TWn'
/// tracing levels, qh.lastreport for 'TFn', the visit counters reset before they overflow, and qh.furthest_id
/// (qh.RANDOMdist off meanwhile). The reports are printed only.
pub fn qh_buildtracing(qh: &mut QhT, furthest: Option<usize>, _facet: FacetId) {
    qh.old_randomdist = qh.RANDOMdist;
    qh.RANDOMdist = false;
    let Some(furthest) = furthest else {
        return; // the progress report (printed only); RANDOMdist stays off as in the C
    };
    let furthestid = crate::poly2_r::qh_pointid(qh, Some(furthest));
    if qh.TRACEpoint == furthestid {
        qh.IStracing = qh.TRACElevel;
        qh.qhmem.IStracing = qh.TRACElevel;
    } else if qh.TRACEpoint != QH_IDNONE && qh.TRACEdist < REAL_MAX / 2.0 {
        qh.IStracing = 0;
        qh.qhmem.IStracing = 0;
    }
    if qh.REPORTfreq != 0 && qh.facet_id - 1 > qh.lastreport + qh.REPORTfreq as u32 {
        qh.lastreport = qh.facet_id - 1;
        // report printed only (its qh_distplane does not change state with qh.RANDOMdist off)
    }
    if qh.visit_id > i32::MAX as u32 {
        if !crate::poly2_r::qh_checklists(qh, qh.facet_list) {
            panic!("qhull internal error: qh_checklists failed on reset of qh.visit_id {}", qh.visit_id);
        }
        qh.visit_id = 0;
        let mut f = qh.facet_list;
        while f != 0 && qh.facets[f].next != 0 {
            qh.facets[f].visitid = 0;
            f = qh.facets[f].next;
        }
    }
    if qh.vertex_visit > i32::MAX as u32 {
        if qh.visit_id != 0 && !crate::poly2_r::qh_checklists(qh, qh.facet_list) {
            panic!("qhull internal error: qh_checklists failed on reset of qh.vertex_visit {}", qh.vertex_visit);
        }
        qh.vertex_visit = 0;
        let mut v = qh.vertex_list;
        while v != 0 && qh.vertices[v].next != 0 {
            qh.vertices[v].visitid = 0;
            v = qh.vertices[v].next;
        }
    }
    qh.furthest_id = furthestid;
    qh.RANDOMdist = qh.old_randomdist;
}

/// `qh_addpoint(qh, furthest, facet, checkdist)` (libqhull_r.c 176-310): adds furthest to the hull: its horizon, the
/// cone of new facets (qh_buildcone), the premerge, the visible points repartitioned and the visible facets deleted,
/// then the pending vertex merges; false to stop ('TVn' / 'TCn'). With checkdist, a point no longer outside becomes
/// coplanar. A 'Q14' retry after merging pinched vertices recurses.
pub fn qh_addpoint(qh: &mut QhT, coords: &[RealT], furthest: usize, facet: FacetId, checkdist: bool) -> Result<bool, QhRestart> {
    let mut facet = facet;
    let mut isoutside = false;
    let mut numpart = 0;
    qh.maxoutdone = false;
    if crate::poly2_r::qh_pointid(qh, Some(furthest)) == QH_IDUNKNOWN {
        crate::qset_r::qh_setappend(&mut qh.qhmem, &mut qh.other_points, furthest + 1);
    }
    if facet == 0 {
        panic!("qhull internal error (qh_addpoint): NULL facet.  Need to call qh_findbestfacet first");
    }
    crate::geom2_r::qh_detmaxoutside(qh);
    if checkdist {
        let (f, mut dist) = crate::geom_r::qh_findbest(qh, coords, furthest, facet, false, false, false, Some(&mut isoutside), &mut numpart);
        facet = f;
        if !isoutside {
            qh.facets[facet].notfurthest = true; // last point of outsideset is no longer furthest
            let allnew = qh.findbestnew;
            qh_partitioncoplanar(qh, coords, furthest, facet, Some(&mut dist), allnew)?;
            return Ok(true);
        }
    }
    qh_buildtracing(qh, Some(furthest), facet);
    if qh.STOPpoint < 0 && qh.furthest_id == -qh.STOPpoint - 1 {
        qh.facets[facet].notfurthest = true;
        return Ok(false);
    }
    let (goodvisible, goodhorizon) = qh_findhorizon(qh, coords, furthest, facet)?;
    if qh.ONLYgood && qh.GOODclosest == 0 && goodvisible + goodhorizon == 0 {
        qh.facets[facet].notfurthest = true;
        // last point of outsideset is no longer furthest.  This is ok since all points of the outside are likely to be bad
        crate::poly2_r::qh_resetlists(qh, false, true);
        return Ok(true);
    }
    let (apex, replacefacet) = qh_buildcone(qh, coords, furthest, facet, goodhorizon)?;
    // qh.newfacet_list, visible_list, newvertex_list
    if apex == 0 {
        if qh.ONLYgood {
            return Ok(true); // ignore this furthest point, a good new facet was not found
        }
        if replacefacet != 0 {
            let r = qh.retry_addpoint;
            qh.retry_addpoint += 1;
            if r >= qh.num_vertices {
                panic!(
                    "qhull internal error (qh_addpoint): infinite loop ({} retries) of merging pinched vertices due to dupridge for point p{}, facet f{}, and {} vertices",
                    qh.retry_addpoint,
                    crate::poly2_r::qh_pointid(qh, Some(furthest)),
                    qh.facets[facet].id,
                    qh.num_vertices
                );
            }
            // retry qh_addpoint after resolving a dupridge via qh_merge_pinchedvertices
            return qh_addpoint(qh, coords, furthest, replacefacet, true);
        }
        qh.retry_addpoint = 0;
        return Ok(true); // ignore this furthest point, resolved a dupridge by making furthest a coplanar point
    }
    if qh.retry_addpoint != 0 {
        qh.retry_addpoint = 0; // Zretryadd statistics
    }
    let apexpointid = crate::poly2_r::qh_pointid(qh, qh.vertices[apex].point);
    qh.zprocessed += 1;
    if qh.STOPcone != 0 && qh.furthest_id == qh.STOPcone - 1 {
        qh.facets[facet].notfurthest = true;
        return Ok(false); // visible_list etc. still defined
    }
    qh.findbestnew = false;
    if qh.PREmerge || qh.MERGEexact {
        crate::merge_r::qh_initmergesets(qh);
        let (pc, pcos) = (qh.premerge_centrum, qh.premerge_cos);
        crate::merge_r::qh_premerge(qh, coords, apexpointid, pc, pcos)?;
        if crate::geom_r::qh_usefindbestnew(qh) {
            qh.findbestnew = true;
        } else {
            let mut newfacet = qh.newfacet_list;
            while newfacet != 0 && qh.facets[newfacet].next != 0 {
                if !qh.facets[newfacet].simplicial {
                    qh.findbestnew = true; // use qh_findbestnew instead of qh_findbest
                    break;
                }
                newfacet = qh.facets[newfacet].next;
            }
        }
    } else if qh.BESToutside {
        qh.findbestnew = true;
    }
    if qh.IStracing >= 4 {
        let vl = qh.visible_list;
        crate::poly2_r::qh_checkpolygon(qh, vl);
    }
    qh_partitionvisible(qh, coords, false)?;
    qh.findbestnew = false;
    qh.findbest_notsharp = false;
    // Zpbalance / Wpbalance statistics
    crate::poly_r::qh_deletevisible(qh);
    qh.NEWfacets = false;
    if qh.IStracing >= 4 {
        let fl = qh.facet_list;
        crate::poly2_r::qh_checkpolygon(qh, fl); // qh_printlists / qh_printfacetlist printed only
    } else if qh.CHECKfrequently {
        let fl = if qh.num_facets < 1000 { qh.facet_list } else { qh.newfacet_list };
        crate::poly2_r::qh_checkpolygon(qh, fl);
    }
    if qh.STOPpoint > 0 && qh.furthest_id == qh.STOPpoint - 1 && crate::qset_r::qh_setsize(qh.vertex_mergeset.as_ref()) > 0 {
        return Ok(false);
    }
    crate::poly2_r::qh_resetlists(qh, true, true);
    if qh.facet_mergeset.is_some() {
        // vertex merges occur after facet merges (qh_premerge) and qh_resetlists
        crate::merge_r::qh_all_vertexmerges(qh, coords, apexpointid, 0)?;
        crate::merge_r::qh_freemergesets(qh);
    }
    if qh.STOPpoint > 0 && qh.furthest_id == qh.STOPpoint - 1 {
        return Ok(false);
    }
    Ok(true)
}

/// `qh_buildhull(qh)` (libqhull_r.c 589-640): adds the furthest outside point of each facet in turn (qh_nextfurthest,
/// qh_addpoint) until none is left or a stop option ('TVn', 'TCn', 'TAn') ends the build; for a narrow hull moves the
/// remaining outside points to coplanar sets.
pub fn qh_buildhull(qh: &mut QhT, coords: &[RealT]) -> Result<(), QhRestart> {
    let mut facet = qh.facet_list;
    while facet != 0 && qh.facets[facet].next != 0 {
        if qh.facets[facet].visible || qh.facets[facet].newfacet {
            panic!("qhull internal error (qh_buildhull): visible or new facet f{} in facet list", qh.facets[facet].id);
        }
        facet = qh.facets[facet].next;
    }
    let mut vertex = qh.vertex_list;
    while vertex != 0 && qh.vertices[vertex].next != 0 {
        if qh.vertices[vertex].newfacet {
            panic!("qhull internal error (qh_buildhull): new vertex f{} in vertex list", qh.vertices[vertex].id);
        }
        let id = crate::poly2_r::qh_pointid(qh, qh.vertices[vertex].point);
        if (qh.STOPpoint > 0 && id == qh.STOPpoint - 1) || (qh.STOPpoint < 0 && id == -qh.STOPpoint - 1) || (qh.STOPcone > 0 && id == qh.STOPcone - 1) {
            return Ok(()); // stop point or cone in initial hull
        }
        vertex = qh.vertices[vertex].next;
    }
    qh.facet_next = qh.facet_list; // advance facet when processed
    let mut ended_with_none = false;
    loop {
        let Some((furthest, facet)) = qh_nextfurthest(qh, coords) else {
            ended_with_none = true;
            break;
        };
        qh.num_outside -= 1; // if ONLYmax, furthest may not be outside
        if qh.STOPadd > 0 && qh.num_vertices - qh.hull_dim - 1 >= qh.STOPadd - 1 {
            return Ok(()); // stop after adding n vertices
        }
        let onlymax = qh.ONLYmax;
        if !qh_addpoint(qh, coords, furthest, facet, onlymax)? {
            break;
        }
    }
    if qh.NARROWhull {
        // move points from outsideset to coplanarset
        crate::poly2_r::qh_outcoplanar(qh, coords)?;
    }
    if qh.num_outside != 0 && ended_with_none {
        panic!("qhull internal error (qh_buildhull): {} outside points were never processed.", qh.num_outside);
    }
    Ok(())
}

/// One build of qh_build_withrestart: qh_initbuild, qh_buildhull and, joggled without merging, qh_checkconvex; a
/// joggle restart (qh_joggle_restart) comes back as Err.
fn build_once(qh: &mut QhT, coords: &mut [RealT]) -> Result<(), QhRestart> {
    crate::poly2_r::qh_initbuild(qh, coords)?;
    qh_buildhull(qh, coords)?;
    if qh.JOGGLEmax < REAL_MAX / 2.0 && !qh.MERGING {
        let fl = qh.facet_list;
        crate::poly2_r::qh_checkconvex(qh, coords, fl, crate::poly2_r::QH_ALGORITHMFAULT)?;
    }
    Ok(())
}

/// `qh_build_withrestart(qh)` (libqhull_r.c 320-372): builds the hull, again on a joggle restart ('QJ', the setjmp of
/// qh.restartexit: here an Err from the build) or for each 'TRn' rerun, freeing the previous build (qh_freebuild) and
/// joggling the input each time; too many joggle attempts end qhull (a panic).
pub fn qh_build_withrestart(qh: &mut QhT, coords: &mut [RealT]) -> Result<(), QhRestart> {
    qh.ALLOWrestart = true;
    let mut restart = false;
    loop {
        if restart {
            // only from qh_joggle_restart()
            qh.last_errcode = 0; // qh_ERRnone
            qh.STOPcone = QH_IDUNKNOWN; // if break from joggle, prevents normal output
            for vertex in qh.del_vertices.as_ref().map(|s| s.elements()).unwrap_or_default() {
                if qh.vertices[vertex].point.is_some() && !qh.vertices[vertex].partitioned {
                    qh.vertices[vertex].partitioned = true; // avoid error in qh_freebuild -> qh_delvertex
                }
            }
        }
        if qh.RERUN == 0 && qh.JOGGLEmax < REAL_MAX / 2.0 {
            if qh.build_cnt > crate::geom2_r::QH_JOGGLEMAXRETRY {
                panic!("qhull input error: {} attempts to construct a convex hull with joggled input.  Increase joggle above 'QJ{}'", qh.build_cnt, qh.JOGGLEmax);
            }
            if qh.build_cnt != 0 && !restart {
                break;
            }
        } else if qh.build_cnt != 0 && qh.build_cnt >= qh.RERUN {
            break;
        }
        qh.STOPcone = 0;
        crate::global_r::qh_freebuild(qh, true); // first call is a nop
        qh.build_cnt += 1;
        if qh.qhull_optionsiz == 0 {
            qh.qhull_optionsiz = qh.qhull_options.len();
        } else {
            let siz = qh.qhull_optionsiz;
            qh.qhull_options.truncate(siz);
            qh.qhull_optionlen = crate::global_r::QH_OPTIONLINE; // starts a new line
        }
        let bc = qh.build_cnt;
        crate::global_r::qh_option(qh, "_run", Some(bc), None);
        if qh.build_cnt == qh.RERUN {
            qh.IStracing = qh.TRACElastrun; // duplicated from qh_initqhull_globals
            if qh.TRACEpoint != QH_IDNONE || qh.TRACEdist < REAL_MAX / 2.0 || qh.TRACEmerge != 0 {
                qh.TRACElevel = if qh.IStracing != 0 { qh.IStracing } else { 3 };
                qh.IStracing = 0;
            }
            qh.qhmem.IStracing = qh.IStracing;
        }
        if qh.JOGGLEmax < REAL_MAX / 2.0 {
            crate::geom2_r::qh_joggleinput(qh, coords);
        }
        match build_once(qh, coords) {
            Ok(()) => restart = false,
            // R1050: a qh_errexit leaves through qh.errexit, not qh.restartexit (qh.last_errcode set): no restart
            Err(e) if qh.last_errcode != crate::libqhull_r::QH_ERRNONE => {
                qh.ALLOWrestart = false;
                return Err(e);
            }
            Err(_) => restart = true,
        }
    }
    qh.ALLOWrestart = false;
    Ok(())
}

/// `qh_qhull(qh)` (libqhull_r.c 60-150): builds the hull (qh_build_withrestart for 'QJ' / 'TRn', else qh_initbuild and
/// qh_buildhull), then unless stopped early: the zero-centrum check, the post-merges ('Qx', above
/// qh_DIMreduceBuild, 'Qv', 'C' / 'A'), the pending vertex merges, qh_check_maxout and qh_nearcoplanar. The temporary
/// sets must be empty at the end (else a panic). Reports are printed only.
pub fn qh_qhull(qh: &mut QhT, coords: &mut [RealT]) -> Result<(), QhRestart> {
    // qh->hulltime= qh_CPUclock
    if qh.RERUN != 0 || qh.JOGGLEmax < REAL_MAX / 2.0 {
        qh_build_withrestart(qh, coords)?;
    } else {
        crate::poly2_r::qh_initbuild(qh, coords)?;
        qh_buildhull(qh, coords)?;
    }
    let coords: &[RealT] = coords;
    if qh.STOPadd == 0 && qh.STOPcone == 0 && qh.STOPpoint == 0 {
        if qh.ZEROall_ok && !qh.TESTvneighbors && qh.MERGEexact {
            crate::merge_r::qh_checkzero(qh, coords, true);
        }
        if qh.ZEROall_ok && !qh.TESTvneighbors && !qh.WAScoplanar {
            qh.DOcheckmax = false;
        } else {
            crate::merge_r::qh_initmergesets(qh);
            if qh.MERGEexact || (qh.hull_dim > crate::merge_r::QH_DIMREDUCEBUILD && qh.PREmerge) {
                let (pc, pcos, tv) = (qh.premerge_centrum, qh.premerge_cos, if qh.POSTmerge { false } else { qh.TESTvneighbors });
                crate::merge_r::qh_postmerge(qh, coords, "First post-merge", pc, pcos, tv)?; // calls qh_reducevertices
            } else if !qh.POSTmerge && qh.TESTvneighbors {
                let (pc, pcos) = (qh.premerge_centrum, qh.premerge_cos);
                crate::merge_r::qh_postmerge(qh, coords, "For testing vertex neighbors", pc, pcos, true)?; // calls qh_test_vneighbors
            }
            if qh.POSTmerge {
                let (pc, pcos, tv) = (qh.postmerge_centrum, qh.postmerge_cos, qh.TESTvneighbors);
                crate::merge_r::qh_postmerge(qh, coords, "For post-merging", pc, pcos, tv)?;
            }
            if qh.visible_list == qh.facet_list {
                // qh_postmerge was called
                qh.findbestnew = true;
                qh_partitionvisible(qh, coords, false)?;
                qh.findbestnew = false;
                crate::poly_r::qh_deletevisible(qh); // stops at first !f.visible
                crate::poly2_r::qh_resetlists(qh, false, true);
            }
            crate::merge_r::qh_all_vertexmerges(qh, coords, -1, 0)?;
            crate::merge_r::qh_freemergesets(qh);
        }
        if qh.TRACEpoint == QH_IDUNKNOWN && qh.TRACElevel > qh.IStracing {
            qh.IStracing = qh.TRACElevel; // start tracing (TP-1), message printed only
        }
        if qh.DOcheckmax {
            if qh.REPORTfreq != 0 {
                qh_buildtracing(qh, None, 0);
            }
            crate::poly2_r::qh_check_maxout(qh, coords)?;
        }
        if qh.KEEPnearinside && !qh.maxoutdone {
            crate::poly2_r::qh_nearcoplanar(qh, coords);
        }
    }
    if crate::qset_r::qh_setsize(qh.qhmem.tempstack.as_ref()) != 0 {
        panic!("qhull internal error (qh_qhull): temporary sets not empty({}) at end of Qhull", crate::qset_r::qh_setsize(qh.qhmem.tempstack.as_ref()));
    }
    // qh->hulltime= qh_CPUclock - qh->hulltime
    qh.QHULLfinished = true;
    Ok(())
}
