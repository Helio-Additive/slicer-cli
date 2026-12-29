//! mcut's include/mcut/mcut.h, as far as MeshBoolean.cpp's mcut namespace uses it: the handle and
//! scalar typedefs and the enumerations whose values it passes or reads; and mcut.cpp's `mc*`
//! entry points MeshBoolean.cpp calls (`mcCreateContext`, `mcDebugMessageCallback`,
//! `mcDebugMessageControl`, `mcDispatch` with `mcEnqueueDispatch`, `mcGetConnectedComponents`
//! with `mcEnqueueGetConnectedComponents`, `mcGetConnectedComponentData` with
//! `mcEnqueueGetConnectedComponentData`, `mcReleaseConnectedComponents`, `mcReleaseContext`) over
//! frontend.rs's `*_impl` functions. A C pointer is an `Option` (`None` is NULL); a `McVoid*`
//! buffer is a byte slice the queries copy native-endian values into.
//!
//! A C enumeration takes the smallest underlying type that holds its values: those with
//! `0xFFFFFFFF` and only non-negative values are `unsigned int`; `McResult`, which also has
//! negative values, is `long` (8 bytes on the engine's platforms).

/// mcut.h 75, `MC_NULL_HANDLE`
pub const MC_NULL_HANDLE: usize = 0;
/// mcut.h 81, `MC_UNDEFINED_VALUE`
pub const MC_UNDEFINED_VALUE: u32 = u32::MAX;

/// mcut.h 88, `McConnectedComponent` (an opaque handle: `struct McConnectedComponent_T*`)
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct McConnectedComponent(pub usize);
/// mcut.h 95, `McContext` (an opaque handle: `struct McContext_T*`)
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct McContext(pub usize);

/// mcut.h 102, `McEvent` (an opaque handle: `struct McEvent_T*`)
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct McEvent(pub usize);

/// mcut.h 132, `McFlags`
pub type McFlags = u32;
/// mcut.h 139, `McSize`
pub type McSize = usize;

/// mcut.h 189-195, `McResult`
pub type McResult = i64;
/// mcut.h 190
pub const MC_NO_ERROR: McResult = 0;
/// mcut.h 191
pub const MC_INVALID_OPERATION: McResult = -(1 << 1);
/// mcut.h 192
pub const MC_INVALID_VALUE: McResult = -(1 << 2);
/// mcut.h 193
pub const MC_OUT_OF_MEMORY: McResult = -(1 << 3);
/// mcut.h 194
pub const MC_RESULT_MAX_ENUM: McResult = 0xFFFF_FFFF;

/// mcut.h 203-209, `McConnectedComponentType`
pub type McConnectedComponentType = u32;
/// mcut.h 204
pub const MC_CONNECTED_COMPONENT_TYPE_FRAGMENT: McConnectedComponentType = 1 << 0;
/// mcut.h 205
pub const MC_CONNECTED_COMPONENT_TYPE_PATCH: McConnectedComponentType = 1 << 2;
/// mcut.h 206
pub const MC_CONNECTED_COMPONENT_TYPE_SEAM: McConnectedComponentType = 1 << 3;
/// mcut.h 207
pub const MC_CONNECTED_COMPONENT_TYPE_INPUT: McConnectedComponentType = 1 << 4;
/// mcut.h 208
pub const MC_CONNECTED_COMPONENT_TYPE_ALL: McConnectedComponentType = 0xFFFF_FFFF;

/// mcut.h 217-222, `McFragmentLocation`
pub type McFragmentLocation = u32;
/// mcut.h 218
pub const MC_FRAGMENT_LOCATION_ABOVE: McFragmentLocation = 1 << 0;
/// mcut.h 219
pub const MC_FRAGMENT_LOCATION_BELOW: McFragmentLocation = 1 << 1;
/// mcut.h 220
pub const MC_FRAGMENT_LOCATION_UNDEFINED: McFragmentLocation = 1 << 2;
/// mcut.h 221
pub const MC_FRAGMENT_LOCATION_ALL: McFragmentLocation = 0xFFFF_FFFF;

/// mcut.h 242-247, `McPatchLocation`
pub type McPatchLocation = u32;
/// mcut.h 243
pub const MC_PATCH_LOCATION_INSIDE: McPatchLocation = 1 << 0;
/// mcut.h 244
pub const MC_PATCH_LOCATION_OUTSIDE: McPatchLocation = 1 << 1;
/// mcut.h 245
pub const MC_PATCH_LOCATION_UNDEFINED: McPatchLocation = 1 << 2;
/// mcut.h 246
pub const MC_PATCH_LOCATION_ALL: McPatchLocation = 0xFFFF_FFFF;

/// mcut.h 280-303, `McConnectedComponentData` (unsigned: no negative value, the largest 1 << 20)
pub type McConnectedComponentData = u32;
/// mcut.h 282
pub const MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT: McConnectedComponentData = 1 << 1;
/// mcut.h 283
pub const MC_CONNECTED_COMPONENT_DATA_VERTEX_DOUBLE: McConnectedComponentData = 1 << 2;
/// mcut.h 284
pub const MC_CONNECTED_COMPONENT_DATA_DISPATCH_PERTURBATION_VECTOR: McConnectedComponentData = 1 << 4;
/// mcut.h 285
pub const MC_CONNECTED_COMPONENT_DATA_FACE: McConnectedComponentData = 1 << 5;
/// mcut.h 286
pub const MC_CONNECTED_COMPONENT_DATA_FACE_SIZE: McConnectedComponentData = 1 << 6;
/// mcut.h 288
pub const MC_CONNECTED_COMPONENT_DATA_EDGE: McConnectedComponentData = 1 << 8;
/// mcut.h 289
pub const MC_CONNECTED_COMPONENT_DATA_TYPE: McConnectedComponentData = 1 << 9;
/// mcut.h 290
pub const MC_CONNECTED_COMPONENT_DATA_FRAGMENT_LOCATION: McConnectedComponentData = 1 << 10;
/// mcut.h 291
pub const MC_CONNECTED_COMPONENT_DATA_PATCH_LOCATION: McConnectedComponentData = 1 << 11;
/// mcut.h 292
pub const MC_CONNECTED_COMPONENT_DATA_FRAGMENT_SEAL_TYPE: McConnectedComponentData = 1 << 12;
/// mcut.h 293
pub const MC_CONNECTED_COMPONENT_DATA_SEAM_VERTEX: McConnectedComponentData = 1 << 13;
/// mcut.h 294
pub const MC_CONNECTED_COMPONENT_DATA_ORIGIN: McConnectedComponentData = 1 << 14;
/// mcut.h 295
pub const MC_CONNECTED_COMPONENT_DATA_VERTEX_MAP: McConnectedComponentData = 1 << 15;
/// mcut.h 296
pub const MC_CONNECTED_COMPONENT_DATA_FACE_MAP: McConnectedComponentData = 1 << 16;
/// mcut.h 298
pub const MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE: McConnectedComponentData = 1 << 17;
/// mcut.h 299
pub const MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE: McConnectedComponentData = 1 << 18;
/// mcut.h 300
pub const MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION: McConnectedComponentData = 1 << 19;
/// mcut.h 301
pub const MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION_MAP: McConnectedComponentData = 1 << 20;

/// mcut.h 311-317, `McDebugSource`
pub type McDebugSource = u32;
/// mcut.h 312
pub const MC_DEBUG_SOURCE_API: McDebugSource = 1 << 0;
/// mcut.h 313
pub const MC_DEBUG_SOURCE_KERNEL: McDebugSource = 1 << 1;
/// mcut.h 314
pub const MC_DEBUG_SOURCE_FRONTEND: McDebugSource = 1 << 2;
/// mcut.h 315
pub const MC_DEBUG_SOURCE_IGNORE: McDebugSource = 1 << 3;
/// mcut.h 316
pub const MC_DEBUG_SOURCE_ALL: McDebugSource = 0xFFFF_FFFF;

/// mcut.h 325-331, `McDebugType`
pub type McDebugType = u32;
/// mcut.h 326
pub const MC_DEBUG_TYPE_ERROR: McDebugType = 1 << 0;
/// mcut.h 327
pub const MC_DEBUG_TYPE_DEPRECATED_BEHAVIOR: McDebugType = 1 << 1;
/// mcut.h 328
pub const MC_DEBUG_TYPE_OTHER: McDebugType = 1 << 2;
/// mcut.h 329
pub const MC_DEBUG_TYPE_IGNORE: McDebugType = 1 << 3;
/// mcut.h 330
pub const MC_DEBUG_TYPE_ALL: McDebugType = 0xFFFF_FFFF;

/// mcut.h 339-346, `McDebugSeverity`
pub type McDebugSeverity = u32;
/// mcut.h 340
pub const MC_DEBUG_SEVERITY_HIGH: McDebugSeverity = 1 << 0;
/// mcut.h 341
pub const MC_DEBUG_SEVERITY_MEDIUM: McDebugSeverity = 1 << 1;
/// mcut.h 342
pub const MC_DEBUG_SEVERITY_LOW: McDebugSeverity = 1 << 2;
/// mcut.h 343
pub const MC_DEBUG_SEVERITY_NOTIFICATION: McDebugSeverity = 1 << 3;
/// mcut.h 344 (the same value as NOTIFICATION)
pub const MC_DEBUG_SEVERITY_IGNORE: McDebugSeverity = 1 << 3;
/// mcut.h 345
pub const MC_DEBUG_SEVERITY_ALL: McDebugSeverity = 0xFFFF_FFFF;

/// mcut.h 354-358, `McContextCreationFlags`
pub type McContextCreationFlags = u32;
/// mcut.h 355
pub const MC_DEBUG: McContextCreationFlags = 1 << 0;
/// mcut.h 356
pub const MC_OUT_OF_ORDER_EXEC_MODE_ENABLE: McContextCreationFlags = 1 << 1;
/// mcut.h 357
pub const MC_PROFILING_ENABLE: McContextCreationFlags = 1 << 2;

/// mcut.h 366-427, `McDispatchFlags`
pub type McDispatchFlags = u32;
/// mcut.h 367
pub const MC_DISPATCH_VERTEX_ARRAY_FLOAT: McDispatchFlags = 1 << 0;
/// mcut.h 368
pub const MC_DISPATCH_VERTEX_ARRAY_DOUBLE: McDispatchFlags = 1 << 1;
/// mcut.h 369
pub const MC_DISPATCH_REQUIRE_THROUGH_CUTS: McDispatchFlags = 1 << 2;
/// mcut.h 370
pub const MC_DISPATCH_INCLUDE_VERTEX_MAP: McDispatchFlags = 1 << 3;
/// mcut.h 371
pub const MC_DISPATCH_INCLUDE_FACE_MAP: McDispatchFlags = 1 << 4;
/// mcut.h 373
pub const MC_DISPATCH_FILTER_FRAGMENT_LOCATION_ABOVE: McDispatchFlags = 1 << 5;
/// mcut.h 374
pub const MC_DISPATCH_FILTER_FRAGMENT_LOCATION_BELOW: McDispatchFlags = 1 << 6;
/// mcut.h 375
pub const MC_DISPATCH_FILTER_FRAGMENT_LOCATION_UNDEFINED: McDispatchFlags = 1 << 7;
/// mcut.h 377
pub const MC_DISPATCH_FILTER_FRAGMENT_SEALING_INSIDE: McDispatchFlags = 1 << 8;
/// mcut.h 378
pub const MC_DISPATCH_FILTER_FRAGMENT_SEALING_OUTSIDE: McDispatchFlags = 1 << 9;
/// mcut.h 380
pub const MC_DISPATCH_FILTER_FRAGMENT_SEALING_NONE: McDispatchFlags = 1 << 10;
/// mcut.h 382
pub const MC_DISPATCH_FILTER_PATCH_INSIDE: McDispatchFlags = 1 << 11;
/// mcut.h 383
pub const MC_DISPATCH_FILTER_PATCH_OUTSIDE: McDispatchFlags = 1 << 12;
/// mcut.h 385
pub const MC_DISPATCH_FILTER_SEAM_SRCMESH: McDispatchFlags = 1 << 13;
/// mcut.h 386
pub const MC_DISPATCH_FILTER_SEAM_CUTMESH: McDispatchFlags = 1 << 14;
/// mcut.h 388-397, `MC_DISPATCH_FILTER_ALL`: every filter flag above
pub const MC_DISPATCH_FILTER_ALL: McDispatchFlags = MC_DISPATCH_FILTER_FRAGMENT_LOCATION_ABOVE
    | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_BELOW
    | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_UNDEFINED
    | MC_DISPATCH_FILTER_FRAGMENT_SEALING_INSIDE
    | MC_DISPATCH_FILTER_FRAGMENT_SEALING_OUTSIDE
    | MC_DISPATCH_FILTER_FRAGMENT_SEALING_NONE
    | MC_DISPATCH_FILTER_PATCH_INSIDE
    | MC_DISPATCH_FILTER_PATCH_OUTSIDE
    | MC_DISPATCH_FILTER_SEAM_SRCMESH
    | MC_DISPATCH_FILTER_SEAM_CUTMESH;
/// mcut.h 425
pub const MC_DISPATCH_ENFORCE_GENERAL_POSITION: McDispatchFlags = 1 << 15;
/// mcut.h 426
pub const MC_DISPATCH_ENFORCE_GENERAL_POSITION_ABSOLUTE: McDispatchFlags = 1 << 16;

// =============================================================================================
// mcut.cpp: the entry points MeshBoolean.cpp calls
// =============================================================================================

use crate::frontend::{api_exception_t, dispatch_mesh_t, pfn_mcDebugOutput_CALLBACK};

/// `CATCH_POSSIBLE_EXCEPTIONS(per_thread_api_log_str)` around an `*_impl` call (frontend.h 57-77):
/// the exception's message and McResult
fn catch_possible_exceptions<T>(r: Result<T, api_exception_t>, per_thread_api_log_str: &mut String, return_value: &mut McResult) -> Option<T> {
    match r {
        Ok(v) => Some(v),
        Err(e) => {
            *per_thread_api_log_str = e.what().to_string();
            *return_value = e.result();
            None
        }
    }
}

/// the common tail of mcut.cpp's checked entry points: a message is printed to stderr and makes
/// MC_INVALID_VALUE of a call that has no status yet
fn report(function: &str, per_thread_api_log_str: &str, return_value: &mut McResult) {
    if !per_thread_api_log_str.is_empty() {
        eprintln!("{}(...) -> {}", function, per_thread_api_log_str);
        if *return_value == MC_NO_ERROR {
            // i.e. problem with basic local parameter checks
            *return_value = MC_INVALID_VALUE;
        }
    }
}

/// mcut.cpp 36-58, `mcCreateContext(pOutContext, contextFlags)`: a context without helper
/// threads
#[allow(non_snake_case)]
pub fn mcCreateContext(p_out_context: Option<&mut McContext>, context_flags: McFlags) -> McResult {
    let mut return_value = MC_NO_ERROR;
    let per_thread_api_log_str;
    match p_out_context {
        None => {
            per_thread_api_log_str = "context ptr undef (NULL)".to_string();
            return_value = MC_INVALID_VALUE;
        }
        Some(p) => {
            // no helper threads
            crate::frontend::create_context_impl(p, context_flags, 0);
            per_thread_api_log_str = String::new();
        }
    }
    if return_value != MC_NO_ERROR {
        eprintln!("mcCreateContext(...) -> {}", per_thread_api_log_str);
    }
    return_value
}

/// mcut.cpp 82-108, `mcDebugMessageCallback(context, cb, userParam)`
#[allow(non_snake_case)]
pub fn mcDebugMessageCallback(p_context: McContext, cb: Option<pfn_mcDebugOutput_CALLBACK>, user_param: usize) -> McResult {
    let mut return_value = MC_NO_ERROR;
    let mut per_thread_api_log_str = String::new();
    if p_context.0 == MC_NULL_HANDLE {
        per_thread_api_log_str = "context ptr (param0) undef (NULL)".into();
    } else if cb.is_none() {
        per_thread_api_log_str = "callback function ptr (param1) undef (NULL)".into();
    } else {
        let r = crate::frontend::debug_message_callback_impl(p_context, cb.expect("checked"), user_param);
        catch_possible_exceptions(r, &mut per_thread_api_log_str, &mut return_value);
    }
    report("mcDebugMessageCallback", &per_thread_api_log_str, &mut return_value);
    return_value
}

/// mcut.cpp 110-147, `mcGetDebugMessageLog(context, count, bufSize, sources, types, severities,
/// lengths, messageLog, numFetched)`: the parameter checks, then `get_debug_message_log_impl`
/// (`None` is a null pointer)
#[allow(non_snake_case, clippy::too_many_arguments)]
pub fn mcGetDebugMessageLog(
    context: McContext,
    count: u32,
    buf_size: McSize,
    sources: Option<&mut [McDebugSource]>,
    types: Option<&mut [McDebugType]>,
    severities: Option<&mut [McDebugSeverity]>,
    lengths: Option<&mut [McSize]>,
    message_log: Option<&mut [u8]>,
    num_fetched: Option<&mut u32>,
) -> McResult {
    let mut return_value = MC_NO_ERROR;
    let mut per_thread_api_log_str = String::new();
    if context.0 == MC_NULL_HANDLE {
        per_thread_api_log_str = "context ptr (param0) undef (NULL)".into();
    } else if count == 0 {
        per_thread_api_log_str = "count must be > 0".into();
    } else if buf_size == 0 {
        per_thread_api_log_str = "bufSize must be > 0".into();
    } else if let Some(num_fetched) = num_fetched {
        let r = crate::frontend::get_debug_message_log_impl(context, count, buf_size, sources, types, severities, lengths, message_log, num_fetched);
        catch_possible_exceptions(r, &mut per_thread_api_log_str, &mut return_value);
    } else {
        per_thread_api_log_str = "numFetched  undef (NULL)".into();
    }
    report("mcGetDebugMessageLog", &per_thread_api_log_str, &mut return_value);
    return_value
}

/// mcut.cpp 149-190, `mcDebugMessageControl(context, source, type, severity, enabled)` (the
/// source check names MC_DEBUG_SOURCE_ALL twice and not MC_DEBUG_SOURCE_API: as the library)
#[allow(non_snake_case)]
pub fn mcDebugMessageControl(p_context: McContext, source: McDebugSource, type_: McDebugType, severity: McDebugSeverity, enabled: bool) -> McResult {
    let mut return_value = MC_NO_ERROR;
    let mut per_thread_api_log_str = String::new();
    if p_context.0 == MC_NULL_HANDLE {
        per_thread_api_log_str = "context ptr (param0) undef (NULL)".into();
    } else if !(source == MC_DEBUG_SOURCE_ALL || source == MC_DEBUG_SOURCE_KERNEL || source == MC_DEBUG_SOURCE_ALL) {
        per_thread_api_log_str = "debug source val (param1) invalid".into();
    } else if !(type_ == MC_DEBUG_TYPE_ALL || type_ == MC_DEBUG_TYPE_DEPRECATED_BEHAVIOR || type_ == MC_DEBUG_TYPE_ERROR || type_ == MC_DEBUG_TYPE_OTHER) {
        per_thread_api_log_str = "debug type val (param2) invalid".into();
    } else if !(severity == MC_DEBUG_SEVERITY_HIGH
        || severity == MC_DEBUG_SEVERITY_MEDIUM
        || severity == MC_DEBUG_SEVERITY_LOW
        || severity == MC_DEBUG_SEVERITY_NOTIFICATION
        || severity == MC_DEBUG_SEVERITY_ALL)
    {
        per_thread_api_log_str = "debug severity val (param3) invalid".into();
    } else {
        let r = crate::frontend::debug_message_control_impl(p_context, source, type_, severity, enabled);
        catch_possible_exceptions(r, &mut per_thread_api_log_str, &mut return_value);
    }
    report("mcDebugMessageControl", &per_thread_api_log_str, &mut return_value);
    return_value
}

/// mcut.cpp 430-523, `mcEnqueueDispatch(context, flags, src..., cut..., numEventsInWaitlist,
/// pEventWaitList, pEvent)` with an empty wait list (MeshBoolean.cpp's only use, through
/// `mcDispatch`): the parameter checks, then `dispatch_impl`
#[allow(non_snake_case)]
pub fn mcEnqueueDispatch(context: McContext, dispatch_flags: McFlags, src: &dispatch_mesh_t, cut: &dispatch_mesh_t, p_event: Option<&mut McEvent>) -> McResult {
    let mut return_value = MC_NO_ERROR;
    let mut per_thread_api_log_str = String::new();
    if context.0 == MC_NULL_HANDLE {
        per_thread_api_log_str = "context ptr (param0) undef (NULL)".into();
    } else if dispatch_flags == 0 {
        per_thread_api_log_str = "dispatch flags unspecified".into();
    } else if (dispatch_flags & MC_DISPATCH_REQUIRE_THROUGH_CUTS) != 0 && (dispatch_flags & MC_DISPATCH_FILTER_FRAGMENT_LOCATION_UNDEFINED) != 0 {
        // The user states that she does not want a partial cut but yet also states that she
        // wants to keep fragments with partial cuts. These two options are mutually exclusive!
        per_thread_api_log_str = "use of mutually-exclusive flags: MC_DISPATCH_REQUIRE_THROUGH_CUTS & MC_DISPATCH_FILTER_FRAGMENT_LOCATION_UNDEFINED".into();
    } else if (dispatch_flags & MC_DISPATCH_VERTEX_ARRAY_FLOAT) == 0 && (dispatch_flags & MC_DISPATCH_VERTEX_ARRAY_DOUBLE) == 0 {
        per_thread_api_log_str = "dispatch vertex aray type unspecified".into();
    } else if src.p_mesh_vertices.is_none() {
        per_thread_api_log_str = "source-mesh vertex-position array ptr undef (NULL)".into();
    } else if src.num_mesh_vertices < 3 {
        per_thread_api_log_str = "invalid source-mesh vertex count".into();
    } else if src.p_mesh_face_indices.is_none() {
        per_thread_api_log_str = "source-mesh face-index array ptr undef (NULL)".into();
    } else if src.num_mesh_faces < 1 {
        per_thread_api_log_str = "invalid source-mesh vertex count".into();
    } else if cut.p_mesh_vertices.is_none() {
        per_thread_api_log_str = "cut-mesh vertex-position array ptr undef (NULL)".into();
    } else if cut.num_mesh_vertices < 3 {
        per_thread_api_log_str = "invalid cut-mesh vertex count".into();
    } else if cut.p_mesh_face_indices.is_none() {
        per_thread_api_log_str = "cut-mesh face-index array ptr undef (NULL)".into();
    } else if cut.num_mesh_faces < 1 {
        per_thread_api_log_str = "invalid cut-mesh vertex count".into();
    } else if p_event.is_none() {
        per_thread_api_log_str = "invalid event ptr (zero)".into();
    } else {
        let r = crate::frontend::dispatch_impl(context, dispatch_flags, src, cut);
        if let Some(ev) = catch_possible_exceptions(r, &mut per_thread_api_log_str, &mut return_value) {
            *p_event.expect("checked") = ev;
        }
    }
    report("mcEnqueueDispatch", &per_thread_api_log_str, &mut return_value);
    return_value
}

/// mcut.cpp 525-574, `mcDispatch(context, flags, src..., cut...)`: `mcEnqueueDispatch`, then the
/// event waited on (its failure is the result) and released
#[allow(non_snake_case)]
pub fn mcDispatch(context: McContext, dispatch_flags: McFlags, src: &dispatch_mesh_t, cut: &dispatch_mesh_t) -> McResult {
    let mut event = McEvent(MC_NULL_HANDLE);
    let mut return_value = mcEnqueueDispatch(context, dispatch_flags, src, cut, Some(&mut event));
    if return_value == MC_NO_ERROR {
        // API parameter checks are fine
        if event.0 != MC_NULL_HANDLE {
            // event must exist to wait on and query
            let mut waitliststatus = MC_NO_ERROR;
            let _ = crate::frontend::wait_for_events_impl(&[event], &mut waitliststatus); // block until event of mcEnqueueDispatch is completed!
            if waitliststatus != MC_NO_ERROR {
                return_value = waitliststatus;
            }
            let _ = crate::frontend::release_events_impl(&[event]); // destroy
        }
    }
    return_value
}

/// mcut.cpp 659-703, `mcEnqueueGetConnectedComponents(context, type, numEntries, pConnComps,
/// numConnComps, 0, nullptr, pEvent)`
#[allow(non_snake_case)]
pub fn mcEnqueueGetConnectedComponents(
    context: McContext,
    connected_component_type: McConnectedComponentType,
    num_entries: u32,
    p_conn_comps: Option<&mut [McConnectedComponent]>,
    num_conn_comps: Option<&mut u32>,
    p_event: Option<&mut McEvent>,
) -> McResult {
    let mut return_value = MC_NO_ERROR;
    let mut per_thread_api_log_str = String::new();
    if context.0 == MC_NULL_HANDLE {
        per_thread_api_log_str = "context ptr (param0) undef (NULL)".into();
    } else if connected_component_type == 0 {
        per_thread_api_log_str = "invalid type-parameter (param1) (0)".into();
    } else if num_conn_comps.is_none() && p_conn_comps.is_none() {
        per_thread_api_log_str = "output parameters undef (param3 & param4)".into();
    } else if p_event.is_none() {
        per_thread_api_log_str = "invalid event ptr (zero)".into();
    } else {
        let r = crate::frontend::get_connected_components_impl(context, connected_component_type, num_entries, p_conn_comps, num_conn_comps);
        if let Some(ev) = catch_possible_exceptions(r, &mut per_thread_api_log_str, &mut return_value) {
            *p_event.expect("checked") = ev;
        }
    }
    report("mcEnqueueGetConnectedComponents", &per_thread_api_log_str, &mut return_value);
    return_value
}

/// mcut.cpp 705-726, `mcGetConnectedComponents(context, type, numEntries, pConnComps,
/// numConnComps)`: the enqueued query, its event waited on and released (even when the
/// parameter checks failed, if an event was made)
#[allow(non_snake_case)]
pub fn mcGetConnectedComponents(
    context: McContext,
    connected_component_type: McConnectedComponentType,
    num_entries: u32,
    p_conn_comps: Option<&mut [McConnectedComponent]>,
    num_conn_comps: Option<&mut u32>,
) -> McResult {
    let mut event = McEvent(MC_NULL_HANDLE);
    let mut return_value = mcEnqueueGetConnectedComponents(context, connected_component_type, num_entries, p_conn_comps, num_conn_comps, Some(&mut event));
    if event.0 != MC_NULL_HANDLE {
        // event must exist to wait on and query
        let mut waitliststatus = MC_NO_ERROR;
        let _ = crate::frontend::wait_for_events_impl(&[event], &mut waitliststatus);
        if waitliststatus != MC_NO_ERROR {
            return_value = waitliststatus;
        }
        let _ = crate::frontend::release_events_impl(&[event]); // destroy
    }
    return_value
}

/// mcut.cpp 728-775, `mcEnqueueGetConnectedComponentData(context, cc, queryFlags, bytes, pMem,
/// pNumBytes, 0, nullptr, pEvent)` (a null context is reported but the checks go on with the
/// component, as the library's two separate `if`s)
#[allow(non_snake_case)]
pub fn mcEnqueueGetConnectedComponentData(
    context: McContext,
    conn_comp_id: McConnectedComponent,
    query_flags: McFlags,
    bytes: McSize,
    p_mem: Option<&mut [u8]>,
    p_num_bytes: Option<&mut McSize>,
    p_event: Option<&mut McEvent>,
) -> McResult {
    let mut return_value = MC_NO_ERROR;
    let mut per_thread_api_log_str = String::new();
    if context.0 == MC_NULL_HANDLE {
        per_thread_api_log_str = "context ptr (param0) undef (NULL)".into();
    }
    if conn_comp_id.0 == MC_NULL_HANDLE {
        per_thread_api_log_str = "connected component ptr (param1) undef (NULL)".into();
    } else if query_flags == 0 {
        per_thread_api_log_str = "flags (param1) undef (0)".into();
    } else if bytes != 0 && p_mem.is_none() {
        per_thread_api_log_str = "null parameter (param3 & param4)".into();
    } else if p_event.is_none() {
        per_thread_api_log_str = "invalid event ptr (zero)".into();
    } else {
        let r = crate::frontend::get_connected_component_data_impl(context, conn_comp_id, query_flags, bytes, p_mem, p_num_bytes);
        if let Some(ev) = catch_possible_exceptions(r, &mut per_thread_api_log_str, &mut return_value) {
            *p_event.expect("checked") = ev;
        }
    }
    report("mcEnqueueGetConnectedComponentData", &per_thread_api_log_str, &mut return_value);
    return_value
}

/// mcut.cpp 777-800, `mcGetConnectedComponentData(context, cc, queryFlags, bytes, pMem,
/// pNumBytes)`: the enqueued query, its event waited on and released
#[allow(non_snake_case)]
pub fn mcGetConnectedComponentData(context: McContext, conn_comp_id: McConnectedComponent, query_flags: McFlags, bytes: McSize, p_mem: Option<&mut [u8]>, p_num_bytes: Option<&mut McSize>) -> McResult {
    let mut event = McEvent(MC_NULL_HANDLE);
    let mut return_value = mcEnqueueGetConnectedComponentData(context, conn_comp_id, query_flags, bytes, p_mem, p_num_bytes, Some(&mut event));
    if event.0 != MC_NULL_HANDLE {
        // event must exist to wait on and query
        let mut waitliststatus = MC_NO_ERROR;
        let _ = crate::frontend::wait_for_events_impl(&[event], &mut waitliststatus);
        if waitliststatus != MC_NO_ERROR {
            return_value = waitliststatus;
        }
        let _ = crate::frontend::release_events_impl(&[event]); // destroy
    }
    return_value
}

/// mcut.cpp 833-865, `mcReleaseConnectedComponents(context, numConnComps, pConnComps)`
#[allow(non_snake_case)]
pub fn mcReleaseConnectedComponents(context: McContext, num_conn_comps: u32, p_conn_comps: Option<&[McConnectedComponent]>) -> McResult {
    let mut return_value = MC_NO_ERROR;
    let mut per_thread_api_log_str = String::new();
    if context.0 == MC_NULL_HANDLE {
        per_thread_api_log_str = "context ptr (param0) undef (NULL)".into();
    } else if num_conn_comps > 0 && p_conn_comps.is_none() {
        per_thread_api_log_str = "invalid pointer to connected components".into();
    } else if num_conn_comps == 0 && p_conn_comps.is_some() {
        per_thread_api_log_str = "number of connected components not set".into();
    } else {
        let r = crate::frontend::release_connected_components_impl(context, num_conn_comps, p_conn_comps);
        catch_possible_exceptions(r, &mut per_thread_api_log_str, &mut return_value);
    }
    report("mcReleaseConnectedComponents", &per_thread_api_log_str, &mut return_value);
    return_value
}

/// mcut.cpp 867-890, `mcReleaseContext(context)`
#[allow(non_snake_case)]
pub fn mcReleaseContext(context: McContext) -> McResult {
    let mut return_value = MC_NO_ERROR;
    let mut per_thread_api_log_str = String::new();
    if context.0 == MC_NULL_HANDLE {
        per_thread_api_log_str = "context ptr (param0) undef (NULL)".into();
    } else {
        let r = crate::frontend::release_context_impl(context);
        catch_possible_exceptions(r, &mut per_thread_api_log_str, &mut return_value);
    }
    report("mcReleaseContext", &per_thread_api_log_str, &mut return_value);
    return_value
}
