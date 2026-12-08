//! mcut's include/mcut/mcut.h, as far as MeshBoolean.cpp's mcut namespace uses it: the handle and
//! scalar typedefs and the enumerations whose values it passes or reads. The `mc*` entry points
//! themselves (mcut.cpp) are not ported yet: `mcDispatch` runs the whole kernel.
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
