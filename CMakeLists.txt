cmake_minimum_required(VERSION 3.13)
project(slicer_cli VERSION 1.0.0)

# Standalone CLI build of libslic3r — fully self-contained.
#
# Source tree layout:
#
#   Primary source (read-only reference — do not edit):
#     references/BambuStudio/src/libslic3r/
#
#   Override/patch layer (files here shadow the reference 1-for-1):
#     libslic3r/bambustudio/libslic3r/
#
#   To replace a reference file, create a file at the same relative path
#   inside the override layer.  It will be compiled instead of the reference
#   file, and its directory will take priority in #include resolution.
#   Files with no override are compiled directly from the reference tree.
#
#   Bundled sub-libraries — compiled directly from the BambuStudio reference tree:
#     references/BambuStudio/src/admesh/
#     references/BambuStudio/src/clipper/
#     references/BambuStudio/src/clipper2/
#     references/BambuStudio/src/miniz/
#     references/BambuStudio/src/glu-libtess/
#     references/BambuStudio/src/semver/
#     references/BambuStudio/src/libnest2d/
#     references/BambuStudio/src/mcut/
#     references/BambuStudio/src/boost/         — Boost.Nowide
#
#   Bundled sub-libraries — kept under the VENDOR override layer (patched):
#     libslic3r/bambustudio/libigl/             — 4 source files patched to replace
#                                                    removed Eigen::DynamicSparseMatrix API
#                                                    (cat/diag/slice/slice_into).
#                                                    Full tree required: the override works
#                                                    via search-path anchoring — angle-bracket
#                                                    includes like <igl/copyleft/cgal/...>
#                                                    must resolve to VENDOR first so that all
#                                                    subsequent relative ../../ includes stay
#                                                    anchored to the patched tree.
#
# External deps come from system packages (Homebrew / apt).

if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# MSVC needs _USE_MATH_DEFINES to expose M_PI etc. from <math.h>/<cmath>;
# NOMINMAX prevents <windows.h> min/max macros from clashing with std::min/max.
if(MSVC)
  add_compile_definitions(_USE_MATH_DEFINES NOMINMAX)
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(APPLE)
  set(CMAKE_OSX_DEPLOYMENT_TARGET "10.15" CACHE STRING "" FORCE)
endif()

# BambuStudio was developed on x86/macOS where `char` is signed by default.
# On Linux ARM64 (and some other platforms) `char` is unsigned, which breaks
# enums with `: char` underlying type that use negative sentinels like `-1`
# (e.g. BuildVolume::Type::Invalid).  Force signed char globally to match the
# upstream's assumptions without touching any reference source files.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang" AND NOT APPLE)
  add_compile_options(-fsigned-char)
endif()

# Allow old cmake_minimum_required() inside vendored sub-libraries
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

# ─── Paths ──────────────────────────────────────────────────────────────────

# Bundled sub-libraries live here (admesh, clipper, boost/nowide, etc.)
# get_filename_component ABSOLUTE resolves the ".." so that paths returned by
# file(GLOB_RECURSE) — which are always normalized — match the strings we
# construct for list(REMOVE_ITEM) and EXISTS checks.
# ─── Engine selection (bambu | orca) ────────────────────────────────────────
# The CLI driver (src/main.cpp) compiles against ONE engine's libslic3r at a time:
#   -DENGINE=bambu  (default)  → references/BambuStudio  + libslic3r/bambustudio
#   -DENGINE=orca              → references/OrcaSlicer    + libslic3r/orcaslicer
# Both are PrusaSlicer forks sharing the same public API (Model, Print, etc.).
# Differences captured below:
#   * ENGINE_ROOT — submodule root.  REF_SRC = ENGINE_ROOT/src.
#   * SUBLIB_DIR  — where the bundled sub-libraries live:
#                     BambuStudio: src/        (admesh, clipper, …)
#                     OrcaSlicer:  deps_src/   (admesh, clipper, …)
#   * ENGINE_BAMBU / ENGINE_ORCA compile define → gates the divergent front-end
#     blocks in the front end (preset/staging resolution, toolchanger normalizations).
set(ENGINE "bambu" CACHE STRING "Slicing engine source: bambu (BambuStudio), orca (OrcaSlicer) or snapmaker (Snapmaker Orca)")
set_property(CACHE ENGINE PROPERTY STRINGS bambu orca snapmaker)
set(ENGINE_EXTRA_LIBS "")   # engine-specific extra link libraries (populated below)

if(ENGINE STREQUAL "orca")
  get_filename_component(ENGINE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/references/OrcaSlicer"   ABSOLUTE)
  get_filename_component(VENDOR      "${CMAKE_CURRENT_SOURCE_DIR}/libslic3r/orcaslicer"    ABSOLUTE)
  set(SUBLIB_DIR "${ENGINE_ROOT}/deps_src")   # Orca bundles sub-libs under deps_src/
  add_compile_definitions(ENGINE_ORCA)
  # OrcaSlicer 2.5 reads constexpr constants inside lambdas that do not capture
  # them (FillRectilinear.cpp 2416, GCodeProcessor.cpp 7548 at f92a7c0). MSVC
  # under /std:c++17 refuses that (C3493) unless it parses lambdas the standard
  # way; OrcaSlicer's own CMakeLists.txt (391-405 at f92a7c0) sets the same
  # option. cl.exe only warns about an unknown /Zc: option, so the version is
  # checked here as upstream does.
  if(MSVC AND NOT CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    if(MSVC_VERSION LESS 1928)
      message(FATAL_ERROR "OrcaSlicer v2.5.4 needs Visual Studio 2019 16.8 (MSVC 19.28) or newer; found MSVC ${MSVC_VERSION}.")
    endif()
    add_compile_options(/Zc:lambda)
  endif()
  # MeshRepair.cpp, new in OrcaSlicer 2.5, has more sections than the default
  # object format holds (C1128 with the Ninja generator). OrcaSlicer's own
  # CMakeLists.txt sets /bigobj for every target (406-407 at f92a7c0).
  if(MSVC)
    add_compile_options(/bigobj)
  endif()
  message(STATUS "ENGINE = orca (OrcaSlicer)")
elseif(ENGINE STREQUAL "bambu")
  get_filename_component(ENGINE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/references/BambuStudio"  ABSOLUTE)
  get_filename_component(VENDOR      "${CMAKE_CURRENT_SOURCE_DIR}/libslic3r/bambustudio"   ABSOLUTE)
  set(SUBLIB_DIR "${ENGINE_ROOT}/src")        # BambuStudio bundles sub-libs under src/
  add_compile_definitions(ENGINE_BAMBU)
  message(STATUS "ENGINE = bambu (BambuStudio)")
elseif(ENGINE STREQUAL "snapmaker")
  get_filename_component(ENGINE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/references/SnapmakerOrca" ABSOLUTE)
  get_filename_component(VENDOR      "${CMAKE_CURRENT_SOURCE_DIR}/libslic3r/snapmaker"      ABSOLUTE)
  set(SUBLIB_DIR "${ENGINE_ROOT}/deps_src")   # OrcaSlicer branch: sub-libs under deps_src/
  # Snapmaker Orca is a Snapmaker fork of OrcaSlicer, so the OrcaSlicer driver
  # paths are the right ones; ENGINE_SNAPMAKER marks the OrcaSlicer-2.4 APIs the
  # fork does not have (see the ENGINE_SNAPMAKER guards in the front end).
  add_compile_definitions(ENGINE_ORCA ENGINE_SNAPMAKER)
  message(STATUS "ENGINE = snapmaker (Snapmaker Orca)")
else()
  message(FATAL_ERROR "Unknown ENGINE='${ENGINE}'. Use -DENGINE=bambu, -DENGINE=orca or -DENGINE=snapmaker")
endif()

# Snapmaker Orca's resources in the build tree, where every program looks for
# them as a package keeps them (resources/snapmaker beside the binary): from
# v2.4.2 its presets are in a submodule its own build mirrors into its source
# tree, which slicer-cli never writes (cmake/snapmaker_resources.cmake). Every
# engine's build makes it: all three programs read the Snapmaker printers for
# --engine-info.
execute_process(
  COMMAND "${CMAKE_COMMAND}" "-DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}/references/SnapmakerOrca"
          "-DDEST=${CMAKE_BINARY_DIR}/resources/snapmaker"
          -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/snapmaker_resources.cmake"
  RESULT_VARIABLE _snapmaker_resources_result)
if(NOT _snapmaker_resources_result STREQUAL "0")
  message(FATAL_ERROR "Snapmaker Orca resources could not be made in the build tree (${_snapmaker_resources_result})")
endif()

get_filename_component(REF_SRC "${ENGINE_ROOT}/src" ABSOLUTE)
if(ENGINE STREQUAL "orca")
  include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/pellet_engine.cmake")
  pellet_engine(PELLET_SRC "${REF_SRC}" "${CMAKE_CURRENT_SOURCE_DIR}/libslic3r/orcaslicer-pellet")
else()
  set(PELLET_SRC "${REF_SRC}")
endif()

# Primary source: exact engine reference files (do not edit these)
set(LIBSLIC3R_REF_DIR "${PELLET_SRC}/libslic3r")

# Override/patch layer: place files here to shadow the reference 1-for-1
set(LIBSLIC3R_DIR "${VENDOR}/libslic3r")

# libigl tree.  BambuStudio ships a patched copy under the VENDOR override layer
# (4 files patched for removed Eigen::DynamicSparseMatrix APIs); OrcaSlicer ships
# its own under deps_src/libigl.  Prefer the override copy when present, else the
# engine's bundled copy.
if(EXISTS "${VENDOR}/libigl/CMakeLists.txt")
  set(LIBIGL_DIR "${VENDOR}/libigl")
elseif(EXISTS "${SUBLIB_DIR}/libigl/CMakeLists.txt")
  set(LIBIGL_DIR "${SUBLIB_DIR}/libigl")
else()
  set(LIBIGL_DIR "${REF_SRC}/libigl")
endif()

if(NOT EXISTS "${LIBSLIC3R_REF_DIR}")
  message(FATAL_ERROR
        "Reference libslic3r not found at ${LIBSLIC3R_REF_DIR}\n"
        "Ensure the ${ENGINE} submodule is initialised under ${ENGINE_ROOT}")
endif()

message(STATUS "============================================")
message(STATUS "slicer_cli")
message(STATUS "  reference:  ${LIBSLIC3R_REF_DIR}")
message(STATUS "  override:   ${LIBSLIC3R_DIR}")
message(STATUS "  vendor:     ${VENDOR}")
message(STATUS "============================================")

# ─── Override-aware file resolver ───────────────────────────────────────────
# Resolve a path relative to the libslic3r root, preferring the override layer
# over the reference tree.  Usage:
#   libslic3r_src(MY_VAR "GCode/SomeFile.cpp")
function(libslic3r_src result rel_path)
  if(EXISTS "${LIBSLIC3R_DIR}/${rel_path}")
    set(${result} "${LIBSLIC3R_DIR}/${rel_path}" PARENT_SCOPE)
  else()
    set(${result} "${LIBSLIC3R_REF_DIR}/${rel_path}" PARENT_SCOPE)
  endif()
endfunction()

# ─── System dependencies ────────────────────────────────────────────────────
find_package(Threads REQUIRED)
find_package(TBB     REQUIRED)
if(ENGINE STREQUAL "snapmaker")
  # Snapmaker's release build takes its bundled Eigen 3.3.7 (its
  # CMakeLists.txt 650-658 at bac6fd5: static builds skip find_package and use
  # deps_src/eigen; its deps/ has no Eigen). Its libigl also needs that Eigen:
  # DynamicSparseMatrix is gone from Eigen 5.
  set(EIGEN3_INCLUDE_DIR "${SUBLIB_DIR}/eigen")
  set(EIGEN3_VERSION_STRING "3.3.7 (Snapmaker's bundled copy)")
else()
  find_package(Eigen3  REQUIRED)
endif()
find_package(PNG     REQUIRED)
find_package(ZLIB    REQUIRED)
find_package(EXPAT   REQUIRED)
find_package(OpenSSL REQUIRED)

set(Boost_NO_WARN_NEW_VERSIONS ON)
# boost_system is header-only since 1.69 — don't request it as a component.
# Try static first, fall back to shared.
set(Boost_USE_STATIC_LIBS ON)
find_package(Boost 1.73 QUIET COMPONENTS
    filesystem thread log log_setup regex atomic locale)
if(NOT Boost_FOUND)
  set(Boost_USE_STATIC_LIBS OFF)
  find_package(Boost 1.73 REQUIRED COMPONENTS
        filesystem thread log log_setup regex atomic locale)
endif()

# The component list above is satisfied by Ubuntu's Boost 1.74 as happily as by
# the version both vendored engines pin, so a build can silently link a Boost
# that neither engine ships (BambuStudio and OrcaSlicer both pin 1.84.0 in
# their deps/Boost/Boost.cmake). Callers that know the required version pass it
# and a mismatch stops the configure instead of producing a divergent binary.
if(DEFINED SLICER_CLI_REQUIRED_BOOST_VERSION AND SLICER_CLI_REQUIRED_BOOST_VERSION)
  set(_boost_found_version "${Boost_VERSION_STRING}")
  if(NOT _boost_found_version)
    set(_boost_found_version "${Boost_VERSION}")
  endif()
  if(NOT _boost_found_version VERSION_EQUAL "${SLICER_CLI_REQUIRED_BOOST_VERSION}")
    message(FATAL_ERROR
      "Boost ${_boost_found_version} found in ${Boost_INCLUDE_DIRS}, but "
      "SLICER_CLI_REQUIRED_BOOST_VERSION=${SLICER_CLI_REQUIRED_BOOST_VERSION} "
      "was required. Point BOOST_ROOT/CMAKE_PREFIX_PATH at the pinned Boost build "
      "(CI: the linux-boost job) or drop the requirement explicitly.")
  endif()
endif()

set(CGAL_DO_NOT_WARN_ABOUT_CMAKE_BUILD_TYPE ON CACHE BOOL "" FORCE)
# Snapmaker pins the same CGAL as BambuStudio: the v5.4 source archive with the
# same SHA-256 and a byte-identical 0001-clang19.patch (deps/CGAL at bac6fd5 and
# at BambuStudio's pin), so it takes Bambu's CGAL 5.4 package.
if(ENGINE STREQUAL "bambu" OR ENGINE STREQUAL "snapmaker")
  # install_deps.sh installs Bambu-patched CGAL 5.4 in one of these
  # project-managed prefixes. Prefer them over the system CGAL 6 package so
  # the documented `./install_deps.sh && cmake ..` flow needs no extra flag.
  if(DEFINED CGAL_DIR)
    find_package(CGAL 5.4 CONFIG REQUIRED)
  else()
    find_package(CGAL 5.4 CONFIG QUIET
      PATHS
        /opt/slicer-cli/cgal-5.4/lib/cmake/CGAL
        /opt/homebrew/Cellar/cgal@5/5.4/lib/cmake/CGAL
        /usr/local/Cellar/cgal@5/5.4/lib/cmake/CGAL
      NO_DEFAULT_PATH)
    if(NOT CGAL_FOUND AND ENGINE STREQUAL "snapmaker")
      message(FATAL_ERROR
        "Snapmaker Orca v2.4.3 requires the Bambu-patched CGAL 5.4 it pins. "
        "Run ENGINE=snapmaker ./install_deps.sh, or set CGAL_DIR to its project-managed package.")
    elseif(NOT CGAL_FOUND)
      message(FATAL_ERROR
        "BambuStudio v02.09.02.65 requires Bambu-patched CGAL 5.4. "
        "Run ./install_deps.sh, or set CGAL_DIR to its project-managed package.")
    endif()
  endif()
elseif(UNIX AND NOT APPLE)
  if(DEFINED CGAL_DIR)
    find_package(CGAL 6.2.1 CONFIG REQUIRED)
  else()
    find_package(CGAL 6.2.1 CONFIG QUIET
      PATHS
        /opt/slicer-cli/cgal-6.2.1/lib/cmake/CGAL
      NO_DEFAULT_PATH)
    if(NOT CGAL_FOUND)
      message(FATAL_ERROR
        "OrcaSlicer v2.5.4 requires the CGAL 6.2.1 it pins (deps/CGAL/CGAL.cmake at 74449c7). "
        "Run ./install_deps.sh, or set CGAL_DIR to its project-managed package.")
    endif()
  endif()
else()
  find_package(CGAL REQUIRED)
  # OrcaSlicer v2.5.2 includes CGAL/boost/graph/border.h, which CGAL has from
  # 6.2 on. Say so here; the compiler would only name the missing header.
  if(CGAL_VERSION VERSION_LESS "6.2")
    message(FATAL_ERROR
      "OrcaSlicer v2.5.4 needs CGAL 6.2 or newer (it pins 6.2.1); found ${CGAL_VERSION} at ${CGAL_DIR}. "
      "On Windows install it with --overlay-ports=ci/vcpkg-overlays-orca.")
  endif()
endif()

# imgproc: the OBJ colour clustering of --load-assemble-list
# (libslic3r ObjColorUtils, QuantKMeans::convert_color_space -> cv::cvtColor).
find_package(OpenCV REQUIRED core imgproc)
find_package(assimp REQUIRED)

include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/find_nlopt.cmake)
if(NLopt_FOUND)
  message(STATUS "NLopt found: ${NLopt_DIR}")
else()
  message(WARNING "NLopt not found — arrangement quality may be reduced")
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  # Each engine builds with the OpenCASCADE its own source pins: OrcaSlicer
  # v2.5.2 pins 8.0.1 (deps/OCCT/OCCT.cmake at f92a7c0), Bambu Studio and
  # Snapmaker Orca pin 7.6.0. install_deps.sh builds the one for ENGINE.
  if(ENGINE STREQUAL "orca")
    set(_slicer_cli_occt_version "8.0.1")
    set(_slicer_cli_occt_prefix "/opt/slicer-cli/occt-8.0")
  else()
    set(_slicer_cli_occt_version "7.6.0")
    set(_slicer_cli_occt_prefix "/opt/slicer-cli/occt-7.6")
  endif()
  if(NOT DEFINED OpenCASCADE_DIR OR OpenCASCADE_DIR STREQUAL "")
    set(OpenCASCADE_DIR "${_slicer_cli_occt_prefix}/lib/cmake/opencascade"
        CACHE PATH "Pinned Linux OpenCASCADE ${_slicer_cli_occt_version} package directory")
  endif()
  if(NOT EXISTS "${OpenCASCADE_DIR}/OpenCASCADEConfig.cmake")
    message(FATAL_ERROR
      "Pinned Linux OpenCASCADE ${_slicer_cli_occt_version} not found at ${OpenCASCADE_DIR}. "
      "Run ENGINE=${ENGINE} ./install_deps.sh before configuring.")
  endif()
  find_package(OpenCASCADE CONFIG REQUIRED
      PATHS "${OpenCASCADE_DIR}"
      NO_DEFAULT_PATH)
else()
  # macOS, OrcaSlicer: the 8.0.1 with OrcaSlicer's patch that
  # `ENGINE=orca ./install_deps.sh` builds. Windows takes it from the vcpkg
  # overlay port (ci/vcpkg-overlays-orca/opencascade).
  if(APPLE AND ENGINE STREQUAL "orca"
     AND (NOT DEFINED OpenCASCADE_DIR OR OpenCASCADE_DIR STREQUAL "")
     AND EXISTS "/opt/slicer-cli/occt-8.0/lib/cmake/opencascade/OpenCASCADEConfig.cmake")
    set(OpenCASCADE_DIR "/opt/slicer-cli/occt-8.0/lib/cmake/opencascade"
        CACHE PATH "Pinned OpenCASCADE 8.0.1 package directory")
  endif()
  # OpenCASCADE — Homebrew's keg is "opencascade" (macOS: the 7.9.3 that
  # install_deps.sh pins for Bambu Studio and Snapmaker Orca)
  find_package(OpenCASCADE QUIET)
  if(NOT OpenCASCADE_FOUND)
    find_package(OpenCASCADE QUIET PATHS
        /opt/homebrew/lib/cmake/opencascade
        /usr/local/lib/cmake/opencascade)
  endif()
endif()
if(NOT OpenCASCADE_FOUND)
  message(FATAL_ERROR "OpenCASCADE (OCCT) not found. macOS: ENGINE=${ENGINE} ./install_deps.sh. Windows: docs/building.md.")
endif()

# Qhull — cmake package ships as "Qhull" with targets like Qhull::qhullcpp
find_package(Qhull QUIET CONFIG)
if(NOT Qhull_FOUND)
  find_library(QHULL_CPP_LIB     qhullcpp)
  find_library(QHULL_STATIC_LIB  qhullstatic_r)
  find_path(QHULL_INCLUDE_DIR    libqhullcpp/Qhull.h)
  if(NOT QHULL_CPP_LIB OR NOT QHULL_STATIC_LIB)
    message(FATAL_ERROR "Qhull not found. Install: brew install qhull")
  endif()
endif()

# Cereal (header-only)
find_path(CEREAL_INCLUDE_DIR cereal/cereal.hpp
    HINTS /opt/homebrew/include /usr/local/include /usr/include)
if(NOT CEREAL_INCLUDE_DIR)
  message(FATAL_ERROR "Cereal not found. Install: brew install cereal")
endif()

# libnoise — required by FuzzySkin.cpp in both engines.
# CI passes the verified engine-specific install root explicitly so a stale
# /usr/local installation cannot satisfy the wrong engine.
set(SLICER_CLI_LIBNOISE_PREFIX "" CACHE PATH
    "Verified engine-specific libnoise installation prefix")
if(UNIX AND NOT APPLE)
  list(FIND CMAKE_PREFIX_PATH "/usr/local" _SLICER_CLI_HAS_USR_LOCAL)
  if (_SLICER_CLI_HAS_USR_LOCAL EQUAL -1)
    list(PREPEND CMAKE_PREFIX_PATH "/usr/local")
  endif()
endif()
if(SLICER_CLI_LIBNOISE_PREFIX)
  list(PREPEND CMAKE_PREFIX_PATH "${SLICER_CLI_LIBNOISE_PREFIX}")
endif()

list(APPEND CMAKE_MODULE_PATH "${REF_SRC}/../cmake/modules")
find_package(libnoise REQUIRED)

message(STATUS "============================================")
message(STATUS "  TBB:            ${TBB_VERSION}")
message(STATUS "  Boost:          ${Boost_VERSION}")
message(STATUS "  Eigen3:         ${EIGEN3_VERSION_STRING}")
message(STATUS "  CGAL:           ${CGAL_VERSION}")
message(STATUS "  OpenCV:         ${OpenCV_VERSION}")
message(STATUS "  OpenCASCADE:    ${OpenCASCADE_INSTALL_PREFIX}")
message(STATUS "  Cereal:         ${CEREAL_INCLUDE_DIR}")
message(STATUS "============================================")

# ─── Stub required by some BambuStudio sub-library CMakeLists ───────────────
function(encoding_check TARGET)
endfunction()

# ─── Version header ─────────────────────────────────────────────────────────
# Pull SLIC3R_VERSION, SLIC3R_APP_NAME, SLIC3R_APP_KEY from the submodule's
# version.inc so bumping the submodule auto-updates the version the CLI
# reports in its gcode headers.
include("${REF_SRC}/../version.inc")
set(SLIC3R_BUILD_ID         "standalone-cli")
set(SLIC3R_BUILD_TIME       "standalone-cli")
set(SLIC3R_COMPILE_VERSION  "standalone-cli")
set(BBL_RELEASE_TO_PUBLIC   1)
set(BBL_INTERNAL_TESTING    0)
# OrcaSlicer's libslic3r_version.h.in references @ORCA_CHECK_GCODE_PLACEHOLDERS@.
# Orca's own CMake sets it to 1 only in debug; left unset, configure_file would
# substitute an empty string → "#define ORCA_CHECK_GCODE_PLACEHOLDERS " → a
# "#if <empty>" preprocessor error in GCode.hpp. Disable it for the release CLI.
set(ORCA_CHECK_GCODE_PLACEHOLDERS 0)

# Use the override version template if present, otherwise fall back to reference.
if(EXISTS "${LIBSLIC3R_DIR}/libslic3r_version.h.in")
  set(_ver_in "${LIBSLIC3R_DIR}/libslic3r_version.h.in")
else()
  set(_ver_in "${LIBSLIC3R_REF_DIR}/libslic3r_version.h.in")
endif()
configure_file("${_ver_in}" "${CMAKE_CURRENT_BINARY_DIR}/libslic3r_version.h" @ONLY)

# ─── Global include directories ─────────────────────────────────────────────
# Listed in priority order — the first matching directory wins for #include.
#
#   1. VENDOR        → override layer: "libslic3r/..." overrides
#   2. VENDOR/libigl → patched libigl tree; must come before REF_SRC/libigl so that
#                      angle-bracket includes like <igl/copyleft/cgal/mesh_boolean.h>
#                      resolve to VENDOR first, anchoring all subsequent relative
#                      ../../ includes to the patched files (e.g. patched slice.cpp).
#   3. REF_SRC       → reference tree: "libslic3r/..." fallback + all other sub-lib headers
#   4. REF_SRC/libigl → fallback (VENDOR tree shadows all files actually used)
#
include_directories(
    "${VENDOR}"                   # override: "libslic3r/..." overrides
    "${LIBIGL_DIR}"               # libigl tree (patched copy for BBS, deps_src for Orca)
    "${PELLET_SRC}"                  # reference: "libslic3r/..." fallback + (BBS) sub-lib headers
    "${REF_SRC}"
    "${SUBLIB_DIR}"               # sub-lib roots (nanosvg/, etc.) — == REF_SRC for bambu
    "${SUBLIB_DIR}/nanosvg"       # nanosvg bare-include path: #include "nanosvg.h"
    "${CMAKE_CURRENT_BINARY_DIR}" # libslic3r_version.h
)

# Eigen — add the include path globally so sub-libraries (admesh, clipper, etc.)
# that use #include <Eigen/...> can find the headers without each needing to
# link against Eigen3::Eigen explicitly.
# FindEigen3 (module mode, Homebrew) sets EIGEN3_INCLUDE_DIR.
# Eigen3Config (config mode, vcpkg) sets Eigen3::Eigen target but may not set
# the legacy variable. Fall back to extracting from the target.
if(EIGEN3_INCLUDE_DIR)
  include_directories(SYSTEM "${EIGEN3_INCLUDE_DIR}")
elseif(TARGET Eigen3::Eigen)
  get_target_property(_eigen3_incs Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)
  if(_eigen3_incs)
    include_directories(SYSTEM ${_eigen3_incs})
  endif()
endif()

# On macOS, Homebrew Eigen may also live here (never for Snapmaker, which
# builds against its own bundled Eigen only).
if(NOT ENGINE STREQUAL "snapmaker" AND EXISTS /opt/homebrew/opt/eigen/include/eigen3)
  include_directories(SYSTEM /opt/homebrew/opt/eigen/include/eigen3)
endif()

# OpenCV — Homebrew nests headers under opencv4/
if(OpenCV_INCLUDE_DIRS)
  include_directories(SYSTEM ${OpenCV_INCLUDE_DIRS})
endif()
if(EXISTS /opt/homebrew/opt/opencv/include/opencv4)
  include_directories(SYSTEM /opt/homebrew/opt/opencv/include/opencv4)
endif()

# ─── Sub-libraries ──────────────────────────────────────────────────────────
#
# All sub-libraries are compiled directly from the BambuStudio reference tree.
# The VENDOR path is used only for the libslic3r override layer.
#
# Snapmaker's deps_src/admesh/CMakeLists.txt links a target named `eigen`
# (deps_src/admesh/CMakeLists.txt:22) that the engine's own deps_src/CMakeLists.txt
# provides over deps_src/eigen. We add only the sub-libraries we need, so that
# header-only target is provided here; no other engine links it.
if(ENGINE STREQUAL "snapmaker" AND NOT TARGET eigen AND EXISTS "${SUBLIB_DIR}/eigen")
  add_library(eigen INTERFACE)
  target_include_directories(eigen INTERFACE "${SUBLIB_DIR}/eigen")
endif()

option(SLICER_CLI_FUZZ_3MF "Instrument the engine and build the 3MF libFuzzer driver" OFF)
if(NOT MSVC AND CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$")
  add_compile_options(-fstack-protector-strong)
  if(NOT SLICER_CLI_FUZZ_3MF)
    add_compile_definitions("$<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>,$<CONFIG:MinSizeRel>>:_FORTIFY_SOURCE=2>")
  endif()
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_link_options(-Wl,-z,relro,-z,now)
  endif()
endif()

if(SLICER_CLI_FUZZ_3MF)
  if(MSVC OR NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    message(FATAL_ERROR "SLICER_CLI_FUZZ_3MF requires Clang with libFuzzer and AddressSanitizer")
  endif()
  add_compile_options(-fsanitize=fuzzer-no-link,address -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address)
endif()

add_subdirectory("${SUBLIB_DIR}/admesh"      "${CMAKE_CURRENT_BINARY_DIR}/admesh")
# OrcaSlicer 2.5 dropped the classic Clipper library (deps_src/clipper is gone at
# f92a7c0; the engine uses Clipper2 only). Bambu Studio and Snapmaker Orca still
# bundle it.
if(EXISTS "${SUBLIB_DIR}/clipper/CMakeLists.txt")
  add_subdirectory("${SUBLIB_DIR}/clipper"   "${CMAKE_CURRENT_BINARY_DIR}/clipper")
  set(SLICER_CLI_CLIPPER_LIB clipper)
else()
  set(SLICER_CLI_CLIPPER_LIB "")
endif()
# Snapmaker Orca carries no bundled Clipper2 (its OrcaSlicer base predates the
# engine's use of it); skip the sub-directory and the link item when absent.
if(EXISTS "${SUBLIB_DIR}/clipper2/CMakeLists.txt")
  add_subdirectory("${SUBLIB_DIR}/clipper2"  "${CMAKE_CURRENT_BINARY_DIR}/clipper2")
  # The bundled Clipper2 turns its own warnings into errors
  # (deps_src/clipper2/CMakeLists.txt:46-51 at f92a7c0). A newer compiler than the
  # engine's own CI then fails on a warning in engine code we do not edit.
  if(MSVC)
    target_compile_options(Clipper2 PRIVATE /WX-)
  else()
    target_compile_options(Clipper2 PRIVATE -Wno-error)
  endif()
  set(SLICER_CLI_CLIPPER2_LIB Clipper2)
else()
  set(SLICER_CLI_CLIPPER2_LIB "")
endif()
add_subdirectory("${SUBLIB_DIR}/miniz"       "${CMAKE_CURRENT_BINARY_DIR}/miniz")
add_subdirectory("${SUBLIB_DIR}/glu-libtess" "${CMAKE_CURRENT_BINARY_DIR}/glu-libtess")
add_subdirectory("${SUBLIB_DIR}/semver"      "${CMAKE_CURRENT_BINARY_DIR}/semver")
add_subdirectory("${SUBLIB_DIR}/libnest2d"   "${CMAKE_CURRENT_BINARY_DIR}/libnest2d")
add_subdirectory("${LIBIGL_DIR}"             "${CMAKE_CURRENT_BINARY_DIR}/libigl")
add_subdirectory("${SUBLIB_DIR}/mcut"        "${CMAKE_CURRENT_BINARY_DIR}/mcut")

# OrcaSlicer's GCode/Thumbnails.cpp compresses thumbnails as JPG (<jpeglib.h>) and
# QOI (bundled deps_src/qoi). BambuStudio handles thumbnails differently and needs
# neither. Wire them up only for the Orca engine.
if(ENGINE STREQUAL "orca" OR ENGINE STREQUAL "snapmaker")
  find_package(JPEG REQUIRED)
  add_subdirectory("${SUBLIB_DIR}/qoi" "${CMAKE_CURRENT_BINARY_DIR}/qoi")
  list(APPEND ENGINE_EXTRA_LIBS JPEG::JPEG qoi)
  message(STATUS "  JPEG:           ${JPEG_LIBRARIES}")
endif()

# Boost.Nowide
if(NOT TARGET boost_headeronly)
  add_library(boost_headeronly INTERFACE)
  target_include_directories(boost_headeronly INTERFACE ${Boost_INCLUDE_DIRS})
endif()
if(NOT TARGET nowide)
  if(WIN32)
    # On Windows, use vcpkg's boost-nowide DLL. Building from the bundled
    # source as a static lib produces LNK2019 unresolved externals on
    # boost::nowide::cerr/cout because consumer TUs see __declspec(dllimport)
    # whenever vcpkg's boost auto-defines BOOST_ALL_DYN_LINK.
    find_package(Boost CONFIG REQUIRED COMPONENTS nowide)
    add_library(nowide INTERFACE)
    target_link_libraries(nowide INTERFACE Boost::nowide)
  elseif(EXISTS "${SUBLIB_DIR}/boost/nowide")
    # BambuStudio bundles Boost.Nowide source under src/boost.
    add_subdirectory("${SUBLIB_DIR}/boost" "${CMAKE_CURRENT_BINARY_DIR}/boost")
  else()
    # OrcaSlicer does NOT bundle Boost.Nowide — use the system Boost component.
    find_package(Boost CONFIG REQUIRED COMPONENTS nowide)
    add_library(nowide INTERFACE)
    target_link_libraries(nowide INTERFACE Boost::nowide)
  endif()
endif()

# Qhull — wrap in a single interface target.
# Homebrew's qhull provides qhullstatic_r; vcpkg's port ships qhull_r only.
add_library(qhull INTERFACE)
if(TARGET Qhull::qhullcpp)
  if(TARGET Qhull::qhullstatic_r)
    target_link_libraries(qhull INTERFACE Qhull::qhullcpp Qhull::qhullstatic_r)
  elseif(TARGET Qhull::qhull_r)
    target_link_libraries(qhull INTERFACE Qhull::qhullcpp Qhull::qhull_r)
  else()
    message(FATAL_ERROR "Qhull found via CMake config but neither Qhull::qhullstatic_r nor Qhull::qhull_r exists")
  endif()
else()
  target_link_libraries(qhull INTERFACE ${QHULL_CPP_LIB} ${QHULL_STATIC_LIB})
  if(QHULL_INCLUDE_DIR)
    target_include_directories(qhull INTERFACE "${QHULL_INCLUDE_DIR}")
  endif()
endif()

# Cereal target
add_library(cereal INTERFACE)
target_include_directories(cereal INTERFACE "${CEREAL_INCLUDE_DIR}")

# ─── Collect libslic3r sources ──────────────────────────────────────────────
#
# Strategy:
#   1. Start with the full reference tree (GLOB_RECURSE on LIBSLIC3R_REF_DIR).
#   2. Collect override files (GLOB_RECURSE on LIBSLIC3R_DIR).
#   3. For each override file, remove the corresponding reference file from the
#      list and append the override in its place.
#
# The result is: every reference file is compiled AS-IS unless an identically-
# named (relative-path-matching) file exists in the override layer, in which
# case the override file is used instead.

# Step 1 — reference tree
file(GLOB_RECURSE LIBSLIC3R_SOURCES
    "${LIBSLIC3R_REF_DIR}/*.cpp"
    "${LIBSLIC3R_REF_DIR}/*.c")

# Step 2 — override layer
file(GLOB_RECURSE _LIBSLIC3R_OVERRIDE_SOURCES
    "${LIBSLIC3R_DIR}/*.cpp"
    "${LIBSLIC3R_DIR}/*.c")

# Step 3 — shadow: for every override file, drop the matching reference file
foreach(_ovr ${_LIBSLIC3R_OVERRIDE_SOURCES})
  file(RELATIVE_PATH _rel "${LIBSLIC3R_DIR}" "${_ovr}")
  list(REMOVE_ITEM LIBSLIC3R_SOURCES "${LIBSLIC3R_REF_DIR}/${_rel}")
  list(APPEND LIBSLIC3R_SOURCES "${_ovr}")
endforeach()

# Exclude files that don't compile / aren't needed in headless mode
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*pchheader\\.cpp$")
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*ExPolygonCollection\\.cpp$")
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*GCodeSender\\.cpp$")
if(ENGINE STREQUAL "bambu")
  # BambuStudio's GCode.cpp does not reference PressureEqualizer; OrcaSlicer's
  # GCode.cpp (_do_export / process_layers) does, so Orca MUST compile it.
  list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*PressureEqualizer\\.cpp$")
endif()
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*OpenVDBUtils\\.cpp$")
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*SLA/Hollowing\\.cpp$")
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*TryCatchSignalSEH\\.cpp$")
# OpenMeshCraft boolean backend (Bambu 2.9.1): needs GMP/MPFR and the OpenMeshCraft
# package; MeshBoolean.cpp keeps MCUT when SLIC3R_ENABLE_OPENMESHCRAFT_BOOLEAN is unset.
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*MeshBooleanOpenMeshCraft\\.cpp$")
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*NSVGUtils\\.cpp$")
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*Print\\.cpp\\.ANNOTATED$")
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*PostProcessor\\.cpp$")
# OrcaSlicer-only: Format/DRC.cpp is a Google-Draco (.drc) mesh-compression reader
# pulling <draco/...> (an external find_package(draco) in Orca's build). It is off
# the .3mf→gcode slice/export path, so exclude it rather than add the Draco dep.
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*Format/DRC\\.cpp$")
# OrcaSlicer 2.5 only: src/libslic3r/CAD is the kernel of the desktop's Design tab.
# The engine compiles it only with SLIC3R_CAD (src/libslic3r/CMakeLists.txt:583-592
# at f92a7c0); it needs the SolveSpace solver and OpenCASCADE's ModelingAlgorithms
# module. The command line never reaches it, so SLIC3R_CAD stays off here.
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*/libslic3r/CAD/.*")

if(NOT APPLE)
  list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*\\.mm$")
endif()

# ─── CGAL-dependent sources — compiled in a separate target ─────────────────
# CutSurface.cpp excluded: uses CGAL 5.x APIs (add_property_map returns pair,
# AABB_traits) that are incompatible with system CGAL 6.x.  Only needed for
# mesh cutting operations, not basic STL→gcode slicing.
libslic3r_src(_ip  "IntersectionPoints.cpp")
libslic3r_src(_mb  "MeshBoolean.cpp")
libslic3r_src(_tcs "TryCatchSignal.cpp")
libslic3r_src(_tri "Triangulation.cpp")
set(LIBSLIC3R_CGAL_SOURCES "${_ip}" "${_mb}" "${_tcs}" "${_tri}")

# Also exclude CutSurface.cpp from the main GLOB (it would have been removed
# anyway, but be explicit since it's no longer in the CGAL list either).
list(FILTER LIBSLIC3R_SOURCES EXCLUDE REGEX ".*CutSurface\\.cpp$")

foreach(src ${LIBSLIC3R_CGAL_SOURCES})
  list(REMOVE_ITEM LIBSLIC3R_SOURCES "${src}")
endforeach()

# ─── nanosvg implementation + stubs ─────────────────────────────────────────
set(NANOSVG_IMPL "${CMAKE_CURRENT_BINARY_DIR}/nanosvg_impl.cpp")
file(WRITE "${NANOSVG_IMPL}" "#define NANOSVG_IMPLEMENTATION\n#include \"nanosvg/nanosvg.h\"\n")

libslic3r_src(_nsvg "NSVGUtils.cpp")
list(APPEND LIBSLIC3R_SOURCES "${_nsvg}")
# Snapmaker Orca compiles the nanosvg implementation from its own
# src/libslic3r/Format/svg.cpp (`#define NANOSVG_IMPLEMENTATION`, line 1 at
# bac6fd5), so the generated copy would be a second definition of nsvg__*.
if(NOT ENGINE STREQUAL "snapmaker")
  list(APPEND LIBSLIC3R_SOURCES "${NANOSVG_IMPL}")
endif()
list(APPEND LIBSLIC3R_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/src/standalone_stubs.cpp")

# ─── libslic3r_core (main library) ─────────────────────────────────────────
# Keep engine constructors in the executable's initialization domain so the
# driver's startup log silencer runs before them, even if BUILD_SHARED_LIBS is ON.
add_library(libslic3r_core STATIC ${LIBSLIC3R_SOURCES}
    "${CMAKE_CURRENT_BINARY_DIR}/libslic3r_version.h")

# Generate a compatibility shim for deprecated Boost APIs that were removed in
# newer Boost versions but are still used in the reference source.  By putting
# the shims here (force-included via PCH) we can keep the reference source files
# byte-for-byte identical to the BambuStudio repository.
set(COMPAT_HEADER "${CMAKE_CURRENT_BINARY_DIR}/standalone_compat.hpp")
file(WRITE "${COMPAT_HEADER}" [=[
#pragma once
// ── Boost.Filesystem compatibility shims ─────────────────────────────────────
// Boost 1.85 removed several deprecated filesystem APIs still used by the
// reference source.  Guard each shim so it is only defined when the installed
// Boost no longer provides the symbol natively (avoids ambiguous-overload or
// "referred to as struct" errors on Boost ≤1.84 where they still exist).
#include <boost/version.hpp>
#include <boost/filesystem/path.hpp>
#include <boost/filesystem/operations.hpp>
#if BOOST_VERSION >= 108500
namespace boost { namespace filesystem {
    // Removed in Boost 1.85 — wrap the modern replace_extension().
    inline path change_extension(path p, const path& new_ext) {
        return p.replace_extension(new_ext);
    }
    // copy_option::overwrite_if_exists → copy_options::overwrite_existing
    struct copy_option {
        static constexpr copy_options overwrite_if_exists = copy_options::overwrite_existing;
    };
} } // namespace boost::filesystem
#endif // BOOST_VERSION >= 108500
]=])

# Match BambuStudio's FORCEINCLUDE of pchheader.hpp — injects the PCH into
# every translation unit, making std::stringstream, ExPolygon, Polygon etc.
# universally available without per-file includes.
# Use override pchheader.hpp if one exists, otherwise use the reference.
if(EXISTS "${LIBSLIC3R_DIR}/pchheader.hpp")
  set(_pch "${LIBSLIC3R_DIR}/pchheader.hpp")
else()
  set(_pch "${LIBSLIC3R_REF_DIR}/pchheader.hpp")
endif()

if(MSVC)
  # The bundled BambuStudio nowide headers (REF_SRC/boost/nowide/) use the old
  # namespace boost::nowide::details (with 's'); vcpkg's Boost.Nowide 1.90 DLL
  # exports boost::nowide::detail (no 's') — causing LNK2019 on cerr/cout.
  # The PCH (pchheader.hpp) includes <boost/nowide/iostream.hpp>, so the old
  # declarations get baked into cmake_pch.pch before any /FI can help.
  # Fix: inject vcpkg's iostream.hpp as the FIRST entry in target_precompile_headers
  # so it is compiled into the PCH before pchheader.hpp sees the bundled headers.
  # The shared include guard (BOOST_NOWIDE_IOSTREAM_HPP_INCLUDED) then prevents
  # the old bundled header from being processed anywhere in the TU.
  set(_nowide_fwd "${CMAKE_CURRENT_BINARY_DIR}/nowide_fwd.hpp")
  file(WRITE "${_nowide_fwd}"
    "#pragma once\n// Compiled first in the PCH to ensure vcpkg Boost.Nowide 1.90\n// (namespace boost::nowide::detail) precedes the bundled BambuStudio headers\n// (namespace boost::nowide::details) in every translation unit.\n#include \"${Boost_INCLUDE_DIRS}/boost/nowide/iostream.hpp\"\n")
  target_precompile_headers(libslic3r_core PRIVATE
      "${_nowide_fwd}"
      "${_pch}"
      "${COMPAT_HEADER}")
else()
  target_precompile_headers(libslic3r_core PRIVATE
      "${_pch}"
      "${COMPAT_HEADER}")
endif()

target_compile_definitions(libslic3r_core PUBLIC
    USE_TBB
    TBB_USE_CAPTURED_EXCEPTION=0)

# Include directories for libslic3r_core, in priority order:
#   1. VENDOR             — override headers: "libslic3r/..." and sub-lib headers
#   2. REF_SRC            — reference headers: "libslic3r/..." fallback
#   3. LIBSLIC3R_DIR      — override headers: bare "Foo.hpp" within libslic3r
#   4. LIBSLIC3R_REF_DIR  — reference headers: bare "Foo.hpp" fallback
target_include_directories(libslic3r_core PUBLIC
    "${VENDOR}"
    "${PELLET_SRC}"
    "${REF_SRC}"
    "${LIBSLIC3R_DIR}"
    "${LIBSLIC3R_REF_DIR}"
    "${CMAKE_CURRENT_BINARY_DIR}"
    "${EIGEN3_INCLUDE_DIR}"
    "${OpenCASCADE_INCLUDE_DIR}")

target_include_directories(libslic3r_core PRIVATE
    "${EXPAT_INCLUDE_DIRS}"
    "${SUBLIB_DIR}/miniz")

# The core target also includes CGAL headers directly. Keep the resolved
# engine-specific CGAL tree ahead of global Homebrew include directories.
target_include_directories(libslic3r_core SYSTEM BEFORE PRIVATE
    "${CGAL_INCLUDE_DIRS}")

# ─── libslic3r_cgal ────────────────────────────────────────────────────────
add_library(libslic3r_cgal STATIC ${LIBSLIC3R_CGAL_SOURCES})

target_include_directories(libslic3r_cgal PRIVATE
    "${VENDOR}"
    "${PELLET_SRC}"
    "${REF_SRC}"
    "${LIBSLIC3R_DIR}"
    "${LIBSLIC3R_REF_DIR}"
    "${CMAKE_CURRENT_BINARY_DIR}")

# Keep the resolved engine-specific CGAL tree ahead of Homebrew's global include
# directory. Bambu uses its pinned CGAL 5.4 tree; Orca uses the CGAL 6 API.
target_include_directories(libslic3r_cgal SYSTEM BEFORE PRIVATE
    "${CGAL_INCLUDE_DIRS}")

# OrcaSlicer 2.5 lets CGAL run on TBB (src/libslic3r/CMakeLists.txt:624-625 at
# f92a7c0). CGAL changes Kd_tree's member layout with this define, so the engine
# sets it for every consumer of libslic3r as well (the same file, 687-689).
if(ENGINE STREQUAL "orca")
  target_compile_definitions(libslic3r_cgal PRIVATE CGAL_LINKED_WITH_TBB)
  target_compile_definitions(libslic3r_core PUBLIC CGAL_LINKED_WITH_TBB)
endif()

# CGAL 5.4's ConicCPA2 header uses CGAL_NTS is_zero without including the
# declaration itself. Bambu's dependency build exposes it transitively; make
# that requirement explicit only for the pinned 5.4 builds (Bambu's, and
# Snapmaker's, which pins the same CGAL).
set(CGAL_54_COMPAT_HEADER "${CMAKE_CURRENT_SOURCE_DIR}/libslic3r/bambustudio/cgal_54_compat.hpp")
if(ENGINE STREQUAL "bambu" OR ENGINE STREQUAL "snapmaker")
    foreach(CGAL_54_CONSUMER IN ITEMS libslic3r_core libslic3r_cgal)
        if(MSVC)
            target_compile_options(${CGAL_54_CONSUMER} PRIVATE "/FI${CGAL_54_COMPAT_HEADER}")
        else()
            target_compile_options(${CGAL_54_CONSUMER} PRIVATE -include "${CGAL_54_COMPAT_HEADER}")
        endif()
    endforeach()
endif()

target_compile_definitions(libslic3r_cgal PRIVATE
    USE_TBB
    TBB_USE_CAPTURED_EXCEPTION=0)

# Isolate -frounding-math so it doesn't leak into the rest of the build
get_target_property(_cgal_tgt CGAL::CGAL ALIASED_TARGET)
if(NOT TARGET "${_cgal_tgt}")
  set(_cgal_tgt CGAL::CGAL)
endif()
get_target_property(_opts ${_cgal_tgt} INTERFACE_COMPILE_OPTIONS)
if(_opts)
  set(_bad  "${_opts}")
  set(_good "${_opts}")
  list(FILTER _bad  INCLUDE REGEX frounding-math)
  list(FILTER _good EXCLUDE REGEX frounding-math)
  set_target_properties(${_cgal_tgt} PROPERTIES INTERFACE_COMPILE_OPTIONS "${_good}")
  target_compile_options(libslic3r_cgal PRIVATE "${_bad}")
endif()

target_link_libraries(libslic3r_cgal PRIVATE
    ${_cgal_tgt}
    OpenSSL::Crypto
    libigl
    mcut)

# ─── OpenCASCADE libraries ─────────────────────────────────────────────────
if(APPLE)
  set(OCCT_STEP_LIB TKDESTEP)
else()
  set(OCCT_STEP_LIB TKXDESTEP)
endif()

# OCCT 7.8 merged the old TKSTEP/TKSTEPBase/TKSTEPAttr/TKSTEP209 into TKDESTEP + TKDE.
# The layout follows the version of the package that was found, never a library
# search: a search also looks in every other prefix on the path, so with two
# OpenCASCADE versions installed it can name the other one's layout.
if(NOT OpenCASCADE_VERSION)
  set(OpenCASCADE_VERSION "${OpenCASCADE_MAJOR_VERSION}.${OpenCASCADE_MINOR_VERSION}.${OpenCASCADE_MAINTENANCE_VERSION}")
endif()
if(NOT OpenCASCADE_VERSION MATCHES "^[0-9]+\\.[0-9]+")
  message(FATAL_ERROR "The OpenCASCADE package at ${OpenCASCADE_DIR} states no version.")
endif()
message(STATUS "  OpenCASCADE version: ${OpenCASCADE_VERSION}")
# OrcaSlicer v2.5.2 pins 8.0.1 with one patch (deps/OCCT/OCCT.cmake at f92a7c0).
# Another version cannot hold that patch, and some STEP files then give no layers.
if(ENGINE STREQUAL "orca" AND NOT OpenCASCADE_VERSION VERSION_EQUAL "8.0.1")
  message(FATAL_ERROR
    "OrcaSlicer needs OpenCASCADE 8.0.1 with its patch; found ${OpenCASCADE_VERSION} at ${OpenCASCADE_DIR}. "
    "Linux and macOS: ENGINE=orca ./install_deps.sh. Windows: docs/building.md.")
endif()
# Format/STEP.cpp of the other two does not compile against OpenCASCADE 8 (TDF_LabelSequence).
if(NOT ENGINE STREQUAL "orca" AND NOT OpenCASCADE_VERSION VERSION_LESS "8")
  message(FATAL_ERROR
    "ENGINE=${ENGINE} needs OpenCASCADE 7; found ${OpenCASCADE_VERSION} at ${OpenCASCADE_DIR}. "
    "Linux and macOS: ENGINE=${ENGINE} ./install_deps.sh. Windows: docs/building.md.")
endif()
if(OpenCASCADE_VERSION VERSION_LESS "7.8")
  # Old OCCT layout (< 7.8)
  set(OCCT_LIBS
        ${OCCT_STEP_LIB}
        TKSTEP TKSTEPBase TKSTEPAttr TKSTEP209
        TKXCAF TKXSBase TKVCAF TKCAF TKLCAF TKCDF
        TKV3d TKService TKMesh TKBO TKPrim TKHLR
        TKShHealing TKTopAlgo TKGeomAlgo TKBRep
        TKGeomBase TKG3d TKG2d TKMath TKernel)
else()
  # New layout — STEP libs consolidated into TKDESTEP/TKDE. The list is
  # OrcaSlicer's own for OpenCASCADE 8.0.1 (src/libslic3r/CMakeLists.txt
  # 698-721 at f92a7c0).
  set(OCCT_LIBS
        TKDESTEP TKDE
        TKXCAF TKXSBase TKVCAF TKCAF TKLCAF TKCDF
        TKV3d TKService TKMesh TKBO TKPrim TKHLR
        TKShHealing TKTopAlgo TKGeomAlgo TKBRep
        TKGeomBase TKG3d TKG2d TKMath TKernel)
endif()

# ─── Link everything ───────────────────────────────────────────────────────
target_link_libraries(libslic3r_core PUBLIC
    noise::noise
    libnest2d
    admesh
    cereal
    libigl
    miniz_static
    Boost::filesystem
    Boost::headers
    Boost::thread
    Boost::log
    Boost::log_setup
    Boost::regex
    Boost::atomic
    Boost::locale
    ${SLICER_CLI_CLIPPER_LIB}
    ${SLICER_CLI_CLIPPER2_LIB}
    nowide
    ${EXPAT_LIBRARIES}
    glu-libtess
    qhull
    semver
    TBB::tbb
    TBB::tbbmalloc
    libslic3r_cgal
    ${CMAKE_DL_LIBS}
    PNG::PNG
    ZLIB::ZLIB
    $<$<AND:$<NOT:$<PLATFORM_ID:Darwin>>,$<CXX_COMPILER_ID:GNU,Clang>>:-Wl,--start-group>
    ${OCCT_LIBS}
    $<$<AND:$<NOT:$<PLATFORM_ID:Darwin>>,$<CXX_COMPILER_ID:GNU,Clang>>:-Wl,--end-group>
    mcut
    ${OpenCV_LIBS}
    assimp::assimp
    ${ENGINE_EXTRA_LIBS}
    Threads::Threads
    OpenSSL::SSL
    OpenSSL::Crypto)

# Boost::locale static lib depends on ICU on all platforms.
# On macOS, Homebrew installs ICU at a keg-only (unlinked) path.
if(APPLE)
  find_library(ICU_UC_LIB   icuuc
      HINTS /opt/homebrew/opt/icu4c/lib
            /opt/homebrew/opt/icu4c@77/lib
            /opt/homebrew/opt/icu4c@78/lib
            /usr/local/opt/icu4c/lib
      NO_DEFAULT_PATH)
  find_library(ICU_I18N_LIB icui18n
      HINTS /opt/homebrew/opt/icu4c/lib
            /opt/homebrew/opt/icu4c@77/lib
            /opt/homebrew/opt/icu4c@78/lib
            /usr/local/opt/icu4c/lib
      NO_DEFAULT_PATH)
  find_library(ICU_DATA_LIB icudata
      HINTS /opt/homebrew/opt/icu4c/lib
            /opt/homebrew/opt/icu4c@77/lib
            /opt/homebrew/opt/icu4c@78/lib
            /usr/local/opt/icu4c/lib
      NO_DEFAULT_PATH)
  if(ICU_UC_LIB AND ICU_I18N_LIB)
    message(STATUS "ICU uc:   ${ICU_UC_LIB}")
    message(STATUS "ICU i18n: ${ICU_I18N_LIB}")
    message(STATUS "ICU data: ${ICU_DATA_LIB}")
    # Add the ICU lib directory to the linker search path so that icudata
    # (a transitive dep of icuuc) can be resolved even though it's keg-only.
    get_filename_component(ICU_LIB_DIR "${ICU_UC_LIB}" DIRECTORY)
    target_link_directories(libslic3r_core PUBLIC "${ICU_LIB_DIR}")
    target_link_libraries(libslic3r_core PUBLIC "${ICU_UC_LIB}" "${ICU_I18N_LIB}")
    if(ICU_DATA_LIB)
      target_link_libraries(libslic3r_core PUBLIC "${ICU_DATA_LIB}")
    endif()
  else()
    message(FATAL_ERROR "ICU not found in Homebrew keg paths. Run: brew install icu4c")
  endif()
elseif(UNIX)
  target_link_libraries(libslic3r_core PUBLIC icuuc icui18n)
endif()

if(APPLE)
  find_library(FOUNDATION Foundation REQUIRED)
  target_link_libraries(libslic3r_core PUBLIC ${FOUNDATION})
  # Bambu Studio from v02.09.02 normalises paths with CoreFoundation
  # (normalize_utf8_nfd, utils.cpp 1103-1133) and links it (src/libslic3r/CMakeLists.txt 790-795
  # at 7aff212).
  find_library(COREFOUNDATION CoreFoundation REQUIRED)
  target_link_libraries(libslic3r_core PUBLIC ${COREFOUNDATION})
  find_library(MODELIO ModelIO)
  if(MODELIO)
    target_link_libraries(libslic3r_core PUBLIC ${MODELIO})
  endif()
  find_package(Freetype)
  if(FREETYPE_FOUND)
    target_link_libraries(libslic3r_core PUBLIC Freetype::Freetype)
  endif()
elseif(UNIX)
  find_package(Freetype  REQUIRED)
  find_package(Fontconfig REQUIRED)
  target_link_libraries(libslic3r_core PUBLIC Freetype::Freetype Fontconfig::Fontconfig)
elseif(WIN32)
  target_link_libraries(libslic3r_core PUBLIC Psapi.lib)
endif()

set_target_properties(libslic3r_core PROPERTIES
    OUTPUT_NAME slic3r_core
    VERSION     ${PROJECT_VERSION}
    SOVERSION   ${PROJECT_VERSION_MAJOR})

# Alias that libnest2d's CMakeLists.txt expects
add_library(libslic3r ALIAS libslic3r_core)

if(SLICER_CLI_FUZZ_3MF)
  add_executable(fuzz_bbs_3mf tests/fuzz_bbs_3mf.cpp)
  target_link_libraries(fuzz_bbs_3mf PRIVATE libslic3r_core)
  target_link_options(fuzz_bbs_3mf PRIVATE -fsanitize=fuzzer,address)
endif()

if(ENGINE STREQUAL "bambu")
  add_executable(test_assimp_io EXCLUDE_FROM_ALL tests/test_assimp_io.cpp)
  target_include_directories(test_assimp_io PRIVATE "${VENDOR}")
  target_link_libraries(test_assimp_io PRIVATE assimp::assimp)
endif()

# ─── CLI executable ────────────────────────────────────────────────────────
add_executable(slicer_cli src/cli_result_json.cpp
    src/cli_run_cleanup.cpp
    src/cli_plate_report.cpp
    src/cli_plate_arrange.cpp
    src/cli_named_presets.cpp
    src/cli_presets_catalog.cpp
    src/cli_user_presets.cpp
    src/cli_project_values.cpp
    src/cli_plate_plan.cpp
    src/cli_file_info.cpp
    src/cli_slice_export.cpp
    src/cli_plate_pictures.cpp
    src/cli_plate_scope.cpp
    src/cli_load_slice_inputs.cpp
    src/cli_load_project_archive.cpp
    src/cli_plate_print.cpp
    src/cli_slice_plate.cpp
    src/cli_check_downward.cpp
    src/cli_plate_settings.cpp
    src/cli_slice_run.cpp
    src/cli_startup.cpp
    src/cli_layout_command.cpp
    src/main.cpp src/cli_staging_folders.cpp src/startup_logging.cpp src/calib_args.cpp src/layout_plan.cpp
    src/cli_command_line.cpp src/cli_flag_support.cpp src/desktop_presets.cpp src/cli_model_load.cpp src/cli_run_steps.cpp src/cli_load_settings.cpp src/cli_repetitions.cpp src/cli_simplify.cpp src/cli_list_flags.cpp src/cli_engine_info.cpp
    src/cli_assemble.cpp src/cli_layer_ranges.cpp src/cli_pipe.cpp src/cli_failure_reason.cpp src/cli_snapmaker.cpp
    src/cli_nozzle_diameter.cpp src/cli_gcode_timing.cpp src/cli_filament_map.cpp src/cli_nozzle_options.cpp
    src/cli_engine_events.cpp
    src/cli_orient_report.cpp
    src/cli_legacy_gcode.cpp
    src/cli_json_config.cpp
    src/cli_filament_config.cpp
    src/cli_project_archive.cpp
    src/cli_printer_catalog.cpp
    src/cli_list_settings.cpp
    src/cli_setting_overrides.cpp
    src/cli_arrange_geometry.cpp
    src/cli_preset_staging.cpp
    src/cli_percent_widths.cpp
    src/cli_project_settings.cpp src/cli_project_load.cpp src/cli_bed_fit.cpp
    src/cli_import_positions.cpp)
target_link_libraries(slicer_cli PRIVATE libslic3r_core)
# Bambu Studio's own command-line helpers (src/CLIUtils.cpp, new in 2.9.2:
# --switch-process, user filament nil values, the filament colour check),
# compiled in place as upstream has them; they use libslic3r only.
if(ENGINE STREQUAL "bambu")
  target_sources(slicer_cli PRIVATE "${REF_SRC}/CLIUtils.cpp")
endif()

# ─── Plate pictures ─────────────────────────────────────────────────────────
# The official command lines draw a sliced project's plate pictures with their
# GUI renderer (GLCanvas3D::render_thumbnail_framebuffer). Each engine's
# renderer is copied, without its wxWidgets parts, into
# src/plate_pictures/<engine>/ (each file names its upstream lines); headers
# come from the engine's own slic3r/GUI in place. OpenGL is loaded with
# OrcaSlicer's glad (references/OrcaSlicer/src/glad) for every engine, through
# the GL/glew.h shim in src/plate_pictures/include. The context
# (src/cli_gl_context.cpp) is a hidden GLFW window on macOS and Windows and an
# EGL surfaceless context on Linux, where libEGL is opened at run time: the
# Linux program links no GL library.
set(_pictures_dir "${CMAKE_CURRENT_SOURCE_DIR}/src/plate_pictures")
set(_glad_dir "${CMAKE_CURRENT_SOURCE_DIR}/references/OrcaSlicer/src/glad")
if(ENGINE STREQUAL "bambu")
  set(_pictures_engine "${_pictures_dir}/bambu")
  set(_pictures_sources
      "${_pictures_engine}/plate_pictures.cpp"
      "${_pictures_engine}/thumbnail_render.cpp"
      "${_pictures_engine}/3DScene_volumes.cpp"
      "${_pictures_engine}/Camera.cpp"
      "${_pictures_engine}/OpenGLManager.cpp"
      "${_pictures_engine}/GLShadersManager.cpp"
      "${REF_SRC}/slic3r/GUI/GLShader.cpp")
elseif(ENGINE STREQUAL "orca")
  set(_pictures_engine "${_pictures_dir}/orca")
  file(GLOB _pictures_sources "${_pictures_engine}/*.cpp")
  list(APPEND _pictures_sources "${REF_SRC}/slic3r/GUI/GLShader.cpp")
else()
  set(_pictures_engine "${_pictures_dir}/snapmaker")
  file(GLOB _pictures_sources "${_pictures_engine}/*.cpp")
  # Snapmaker's Camera culls with its own frustum planes (slic3r/Utils/Frustum.cpp).
  list(APPEND _pictures_sources "${REF_SRC}/slic3r/GUI/GLShader.cpp" "${REF_SRC}/slic3r/Utils/Frustum.cpp")
endif()
add_library(slicer_cli_pictures STATIC
    ${_pictures_sources}
    src/cli_gl_context.cpp
    "${_glad_dir}/src/gl.c")
target_include_directories(slicer_cli_pictures BEFORE PRIVATE
    "${_pictures_dir}/include"
    "${_glad_dir}/include"
    "${_pictures_engine}"
    "${REF_SRC}/slic3r/GUI"
    "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_include_directories(slicer_cli_pictures PRIVATE
    "${VENDOR}"
    "${PELLET_SRC}"
    "${REF_SRC}"
    "${LIBSLIC3R_DIR}"
    "${LIBSLIC3R_REF_DIR}"
    "${SUBLIB_DIR}/miniz"
    "${OpenCASCADE_INCLUDE_DIR}")
target_link_libraries(slicer_cli_pictures PRIVATE libslic3r_core)
# The engines' GUI files lean on their forced precompiled header, as
# libslic3r_core's do (pchheader.hpp above).
target_precompile_headers(slicer_cli_pictures PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:${_pch}>
    $<$<COMPILE_LANGUAGE:CXX>:${COMPAT_HEADER}>)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  # EGL headers only: libEGL.so.1 is opened with dlopen (cli_gl_context.cpp).
  find_path(EGL_INCLUDE_DIR EGL/egl.h REQUIRED)
  target_include_directories(slicer_cli_pictures PRIVATE "${EGL_INCLUDE_DIR}")
  target_link_libraries(slicer_cli_pictures PRIVATE ${CMAKE_DL_LIBS})
else()
  find_package(glfw3 CONFIG REQUIRED)
  target_link_libraries(slicer_cli_pictures PRIVATE glfw)
endif()
target_link_libraries(slicer_cli PRIVATE slicer_cli_pictures)
target_include_directories(slicer_cli PRIVATE "${_pictures_dir}")

# Cache the engine headers shared by the front end. Boost.Log declarations must
# be visible before Bambu Studio's Log.hpp installs its logging macro.
if(MSVC)
  target_precompile_headers(slicer_cli PRIVATE "${_nowide_fwd}")
endif()
target_precompile_headers(slicer_cli PRIVATE
    <boost/log/trivial.hpp>
    <libslic3r/PrintConfig.hpp>
    <libslic3r/Model.hpp>
    <libslic3r/PresetBundle.hpp>
    <nlohmann/json.hpp>)

# These files compile independently of the engine headers.
set_source_files_properties(
    src/cli_failure_reason.cpp src/startup_logging.cpp src/cli_pipe.cpp
    src/cli_printer_catalog.cpp src/cli_project_archive.cpp
    src/cli_preset_staging.cpp src/cli_staging_folders.cpp
    PROPERTIES SKIP_PRECOMPILE_HEADERS ON)

# Both engines build a program called slicer_cli; the package renames the
# OrcaSlicer one to slicer_cli-orcaslicer. Give the Snapmaker build its own name
# at build time so it is not mistaken for either.
if(ENGINE STREQUAL "snapmaker")
  set_target_properties(slicer_cli PROPERTIES OUTPUT_NAME slicer_cli-snapmaker)
endif()
target_include_directories(slicer_cli PRIVATE
    "${VENDOR}"
    "${PELLET_SRC}"
    "${REF_SRC}"
    "${LIBSLIC3R_DIR}"
    "${LIBSLIC3R_REF_DIR}"
    "${EXPAT_INCLUDE_DIRS}"
    "${SUBLIB_DIR}/miniz"
    "${OpenCASCADE_INCLUDE_DIR}")

# Bake the engine submodule git SHA into the binary for capabilities.engine_commit
# Provenance: run git with -C <engine dir> and verify the resolved toplevel IS
# the engine checkout — a vendored engine dir without its own .git must NOT
# pick up the PARENT repo's SHA (git walks up to find a repo); report the
# literal "unknown" from src/layout_plan.cpp instead.
find_package(Git QUIET)
if(GIT_FOUND)
  get_filename_component(ENGINE_ROOT_ABS "${ENGINE_ROOT}" ABSOLUTE)
  execute_process(COMMAND ${GIT_EXECUTABLE} -C "${ENGINE_ROOT_ABS}" rev-parse --show-toplevel
                  OUTPUT_VARIABLE ENGINE_TOPLEVEL
                  OUTPUT_STRIP_TRAILING_WHITESPACE
                  ERROR_QUIET)
  # rev-parse --show-toplevel normalizes case/path; compare case-insensitively on
  # Windows, exact elsewhere (ENGINE_ROOT_ABS is the reference for both)
  set(_ENGINE_MATCH FALSE)
  if(ENGINE_TOPLEVEL)
    if(WIN32)
      string(TOLOWER "${ENGINE_TOPLEVEL}" _toplevel_lc)
      string(TOLOWER "${ENGINE_ROOT_ABS}" _root_lc)
      if(_toplevel_lc STREQUAL _root_lc)
        set(_ENGINE_MATCH TRUE)
      endif()
    else()
      if(ENGINE_TOPLEVEL STREQUAL ENGINE_ROOT_ABS)
        set(_ENGINE_MATCH TRUE)
      endif()
    endif()
  endif()
  if(_ENGINE_MATCH)
    execute_process(COMMAND ${GIT_EXECUTABLE} -C "${ENGINE_ROOT_ABS}" rev-parse --short HEAD
                    OUTPUT_VARIABLE ENGINE_COMMIT
                    OUTPUT_STRIP_TRAILING_WHITESPACE
                    ERROR_QUIET)
  endif()
endif()
if(ENGINE_COMMIT)
  target_compile_definitions(slicer_cli PRIVATE
      ENGINE_COMMIT="${ENGINE_COMMIT}")
endif()

# ─── Layout spike (proof harness) ─────────────────────────────────────────
add_executable(layout_spike src/layout_spike.cpp src/arrange_harness.cpp)
target_link_libraries(layout_spike PRIVATE libslic3r_core)
target_include_directories(layout_spike PRIVATE
    "${VENDOR}"
    "${PELLET_SRC}"
    "${REF_SRC}"
    "${LIBSLIC3R_DIR}"
    "${LIBSLIC3R_REF_DIR}"
    "${SUBLIB_DIR}/miniz"
    "${OpenCASCADE_INCLUDE_DIR}")
# On macOS, ICU is keg-only — add the lib dir directly to the executable's
# link command so the linker can resolve icudata (a transitive dep of icuuc).
if(APPLE AND ICU_UC_LIB)
  get_filename_component(_icu_lib_dir "${ICU_UC_LIB}" DIRECTORY)
  target_link_directories(slicer_cli PRIVATE "${_icu_lib_dir}")
endif()

message(STATUS "============================================")
message(STATUS "  Library:    libslic3r_core")
message(STATUS "  Executable: slicer_cli")
message(STATUS "============================================")

# ─── Install rules ─────────────────────────────────────────────────────────
include(GNUInstallDirs)
install(TARGETS slicer_cli
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
        COMPONENT Runtime)
install(FILES
          "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE"
          "${CMAKE_CURRENT_SOURCE_DIR}/NOTICE"
          "${CMAKE_CURRENT_SOURCE_DIR}/README.md"
        DESTINATION "${CMAKE_INSTALL_DOCDIR}"
        COMPONENT Runtime)

# ─── CPack metadata ────────────────────────────────────────────────────────
# Set these AFTER all add_subdirectory() calls so that sub-library CPack
# variables (e.g. mcut sets CPACK_PACKAGE_NAME to "MCUT") are overridden.
# CI asserts the produced package identifies as slicer_cli — see
# .github/workflows/slicer-cli-release.yml step "Assert package metadata".
set(CPACK_PACKAGE_NAME             "slicer_cli")
set(CPACK_PACKAGE_VENDOR           "Helio Additive")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY
    "Standalone command-line FDM slicer derived from BambuStudio (AGPLv3)")
set(CPACK_PACKAGE_HOMEPAGE_URL     "https://github.com/helio-additive/slicer-cli")
set(CPACK_RESOURCE_FILE_LICENSE    "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE")
set(CPACK_RESOURCE_FILE_README     "${CMAKE_CURRENT_SOURCE_DIR}/README.md")
set(CPACK_PACKAGE_VERSION_MAJOR    ${PROJECT_VERSION_MAJOR})
set(CPACK_PACKAGE_VERSION_MINOR    ${PROJECT_VERSION_MINOR})
set(CPACK_PACKAGE_VERSION_PATCH    ${PROJECT_VERSION_PATCH})
set(CPACK_PACKAGE_FILE_NAME
    "slicer_cli-${PROJECT_VERSION}-${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}")
# Include only the Runtime component (the binary + license + readme).
# Development artefacts (libslic3r_core headers, static libs) are not packaged
# for public distribution — consumers should build from source.
set(CPACK_COMPONENTS_ALL           Runtime)
set(CPACK_STRIP_FILES              TRUE)

include(CPack)
