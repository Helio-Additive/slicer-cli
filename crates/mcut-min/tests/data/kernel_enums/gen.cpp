// Native vectors for crates/mcut-min/tests/kernel_enums_native_parity.rs: kernel.h's status and
// location enumerations, kernel.cpp's to_string overloads and preproc.cpp's convert overloads, from
// the libmcut.a the engine links, for every enumerator. Build with build.sh's compile line plus
// -I references/BambuStudio/src/mcut/include and -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1, and its
// link line. Run: <binary> > vectors.txt
#include <cstdio>
#include <string>
#include "mcut/internal/kernel.h"
#include "mcut/mcut.h"

std::string to_string(const sm_frag_location_t &v);
std::string to_string(const cm_patch_location_t &v);
std::string to_string(const status_t &v);
std::string to_string(const cm_patch_winding_order_t &v);
McResult convert(const status_t &v);
McPatchLocation convert(const cm_patch_location_t &v);
McFragmentLocation convert(const sm_frag_location_t &v);

int main() {
    const status_t st[] = { status_t::SUCCESS, status_t::INVALID_SRC_MESH, status_t::INVALID_CUT_MESH, status_t::INVALID_MESH_INTERSECTION, status_t::GENERAL_POSITION_VIOLATION, status_t::DETECTED_FLOATING_POLYGON };
    for (auto v : st) std::printf("S %d %s %lld\n", (int) v, to_string(v).c_str(), (long long) convert(v));
    const cm_patch_location_t pl[] = { cm_patch_location_t::INSIDE, cm_patch_location_t::OUTSIDE, cm_patch_location_t::UNDEFINED };
    for (auto v : pl) std::printf("P %d %s %lld\n", (int) v, to_string(v).c_str(), (long long) convert(v));
    const sm_frag_location_t fl[] = { sm_frag_location_t::ABOVE, sm_frag_location_t::BELOW, sm_frag_location_t::UNDEFINED };
    for (auto v : fl) std::printf("F %d %s %lld\n", (int) v, to_string(v).c_str(), (long long) convert(v));
    const cm_patch_winding_order_t wo[] = { cm_patch_winding_order_t::DEFAULT, cm_patch_winding_order_t::REVERSE };
    for (auto v : wo) std::printf("W %d %s\n", (int) v, to_string(v).c_str());
    return 0;
}
