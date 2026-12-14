// Generator of the vectors of tests/model_static_helpers_native_parity.rs: two file-static helpers of the pin's
// Model.cpp (references/BambuStudio/src/libslic3r): auto_extruder_id (Model.cpp:919-926), which
// Model::convert_multipart_object uses to number the extruders of the parts, and get_real_filament_id
// (:4182-4189), which maps a painted OBJ's filament index to its CONST_FILAMENTS string (:58-91).
//
// The program compiles Model.cpp into itself (so that its static functions can be called) and links the
// engine's libslic3r for the rest. Build with the compile and link line of a libslic3r source of a built tree
// of the Bambu Studio engine (docs/building.md, -DENGINE=bambu: its defines and include directories, the
// override layer libslic3r/bambustudio before the pin, -std=c++17 -O3 -DNDEBUG, the forced include of
// cgal_54_compat.hpp, then libslic3r_core and the libraries it links), then:
//   ./gen > vectors.txt
//
// One case per line:
//   ext <max_extruders> <cntr before> -> <returned id> <cntr after>   (a run of calls per max_extruders)
//   fil <id> <result as hex, `-` when empty>                           (every unsigned char)
#include "libslic3r/Model.cpp"

#include <cstdio>

using namespace Slic3r;

static std::string hex(const std::string &v)
{
    if (v.empty()) return "-";
    std::string r;
    char b[3];
    for (unsigned char c : v) { snprintf(b, sizeof(b), "%02x", c); r += b; }
    return r;
}

int main()
{
    for (unsigned int max_extruders = 1; max_extruders <= 8; ++max_extruders)
        for (unsigned int start = 0; start <= max_extruders + 1; ++start) {
            unsigned int cntr = start;
            for (int k = 0; k < 2 * int(max_extruders) + 3; ++k) {
                unsigned int before = cntr;
                int out = auto_extruder_id(max_extruders, cntr);
                printf("ext %u %u -> %d %u\n", max_extruders, before, out, cntr);
            }
        }
    for (int id = 0; id < 256; ++id) {
        std::string result = "unchanged";
        get_real_filament_id((unsigned char) id, result);
        printf("fil %d %s\n", id, hex(result).c_str());
    }
    return 0;
}
