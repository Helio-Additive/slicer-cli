// R1043: Print::get_filament_temp_type (Print.cpp 3116-3153) for a list of filament types, once with the resources
// directory set to the pinned BambuStudio resources (it reads info/filament_info.json) and once without one (the
// file is not found and the fallback lists of 3140-3142 are used). The map is built once per process, so the
// generator runs once per case: `gen <resources dir or -> <types...>`, printing `<type> <FilamentTempType>`.
//
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o, against the pinned libslic3r.
#include <cstdio>
#include <string>
#include "libslic3r/Print.hpp"
#include "libslic3r/Utils.hpp"
using namespace Slic3r;
int main(int argc, char **argv) {
    if (argc < 2) return 2;
    if (std::string(argv[1]) != "-") set_resources_dir(argv[1]);
    for (int a = 2; a < argc; ++a)
        printf("%s %d\n", argv[a], (int) Print::get_filament_temp_type(argv[a]));
    return 0;
}
