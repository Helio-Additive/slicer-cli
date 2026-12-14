// Native vectors for tests/utils_headers_native_parity.rs: header_slic3r_generated() and header_gcodeviewer_generated()
// (utils.cpp 1148-1156: SLIC3R_APP_NAME / GCODEVIEWER_APP_NAME and SLIC3R_VERSION of the slicer_cli build).
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Utils.hpp"
#include <cstdio>
int main() {
    std::printf("S %s\nG %s\n", Slic3r::header_slic3r_generated().c_str(), Slic3r::header_gcodeviewer_generated().c_str());
    return 0;
}
