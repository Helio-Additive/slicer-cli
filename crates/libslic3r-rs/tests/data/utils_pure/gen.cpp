// Native vectors for tests/utils_pure_native_parity.rs: the pin's pure helpers of utils.cpp
// (is_gcode_file, is_json_file, is_img_file, is_gallery_file(const std::string &, const char *),
// PerlUtils::path_to_filename / path_to_stem / path_to_extension / path_to_parent_path,
// format_memsize_MB, format_diameter_to_str), linked from slicer_cli's libslic3r, on deterministic
// path strings built from a small alphabet (separators, dots, letters in both cases, the suffixes the
// helpers test) and on sizes and diameters.
//
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: P <hex of the path bytes> -> <gcode json img gallery(.stl)> <hex filename> <hex stem> <hex extension> <hex parent>
//         F <n> -> <format_memsize_MB(n)>
//         D <bits of diameter> <precision> -> <format_diameter_to_str>
// (an empty string is written as "-").
#include "libslic3r/Utils.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <string>

using namespace Slic3r;

static uint64_t g_state = 0x9216D5D98979FB1BULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static std::string hex(const std::string &s) {
    if (s.empty()) return "-";
    std::string o;
    char b[3];
    for (unsigned char c : s) { std::snprintf(b, 3, "%02x", c); o += b; }
    return o;
}

int main() {
    const char *parts[] = {"/", "/", ".", "..", "a", "B", "file", ".gcode", ".GCode", ".json", ".JSON", ".png", ".Svg", ".stl", ".STL", "x.y", " ", "//", "gcode", "tmp", ".", "\xc3\xa9"};
    const int np = int(sizeof(parts) / sizeof(parts[0]));
    for (int c = 0; c < 8000; ++c) {
        std::string p;
        int n = int(xs() % 7);
        for (int i = 0; i < n; ++i) p += parts[xs() % uint64_t(np)];
        std::printf("P %s -> %d %d %d %d %s %s %s %s\n", hex(p).c_str(), int(is_gcode_file(p)), int(is_json_file(p)), int(is_img_file(p)),
                    int(is_gallery_file(p, ".stl")), hex(PerlUtils::path_to_filename(p.c_str())).c_str(), hex(PerlUtils::path_to_stem(p.c_str())).c_str(),
                    hex(PerlUtils::path_to_extension(p.c_str())).c_str(), hex(PerlUtils::path_to_parent_path(p.c_str())).c_str());
    }
    for (int c = 0; c < 3000; ++c) {
        uint64_t n;
        switch (c % 4) {
        case 0: n = xs() % 2000000ull; break;
        case 1: n = xs() % 5000000000ull; break;
        case 2: n = (xs() % 1000ull) * 1000000ull + 499999ull + (xs() % 3); break;
        default: n = xs() % 4000000000000000ull; break;
        }
        std::printf("F %" PRIu64 " -> %s\n", n, format_memsize_MB(size_t(n)).c_str());
    }
    for (int c = 0; c < 3000; ++c) {
        double d = (c % 3 == 0) ? 0.1 * double(xs() % 11) : rd() * 1.2;
        if (c % 5 == 0) d = 0.3;
        if (c % 7 == 0) d = 0.5;
        int prec = int(xs() % 4);
        uint64_t u;
        std::memcpy(&u, &d, 8);
        std::printf("D %016" PRIx64 " %d -> %s\n", u, prec, format_diameter_to_str(d, prec).c_str());
    }
    return 0;
}
