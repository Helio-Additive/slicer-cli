// The pin's bbs_3mf.cpp string helpers (557-692): parse_int_list, join_int_list_comma, get_vec3_from_string,
// bbs_get_transform_from_3mf_specs_string, bbs_get_offset_from_3mf_specs_string, bbs_get_unit_factor,
// bbs_is_valid_object_type, over a fixed list of inputs. Inputs are printed in hex, floats as their bits.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#include "libslic3r/libslic3r.h"
#include "libslic3r/Point.hpp"

std::vector<int> parse_int_list(const std::string& value);
std::string join_int_list_comma(const std::vector<int>& values);
Slic3r::Vec3f get_vec3_from_string(const std::string &pos_str);
Slic3r::Transform3d bbs_get_transform_from_3mf_specs_string(const std::string& mat_str);
Slic3r::Vec3d bbs_get_offset_from_3mf_specs_string(const std::string& vec_str);
float bbs_get_unit_factor(const std::string& unit);
bool bbs_is_valid_object_type(const std::string& type);

static void hex(const std::string &s) { if (s.empty()) { printf("-"); return; } for (unsigned char c : s) printf("%02x", c); }
static uint32_t fb(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static uint64_t db(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }

int main() {
    const char *ints[] = {"", "1", "1,2,3", " 4, 5 ,6", "7 8 9", "1,,2", "-3,x,5", "12abc", "1;2", "0,-0,+7", "  ", "3,"};
    for (const char *s : ints) {
        std::vector<int> v = parse_int_list(s);
        printf("ints "); hex(s); printf(" %d", (int)v.size()); for (int x : v) printf(" %d", x); printf("\n");
    }
    std::vector<std::vector<int>> lists = {{}, {1}, {1, -2, 3}, {0, 2147483647, -2147483647 - 1}};
    for (const auto &l : lists) {
        printf("join %d", (int)l.size()); for (int x : l) printf(" %d", x); printf(" "); hex(join_int_list_comma(l)); printf("\n");
    }
    const char *vec3s[] = {"1 2 3", "1.5 -2.25 3e2", "", "1 2", "a b c", " 0.1 0.2 0.3 ", "15.19999 28.99999 12.8000002", "1 2 3 4"};
    for (const char *s : vec3s) {
        Slic3r::Vec3f v = get_vec3_from_string(s);
        printf("vec3 "); hex(s); printf(" %08x %08x %08x\n", fb(v.x()), fb(v.y()), fb(v.z()));
    }
    const char *mats[] = {"1 0 0 0 1 0 0 0 1 10 20 30", "", "1 2 3",
                          "0.70710678 0.70710678 0 -0.70710678 0.70710678 0 0 0 1 15.19999 28.99999 0",
                          "1 0 0 0 1 0 0 0 1 127.99999 114.20001 12.8000002", "a 0 0 0 1 0 0 0 1 0 0 0",
                          "2 0 0 0 2 0 0 0 2 1e-3 -1e3 0.1"};
    for (const char *s : mats) {
        Slic3r::Transform3d t = bbs_get_transform_from_3mf_specs_string(s);
        printf("mat "); hex(s);
        for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) printf(" %016llx", (unsigned long long)db(t.matrix()(r, c)));
        printf("\n");
    }
    const char *offs[] = {"10 20 30", "1 2", "", "1.5 -2 3.25", "0.1 0.2 0.3", "x y z"};
    for (const char *s : offs) {
        Slic3r::Vec3d v = bbs_get_offset_from_3mf_specs_string(s);
        printf("off "); hex(s); printf(" %016llx %016llx %016llx\n", (unsigned long long)db(v.x()), (unsigned long long)db(v.y()), (unsigned long long)db(v.z()));
    }
    const char *units[] = {"micron", "millimeter", "centimeter", "inch", "foot", "meter", "", "MM", "Millimeter"};
    for (const char *s : units) { printf("unit "); hex(s); printf(" %08x\n", fb(bbs_get_unit_factor(s))); }
    const char *types[] = {"model", "other", "support", "solidsupport", "surface", "", "Model", "modelx"};
    for (const char *s : types) { printf("type "); hex(s); printf(" %d\n", bbs_is_valid_object_type(s) ? 1 : 0); }
    return 0;
}
