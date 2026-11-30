// Native vectors for tests/utils_dirs_native_parity.rs: the pin's directory registry of utils.cpp
// (set_var_dir / var_dir / var, set_resources_dir / resources_dir, set_temporary_dir / temporary_dir,
// set_local_dir / localization_dir, set_sys_shapes_dir / sys_shapes_dir, set_data_dir / data_dir,
// custom_shapes_dir, is_shapes_dir, encode_path / decode_path), linked from slicer_cli's libslic3r. File names
// do not exist (var's first branch returns an existing file as it is).
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: D <hex dir> <hex name> <hex probe> -> <hex var> <hex custom_shapes_dir> <is_shapes(probe)> <is_shapes(dir+"/shapes")> <hex encode> <hex decode> <hex getters 6>
#include "libslic3r/Utils.hpp"
#include <cstdio>
#include <string>
using namespace Slic3r;
static uint64_t g = 0x0123456789ABCDEFULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static std::string hex(const std::string &s) {
    if (s.empty()) return "-";
    std::string o; char b[3];
    for (unsigned char c : s) { std::snprintf(b, 3, "%02x", c); o += b; }
    return o;
}
static std::string rpart() {
    const char *parts[] = {"/", "a", "dir", "nope_x9", "/", ".", "..", "sub/", "Shapes", "shapes", "\xc3\xa9", "zz_nonexistent"};
    std::string s;
    for (int i = 0, n = int(xs() % 5); i < n; ++i) s += parts[xs() % 12];
    return s;
}
int main() {
    for (int c = 0; c < 3000; ++c) {
        std::string dir = "/zz_no_such_root_7" + rpart(), name = rpart(), probe = (xs() % 3 == 0) ? dir + "/shapes" : rpart();
        if (c % 5 == 0) dir = rpart();
        set_var_dir(dir); set_resources_dir(dir + "r"); set_temporary_dir(dir + "t"); set_local_dir(dir + "l"); set_sys_shapes_dir(xs() % 2 ? probe : dir); set_data_dir(dir);
        if (!name.empty() && name[0] != '/' && name.find("zz_") == std::string::npos) name = "zz_nonexistent_" + name;
        std::printf("D %s %s %s ->", hex(dir).c_str(), hex(name).c_str(), hex(probe).c_str());
        std::printf(" %s %s %d %d %s %s", hex(var(name)).c_str(), hex(custom_shapes_dir()).c_str(), int(is_shapes_dir(probe)), int(is_shapes_dir(dir + "/shapes")),
                    hex(encode_path(name.c_str())).c_str(), hex(decode_path(name.c_str())).c_str());
        std::printf(" %s %s %s %s %s %s\n", hex(var_dir()).c_str(), hex(resources_dir()).c_str(), hex(temporary_dir()).c_str(), hex(localization_dir()).c_str(),
                    hex(sys_shapes_dir()).c_str(), hex(data_dir()).c_str());
    }
    return 0;
}
