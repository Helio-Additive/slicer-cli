// The pin's ObjParser::mtlparse (objparser.cpp 755-792, mtl_parseline 480-680 with mtl_parse_texture_name
// 438-478) over one MTL file of materials whose map_Kd lines carry texture options; prints each material's
// map_Kd in the order of the file, as hexadecimal bytes ('-' for empty).
#include "libslic3r/Format/objparser.hpp"
#include <cstdio>
#include <string>
#include <vector>

static std::string hex(const std::string &s) {
    std::string out; char b[3];
    for (unsigned char c : s) { snprintf(b, sizeof(b), "%02x", c); out += b; }
    return out.empty() ? std::string("-") : out;
}

int main(int argc, char **argv) {
    ObjParser::MtlData data;
    if (!ObjParser::mtlparse(argv[1], data)) { printf("FAILED\n"); return 1; }
    for (const std::string &name : data.mtl_orders)
        printf("%s %s\n", hex(name).c_str(), hex(data.new_mtl_unmap[name]->map_Kd).c_str());
    return 0;
}
