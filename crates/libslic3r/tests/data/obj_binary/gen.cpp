// The pin's ObjParser::objparse then objbinsave (objparser.cpp 682-731, 835-950) of each OBJ given: writes
// <out_dir>/<n>.objbin, the pin's private binary format, byte for byte.
#include "libslic3r/Format/objparser.hpp"
#include <cstdio>
#include <string>

int main(int argc, char **argv) {
    const std::string out_dir = argv[1];
    for (int i = 2; i < argc; ++i) {
        ObjParser::ObjData data;
        if (!ObjParser::objparse(argv[i], data)) { printf("%d PARSE FAILED\n", i - 1); continue; }
        const std::string out = out_dir + "/" + std::to_string(i - 1) + ".objbin";
        printf("%d %s\n", i - 1, ObjParser::objbinsave(out.c_str(), data) ? "saved" : "SAVE FAILED");
    }
    return 0;
}
