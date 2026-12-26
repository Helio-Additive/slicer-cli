// The pin's bbs_3mf.cpp bbs_has_attribute_value_int (517-522) over expat-style attribute arrays, and add_vec3 (538-545,
// a float vector through a stringstream at its default precision) over fixed vectors.
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>
#include "libslic3r/Point.hpp"

bool bbs_has_attribute_value_int(const char **attributes, unsigned int attributes_size, const char *attribute_key);
void add_vec3(std::stringstream &stream, const Slic3r::Vec3f &tr);

int main() {
    const char *attrs[] = {"id", "3", "objectid", "", "transform", "1 0 0", "printable", "0", "ID", "7"};
    for (const char *key : {"id", "objectid", "transform", "printable", "ID", "missing", "", "3"}) {
        printf("has %s %d\n", key[0] ? key : "-", bbs_has_attribute_value_int(attrs, 10, key) ? 1 : 0);
    }
    printf("has_empty_list %d\n", bbs_has_attribute_value_int(attrs, 0, "id") ? 1 : 0);
    std::vector<Slic3r::Vec3f> vecs = {
        {0.f, -0.f, 1.5f}, {0.1f, 1.f / 3.f, 123456.7f}, {1234567.f, 1e-5f, -3.25e10f},
        {12.800000190734863f, -12.8f, 999999.5f}, {1e-4f, 0.000123456f, 100000.f},
    };
    for (const auto &v : vecs) {
        std::stringstream s;
        add_vec3(s, v);
        printf("vec3 %s\n", s.str().c_str());
    }
    return 0;
}
