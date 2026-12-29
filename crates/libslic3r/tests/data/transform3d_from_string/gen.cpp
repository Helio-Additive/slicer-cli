// The pin's Geometry::transform3d_from_string (Geometry.cpp 692-717) and C's atof over a list of inputs.
#include "libslic3r/Geometry.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <cstdint>

static std::string hex(const std::string &s) {
    std::string out;
    char buf[3];
    for (unsigned char c : s) { snprintf(buf, sizeof(buf), "%02x", c); out += buf; }
    return out.empty() ? std::string("-") : out;
}
static unsigned long long bits(double d) { unsigned long long u; std::memcpy(&u, &d, 8); return u; }

int main() {
    std::vector<std::string> tokens = {
        "0", "1", "-1", "+1", "1.5", ".5", "-.5", "5.", ".", "-", "+", "", "1.5x", "1e", "1e+", "1e-", "1e5", "1E+5",
        "1e-5", "2E3x", "0x", "0x1p3", "0X1P-2", "-0x1.8p1", "0x1p", "0x.8", "0xg", "0x1.", "inf", "INF", "-inf",
        "infinity", "Infinit", "infx", "nan", "NaN", "-nan", "nan(123)", "nan(", "nanx", "\t1.25", "\n-2", "\v3", "\f4",
        "\r5", "  6", "abc", "1,5", "0.1", "0.30000000000000004", "1e308", "1e309", "-1e309", "4.9e-324", "2e-324",
        "2.2250738585072014e-308", "123456789012345678901234567890", "0.000000000000000000000000000001",
        "1.7976931348623157e308", "9007199254740993", "-0", "-0.0", "00012", "1__2", "1e5.5", "1.2.3",
        "0x123456789abcdef0123", "0x1.fffffffffffff8p0", "0x1.00000000000008p0", "0x0.0000000000001p-1022",
        "1e-400", "0e999999999", "1e0000000000000000000005",
    };
    for (const auto &t : tokens)
        printf("A %s -> %016llx\n", hex(t).c_str(), bits(::atof(t.c_str())));
    std::vector<std::string> mats = {
        "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1",
        "1 0 0 128 0 1 0 128 0 0 1 12.8 0 0 0 1",
        " 1 0 0 128 0 1 0 128 0 0 1 12.8 0 0 0 1",
        "1 0 0 128 0 1 0 128 0 0 1 12.8 0 0 0 1 ",
        " 1 0 0 128 0 1 0 128 0 0 1 12.8 0 0 0",
        "1 0 0 128 0 1 0 128 0 0 1 12.8 0 0 0 ",
        "1  0 0 128 0 1 0   128 0 0 1 12.8 0 0 0 1",
        "1\t0 0 128 0 1 0 128 0 0 1 12.8 0 0 0 1 2",
        "1.5x 0 0 1e 0 1e+ 0 -0x1p3 0 0 inf 0 0 0 nan 1",
        "0.70710678118654757 -0.70710678118654746 0 10.5 0.70710678118654746 0.70710678118654757 0 -3.25 0 0 1 7 0 0 0 1",
        "1 0 0 128 0 1 0 128 0 0 1 12.8 0 0 0 1 0",
        "1 0 0 128 0 1 0 128 0 0 1 12.8 0 0",
        " ",
        "   ",
        "1",
        "  1 2 3 4 5 6 7 8 9 10 11 12 13 14 15",
        "1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16",
    };
    for (const auto &m : mats) {
        Slic3r::Transform3d t = Slic3r::Geometry::transform3d_from_string(m);
        printf("T %s ->", hex(m).c_str());
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                printf(" %016llx", bits(t(r, c)));
        printf("\n");
    }
    return 0;
}
