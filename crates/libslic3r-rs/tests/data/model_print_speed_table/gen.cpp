// Generator of the vectors of tests/model_print_speed_table_native_parity.rs: Model::setPrintSpeedTable
// (Model.cpp 4091-4148 at the pin, references/BambuStudio/src/libslic3r; the override layer has no
// copy of it), the table of print speeds and the usable bed that the automatic brim width reads
// (Brim.cpp through Model::printSpeedMap) and that slicer_cli fills before process() (main.cpp, the
// call of setExtruderParams / setPrintSpeedTable).
//
// Build, with REPO = this repository, BUILD = a built tree of the Bambu Studio engine
// (docs/building.md, -DENGINE=bambu) and DATA = this directory: compile with the compile line the
// build uses for a libslic3r source (its defines and include directories, the override layer
// $REPO/libslic3r/bambustudio before the pin, -std=c++17 -O3 -DNDEBUG and the forced include of
// cgal_54_compat.hpp), then link with the build's libslic3r_core and the libraries it links:
//
//   c++ <the build's defines and include directories> -std=c++17 -O3 -DNDEBUG \
//       -include $REPO/libslic3r/bambustudio/cgal_54_compat.hpp -c $DATA/gen.cpp -o gen.o
//   c++ gen.o $BUILD/libslic3r_core.a <the libraries libslic3r_core links> -o gen
//   ./gen $DATA/vectors.txt
//
// Cases come from a fixed LCG. Half start from the full print config, half from an empty config
// with the printable area and some of the six speed keys only (a key the config lacks leaves the
// static table's previous value, so the cases run in order on one table). Lines:
//   in <case> <full 0|1> <number of options> { <key> <value> }    (the values as the config reads them)
//   out <case> <perimeter> <external perimeter> <infill> <solid infill> <top solid infill> <support>
//       <max> <bed polygon: number of points, then x y scaled>    (doubles as 16 hexadecimal digits)
// Made on macOS arm64 with Apple clang.

#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"

using namespace Slic3r;

static uint64_t g_seed = 0x9E3779B97F4A7C15ull;
static uint32_t next_u32()
{
    g_seed = g_seed * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_seed >> 33);
}
static int ri(int lo, int hi) { return lo + int(next_u32() % uint32_t(hi - lo + 1)); }

static std::string H(double v)
{
    uint64_t b;
    std::memcpy(&b, &v, sizeof b);
    char buf[32];
    std::snprintf(buf, sizeof buf, "%016" PRIx64, b);
    return buf;
}

static std::string speed()
{
    // A speed with up to one decimal; one or two values (one per extruder).
    auto one = [] { return std::to_string(ri(5, 700)) + (ri(0, 2) == 0 ? ".5" : ""); };
    std::string v = one();
    if (ri(0, 3) == 0) v += "," + one();
    return v;
}

static std::string rect(int x0, int y0, int x1, int y1)
{
    char buf[128];
    std::snprintf(buf, sizeof buf, "%dx%d,%dx%d,%dx%d,%dx%d", x0, y0, x1, y0, x1, y1, x0, y1);
    return buf;
}

int main(int argc, char **argv)
{
    if (argc < 2) return 1;
    FILE *f = std::fopen(argv[1], "w");
    if (!f) return 1;
    const char *speed_keys[] = {"inner_wall_speed", "outer_wall_speed", "sparse_infill_speed", "internal_solid_infill_speed", "top_surface_speed", "support_speed"};
    for (int k = 0; k < 240; ++k) {
        const bool full = (k % 2) == 0;
        DynamicPrintConfig config = full ? DynamicPrintConfig::full_print_config() : DynamicPrintConfig();
        std::vector<std::pair<std::string, std::string>> opts;
        // The printable area: a rectangle, sometimes off the origin, sometimes a polygon of 6 points.
        const int w = ri(120, 350), h = ri(120, 350), ox = ri(0, 3) == 0 ? -ri(0, 40) : 0, oy = ri(0, 3) == 0 ? -ri(0, 40) : 0;
        std::string area = rect(ox, oy, ox + w, oy + h);
        if (k % 7 == 3) {
            char buf[160];
            std::snprintf(buf, sizeof buf, "%dx%d,%dx%d,%dx%d,%dx%d,%dx%d,%dx%d", ox + 10, oy, ox + w - 10, oy, ox + w, oy + h / 2, ox + w - 10, oy + h, ox + 10, oy + h, ox, oy + h / 2);
            area = buf;
        }
        opts.emplace_back("printable_area", area);
        // The excluded areas: none, one or two rectangles (corners or across the bed), or a
        // trailing incomplete one (the loop only closes every fourth point).
        const int ex = ri(0, 4);
        if (ex > 0) {
            std::string v;
            const int n = std::min(ex, 2);
            for (int i = 0; i < n; ++i) {
                const int x0 = ox + ri(-10, w), y0 = oy + ri(-10, h);
                if (!v.empty()) v += ",";
                v += rect(x0, y0, x0 + ri(1, w), y0 + ri(1, h));
            }
            if (ex == 3) v += "," + std::to_string(ox + 5) + "x" + std::to_string(oy + 5);
            if (ex == 4) v = rect(ox - 5, oy - 5, ox + w + 5, oy + h + 5); // the whole bed
            opts.emplace_back("bed_exclude_area", v);
        }
        for (const char *key : speed_keys)
            if (full || ri(0, 2) != 0) opts.emplace_back(key, speed());
        std::string line = "in " + std::to_string(k) + " " + (full ? "1" : "0") + " " + std::to_string(opts.size());
        for (const auto &kv : opts) {
            config.set_deserialize_strict(kv.first, kv.second);
            line += " " + kv.first + " " + kv.second;
        }
        std::fprintf(f, "%s\n", line.c_str());
        PrintConfig print_config;
        print_config.apply(config, true);
        Model::setPrintSpeedTable(config, print_config);
        const auto &m = Model::printSpeedMap;
        std::string out = "out " + std::to_string(k) + " " + H(m.perimeterSpeed) + " " + H(m.externalPerimeterSpeed) + " " + H(m.infillSpeed) + " " + H(m.solidInfillSpeed) + " " +
                          H(m.topSolidInfillSpeed) + " " + H(m.supportSpeed) + " " + H(m.maxSpeed) + " " + std::to_string(m.bed_poly.points.size());
        for (const Point &p : m.bed_poly.points) out += " " + std::to_string((long long) p.x()) + " " + std::to_string((long long) p.y());
        std::fprintf(f, "%s\n", out.c_str());
    }
    std::fclose(f);
    return 0;
}
