// Generator of the vectors of tests/mixed_filament.rs: MixedFilamentManager of MixedFilament.cpp at the pin
// (references/SnapmakerOrca/src/libslic3r; the override layer has no copy of it).
//
// Build as tests/data/g_code_processor/gen.cpp says, then:
//
//   ./gen vectors.txt && gzip -9 -n < vectors.txt > $DATA/mixed_filament.txt.gz
//
// The vectors in this directory were made on macOS arm64 with Apple clang. The cases come from a fixed sequence of
// numbers. One case:
//
//   case <auto rows> <physical filaments> <gradient mode> <advanced dithering> <lower bound> <upper bound>
//   definitions <text>            mixed_filament_definitions
//   row <a> <b> <stable id> <ratio a> <ratio b> <mix b> <mode> <max sublayers> <gradient> <start> <end> <offset a> <offset b>
//       <enabled> <deleted> <custom> <auto origin> <ui mode>|<pattern>|<ids>|<weights>
//   ask <layer> <perimeter> <print z> <height> <height a> <height b> <base height> <height weighted>, and for every filament id
//       ` <resolve>,<resolve_perimeter>,<effective_painted_region_filament_id>,<component_surface_offset>,<ordered ...>`
//   end
//
// Floats are written as their bits.

#include "libslic3r/MixedFilament.hpp"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <boost/log/core.hpp>

using namespace Slic3r;

struct Random
{
    uint64_t s;
    uint64_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
    int below(int n) { return int(next() % uint64_t(n)); }
    bool one_in(int n) { return below(n) == 0; }
    template<class T> T of(std::initializer_list<T> l) { return *(l.begin() + below(int(l.size()))); }
};

static unsigned bits(float f) { unsigned u; std::memcpy(&u, &f, 4); return u; }

static std::string pattern(Random &r, int n)
{
    std::string out;
    for (int i = 0, len = 1 + r.below(8); i < len; ++ i)
        switch (r.below(12)) {
        case 0: out += ','; break;
        case 1: out += "[" + std::to_string(r.below(n + 3)) + "]"; break;
        case 2: out += r.one_in(6) ? r.of<const char*>({"[", "]", "0", "x", "[012]", "[03]"}) : "2"; break;
        default: out += std::to_string(1 + r.below(std::min(9, n + r.below(2))));
        }
    return out;
}

static std::string ids(Random &r, int n)
{
    std::string out;
    const bool slash = r.one_in(3);
    for (int i = 0, len = r.below(6); i < len; ++ i)
        out += (slash && (i > 0 || r.one_in(5)) ? "/" : "") + std::to_string(1 + r.below(n + (r.one_in(8) ? 2 : 0)));
    return out;
}

static std::string offset(Random &r)
{
    return r.of<const char*>({"0.05", "-0.1", "0", "+0.2", "3", "-5.5", "1e-5", ".25", "0.1x", "nan", "1e-60", "2.", "--1", ""});
}

static std::string row(Random &r, int n)
{
    std::string s = std::to_string(r.one_in(20) ? 0 : 1 + r.below(n + (r.one_in(10) ? 1 : 0))) + "," + std::to_string(1 + r.below(n));
    if (r.one_in(8))
        return s + "," + std::to_string(r.below(2)) + "," + std::to_string(r.below(120) - 10) + (r.one_in(9) ? "," : "");
    s += "," + std::string(r.one_in(8) ? "0" : "1") + "," + (r.one_in(5) ? "0" : "1") + "," + (r.one_in(12) ? " 40 " : std::to_string(r.below(101)));
    if (r.one_in(4))
        s += r.of<const char*>({",0", ",1", ",12", ",1212", ",", ",m1", ",z2"});
    for (int i = 0, len = r.below(7); i < len; ++ i)
        switch (r.below(14)) {
        case 0: case 1: s += ",g" + ids(r, n); break;
        case 2: {
            s += ",w";
            for (int k = 0, m = r.below(5); k < m; ++ k) s += (k ? "/" : "") + std::to_string(r.below(r.one_in(3) ? 400 : 60));
            break;
        }
        case 3: case 4: s += ",m" + std::to_string(r.below(5) - 1); break;
        case 5: s += ",z" + std::to_string(r.below(9) - 1); break;
        case 6: s += ",xa" + offset(r); break;
        case 7: s += ",XB" + offset(r); break;
        case 8: s += r.of<const char*>({",d0", ",d1", ",o1", ",o0", ",cm2", ",cm9", ",u7", ",u3", ",u-1", ",q"}); break;
        case 9: s += ",r" + std::to_string(r.below(2)) + "/" + r.of<const char*>({"0.8", "0.2", "0.31", "0", "1.5"}) + "/" + r.of<const char*>({"0.2", "0.9", "0.33", "x"}); break;
        case 10: case 11: s += "," + pattern(r, n); break;
        default: break;
        }
    return s;
}

int main(int argc, char **argv)
{
    boost::log::core::get()->set_logging_enabled(false);
    FILE *out = fopen(argv[1], "w");
    Random r { 0x9E3779B97F4A7C15ull };
    for (int c = 0; c < 3000; ++ c) {
        const bool automatic = r.one_in(4);
        const int  n = 1 + r.below(r.one_in(6) ? 14 : 5), mode = r.below(2), advanced = r.below(2);
        const float lower = r.of({0.04f, 0.08f, 0.1f, 0.001f, 0.16f}), upper = r.of({0.16f, 0.2f, 0.3f, 0.05f});
        std::string defs;
        for (int i = 0, rows = r.below(5); i < rows; ++ i) defs += (i ? ";" : "") + row(r, n);
        MixedFilamentManager::set_auto_generate_enabled(automatic);
        MixedFilamentManager mgr;
        const std::vector<std::string> colours(size_t(n), "#26A69A");
        mgr.clear_custom_entries();
        mgr.auto_generate(colours);
        mgr.load_custom_entries(defs, colours);
        mgr.apply_gradient_settings(mode, lower, upper, advanced);
        fprintf(out, "case %d %d %d %d %08x %08x\ndefinitions %s\n", int(automatic), n, mode, advanced, bits(lower), bits(upper), defs.c_str());
        for (const MixedFilament &mf : mgr.mixed_filaments())
            fprintf(out, "row %u %u %llu %d %d %d %d %d %d %08x %08x %08x %08x %d %d %d %d %d|%s|%s|%s\n", mf.component_a, mf.component_b,
                    (unsigned long long) mf.stable_id, mf.ratio_a, mf.ratio_b, mf.mix_b_percent, mf.distribution_mode, mf.local_z_max_sublayers,
                    int(mf.gradient_enabled), bits(mf.gradient_start), bits(mf.gradient_end), bits(mf.component_a_surface_offset),
                    bits(mf.component_b_surface_offset), int(mf.enabled), int(mf.deleted), int(mf.custom), int(mf.origin_auto), mf.ui_mode,
                    mf.manual_pattern.c_str(), mf.gradient_component_ids.c_str(), mf.gradient_component_weights.c_str());
        for (int q = 0; q < 6; ++ q) {
            const int   layer = r.one_in(10) ? - r.below(9) : r.below(200), perimeter = r.below(5) - 1;
            const float height = r.of({0.2f, 0.08f, 0.f, 0.12f}), z = height * float(layer + 1) + r.of({0.f, 0.04f});
            const float ha = r.of({0.f, 0.f, 0.1f, 0.4f}), hb = r.of({0.f, 0.f, 0.3f, 0.2f}), base = r.of({0.2f, 0.1f, 0.f});
            const bool  force = r.one_in(3);
            fprintf(out, "ask %d %d %08x %08x %08x %08x %08x %d", layer, perimeter, bits(z), bits(height), bits(ha), bits(hb), bits(base), int(force));
            for (unsigned id = 0; id <= unsigned(mgr.total_filaments(size_t(n)) + 1); ++ id) {
                fprintf(out, " %u,%u,%u,%08x", mgr.resolve(id, n, layer, z, height, force), mgr.resolve_perimeter(id, n, layer, perimeter, z, height, force),
                        mgr.effective_painted_region_filament_id(id, n, layer, z, height, ha, hb, base), bits(mgr.component_surface_offset(id, n, layer, z, height, force)));
                for (unsigned e : mgr.ordered_perimeter_extruders(id, n, layer, z, height, force)) fprintf(out, ",%u", e);
            }
            fprintf(out, "\n");
        }
        fprintf(out, "end\n");
    }
    fclose(out);
}
