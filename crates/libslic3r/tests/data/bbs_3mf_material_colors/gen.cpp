// Generator of the vectors of tests/bbs_3mf_material_colors_native_parity.rs: the pin's MaterialColorResources
// (references/BambuStudio/src/libslic3r/Format/bbs_3mf.cpp:925-1046), which reads the basematerials,
// compositematerials and multiproperties of a standard 3MF into the color group map: has_textures,
// start_element, end_element, merge, resolve and, through the attribute strings, parse_numbers (strtod over
// space-separated numbers).
//
// The program compiles bbs_3mf.cpp into itself (the class is local to that file) and links the engine's
// libslic3r for the rest. Build with the compile and link line of a libslic3r source of a built tree of the
// Bambu Studio engine (docs/building.md, -DENGINE=bambu: its defines and include directories, the override
// layer libslic3r/bambustudio before the pin, -std=c++17 -O3 -DNDEBUG, the forced include of
// cgal_54_compat.hpp, then libslic3r_core and the libraries it links), then:
//   ./gen > vectors.txt
//
// Each case: a color group map to start from (as m:colorgroup elements would leave it), then XML events given to
// a first resources object and, after a `m` event, to a second one, which the first then merges; the first
// resolves the map. Strings are the hex of their bytes, `-` when empty. One case per line:
//   case <n groups> (<id> <n colors> <color>...)... | <events> -> <has_textures> <n groups> (<id> <n> <color>...)...
//   events: `s <name> <n attributes> (<key> <value>)...`, `e <name>`, `m`
#include "libslic3r/Format/bbs_3mf.cpp"

#include <cstdint>
#include <cstdio>
#include <cstring>

using namespace Slic3r;

static uint64_t s = 0xC0102E1048FACE00ull;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
template<size_t N> static const char *pick(const char *(&pool)[N]) { return pool[rnd() % N]; }

static std::string hex(const std::string &v)
{
    if (v.empty()) return "-";
    std::string r;
    char b[3];
    for (unsigned char c : v) { snprintf(b, sizeof(b), "%02x", c); r += b; }
    return r;
}

struct Event
{
    char kind; // 's', 'e', 'm'
    std::string name;
    std::vector<std::pair<std::string, std::string>> attributes;
};

int main()
{
    const char *colors[]     = {"#FF0000", "#00FF00FF", "#0000FF", "", "#12345678", "#808080", "#FFFFFF", "#000000"};
    const char *ids_base[]   = {"1", "2", "3", "+2", "4"};
    const char *ids_comp[]   = {"5", "6", "7", "1"};
    const char *ids_multi[]  = {"8", "9", "10", "2"};
    const char *matids[]     = {"1", "2", "3", "4", "9", "5"};
    const char *matindices[] = {"0 1", "1 0 2", "0", "", "2 x", "0x1 1", "1e0 0", " 1  0 ", "1,0", "-1 0", "3 1"};
    const char *values[]     = {"0.5 0.5", "1 0", "0.25 0.75 1", "0 0", "", "2 1", "1e-1 9e-1", ".5 .5", "0x1 1", "-1 2", "0.3"};
    const char *pids[]       = {"1 2", "5 1", "1", "", "8 1", "2 6 1", "9 9", "3 5"};
    const char *pindices[]   = {"0 0", "1 2", "2", "", "0 9", "-1 1", "1 0 1"};
    const char *prefixes[]   = {"", "", "m:", "p:"};
    for (int k = 0; k < 500; ++k) {
        std::map<int, std::vector<std::string>> groups;
        for (size_t g = 0, n = rnd() % 3; g < n; ++g) {
            std::vector<std::string> &c = groups[int(rnd() % 4)];
            c.clear();
            for (size_t i = 0, m = 1 + rnd() % 3; i < m; ++i) c.push_back(pick(colors));
        }
        std::vector<Event> events;
        for (size_t b = 0, nb = 1 + rnd() % 6; b < nb; ++b) {
            std::string pre = pick(prefixes);
            switch (rnd() % 6) {
            case 0:
            case 1: {
                events.push_back({'s', pre + "basematerials", {{"id", pick(ids_base)}}});
                for (size_t i = 0, n = rnd() % 4; i < n; ++i) events.push_back({'s', pre + "base", {{"name", "x"}, {"displaycolor", pick(colors)}}});
                if (rnd() % 5) events.push_back({'e', pre + "basematerials", {}});
                break;
            }
            case 2: {
                events.push_back({'s', pre + "compositematerials", {{"id", pick(ids_comp)}, {"matid", pick(matids)}, {"matindices", pick(matindices)}}});
                for (size_t i = 0, n = rnd() % 4; i < n; ++i) events.push_back({'s', pre + "composite", {{"values", pick(values)}}});
                if (rnd() % 5) events.push_back({'e', pre + "compositematerials", {}});
                break;
            }
            case 3: {
                events.push_back({'s', pre + "multiproperties", {{"id", pick(ids_multi)}, {"pids", pick(pids)}}});
                for (size_t i = 0, n = rnd() % 4; i < n; ++i) events.push_back({'s', pre + "multi", {{"pindices", pick(pindices)}}});
                if (rnd() % 5) events.push_back({'e', pre + "multiproperties", {}});
                break;
            }
            case 4:
                events.push_back({'s', pre + (rnd() % 2 ? "texture2d" : "texture2dgroup"), {{"id", "11"}}});
                events.push_back({'e', pre + "texture2d", {}});
                break;
            default:
                // stray children outside their parents, and a second resources object
                events.push_back({'s', pre + (rnd() % 2 ? "base" : "multi"), {{"displaycolor", pick(colors)}, {"pindices", pick(pindices)}}});
                if (rnd() % 2) events.push_back({'m', "", {}});
                break;
            }
        }
        printf("case %zu", groups.size());
        for (const auto &[id, c] : groups) {
            printf(" %d %zu", id, c.size());
            for (const std::string &v : c) printf(" %s", hex(v).c_str());
        }
        printf(" |");
        MaterialColorResources first, second;
        MaterialColorResources *current = &first;
        for (const Event &e : events) {
            if (e.kind == 'm') { printf(" m"); current = &second; continue; }
            printf(" %c %s", e.kind, hex(e.name).c_str());
            if (e.kind == 'e') { current->end_element(e.name.c_str()); continue; }
            std::vector<const char *> attrs;
            for (const auto &a : e.attributes) { attrs.push_back(a.first.c_str()); attrs.push_back(a.second.c_str()); }
            attrs.push_back(nullptr);
            printf(" %zu", e.attributes.size());
            for (const auto &a : e.attributes) printf(" %s %s", hex(a.first).c_str(), hex(a.second).c_str());
            current->start_element(e.name.c_str(), attrs.data(), (unsigned int) (2 * e.attributes.size()), groups);
        }
        first.merge(second);
        first.resolve(groups);
        printf(" -> %d %zu", int(first.has_textures()), groups.size());
        for (const auto &[id, c] : groups) {
            printf(" %d %zu", id, c.size());
            for (const std::string &v : c) printf(" %s", hex(v).c_str());
        }
        printf("\n");
    }
    return 0;
}
