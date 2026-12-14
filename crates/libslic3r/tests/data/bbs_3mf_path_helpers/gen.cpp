// Generator of the vectors of tests/bbs_3mf_path_helpers_native_parity.rs: the file-static helpers of the
// pin's bbs_3mf.cpp (references/BambuStudio/src/libslic3r/Format) that the importer uses for archive member
// names and the exporter for its lists: ZipUnicodePathExtraField::encode and ::decode (bbs_3mf.cpp:69-101),
// local_tag_name (:204-208), is_texture_resource_tag (:210-214), add_vector<int> (:547-555),
// bbs_join_path_within_dir (:694-705), bbs_encoded_has_dotdot_component (:714-729),
// bbs_auxiliary_subpath_safe_for_encoding (:731-736), bbs_auxiliary_sanitize_after_encoding (:742-764),
// bbs_encoded_path_within_dir (:770-781) and bbs_auxiliary_shorten_subpath_for_max_path (:792-826; outside
// Windows it returns the sub path), PlateData::get_gcode_prediction_str / get_gcode_weight_str
// (bbs_3mf.hpp:150-156), modify_import_color (:4389-4405) and check_painting_version (:4558-4562).
//
// The program compiles bbs_3mf.cpp into itself (so that its file-static functions can be called) and links
// the engine's libslic3r for the rest. Build with the compile and link line of a libslic3r source of a built
// tree of the Bambu Studio engine (docs/building.md, -DENGINE=bambu: its defines and include directories,
// the override layer libslic3r/bambustudio before the pin, -std=c++17 -O3 -DNDEBUG, the forced include of
// cgal_54_compat.hpp, then libslic3r_core and the libraries it links), then:
//   ./gen > vectors.txt
// The vectors were made on macOS arm64, where encode_path and decode_path return their argument.
//
// Strings are the hex of their bytes, `-` when empty. One case per line:
//   zenc <u8path> <path> <extra>           zdec <extra> <path> <result>
//   tag <name> <local_tag_name> <is_texture_resource_tag>
//   vec <n> <int>... <add_vector>
//   join <base_dir> <rel_path> <result>
//   norm <path> <boost::filesystem::path(path).lexically_normal().generic_string()>
//   dotdot <s> <has_dotdot> <safe_for_encoding> <sanitize_after_encoding>
//   within <encoded_dir> <encoded_path> <result>
//   shorten <dir> <subpath> <result>
//   plate <prediction> <weight> <get_gcode_prediction_str> <get_gcode_weight_str>
//   color <i0> <i1> <i2> -> <the indices after modify_import_color>
//   paint <loaded> <highest> <message> <what() of the version_error thrown, `-` when none>
// zdec cases whose result is not UTF-8 are left out (the Rust port returns a String); their count is the
// last line: `skipped <n>`.
#include "libslic3r/Format/bbs_3mf.cpp"

#include <cstdint>
#include <cstdio>
#include <cstring>

using namespace Slic3r;

static uint64_t s = 0xBB53F1048A7C0DE5ull;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }

static std::string hex(const std::string &v)
{
    if (v.empty()) return "-";
    std::string r;
    char b[3];
    for (unsigned char c : v) { snprintf(b, sizeof(b), "%02x", c); r += b; }
    return r;
}

static std::string rstr(const char *alphabet, size_t max_len)
{
    size_t n = rnd() % (max_len + 1), a = strlen(alphabet);
    std::string r;
    for (size_t i = 0; i < n; ++i) r += alphabet[rnd() % a];
    return r;
}

static bool utf8_valid(const std::string &v)
{
    size_t i = 0, n = v.size();
    while (i < n) {
        unsigned char c = v[i];
        size_t k = c < 0x80 ? 0 : (c >> 5) == 6 ? 1 : (c >> 4) == 14 ? 2 : (c >> 3) == 30 ? 3 : 9;
        if (k == 9 || i + k >= n) return false;
        for (size_t j = 1; j <= k; ++j)
            if ((static_cast<unsigned char>(v[i + j]) >> 6) != 2) return false;
        if (k == 1 && c < 0xC2) return false;
        if (k == 2) {
            unsigned char d = v[i + 1];
            if ((c == 0xE0 && d < 0xA0) || (c == 0xED && d > 0x9F)) return false;
        }
        if (k == 3) {
            unsigned char d = v[i + 1];
            if (c > 0xF4 || (c == 0xF0 && d < 0x90) || (c == 0xF4 && d > 0x8F)) return false;
        }
        i += k + 1;
    }
    return true;
}

int main()
{
    // ZipUnicodePathExtraField::encode: equal and different names, UTF-8 and ASCII.
    const char *names[] = {"", "a.png", "Auxiliaries/a.png", "\xe4\xb8\xad\xe6\x96\x87.stl", "caf\xc3\xa9", "x"};
    for (const char *u : names)
        for (const char *p : names)
            printf("zenc %s %s %s\n", hex(u).c_str(), hex(p).c_str(), hex(ZipUnicodePathExtraField::encode(u, p)).c_str());
    for (int k = 0; k < 200; ++k) {
        // u8path from tokens, so that the two-byte U+00E9 stays whole
        const char *tok[] = {"a", "b", "/", ".", "\xc3\xa9"};
        std::string u, p = rstr("ab/.", 20);
        for (size_t i = 0, n = rnd() % 30; i < n; ++i) u += tok[rnd() % 5];
        printf("zenc %s %s %s\n", hex(u).c_str(), hex(p).c_str(), hex(ZipUnicodePathExtraField::encode(u, p)).c_str());
    }
    // ZipUnicodePathExtraField::decode: encoded fields, fields after other records, truncated and corrupt ones
    // (length bytes with the high bit set, which `char` sign-extends).
    size_t skipped = 0;
    auto zdec = [&skipped](const std::string &extra, const std::string &path) {
        std::string r = ZipUnicodePathExtraField::decode(extra, path);
        if (!utf8_valid(r)) { ++skipped; return; }
        printf("zdec %s %s %s\n", hex(extra).c_str(), hex(path).c_str(), hex(r).c_str());
    };
    for (const char *u : names)
        for (const char *p : names) {
            std::string e = ZipUnicodePathExtraField::encode(u, p);
            zdec(e, p);
            zdec(std::string("\x01\x00\x02\x00xy", 6) + e, p);
            zdec(e + "\x75\x70", p);
            if (!e.empty()) zdec(e.substr(0, e.size() - 1), p);
        }
    const char bytes[] = {'\x75', '\x70', '\x01', '\x00', '\x05', '\x06', '\x07', '\x80', '\xff', 'a', 'b', '\x02'};
    for (int k = 0; k < 600; ++k) {
        std::string e;
        size_t n = rnd() % 24;
        for (size_t i = 0; i < n; ++i) e += bytes[rnd() % sizeof(bytes)];
        zdec(e, rstr("ab", 3));
    }
    // local_tag_name / is_texture_resource_tag
    const char *tags[] = {"", ":", "texture2d", "m:texture2d", "p:texture2dgroup", "texture2dgroup", "a:b:texture2d",
                          "texture2dx", "m:color", "m:colorgroup", "basematerials", "m:", "texture2d:", ":texture2d"};
    for (const char *t : tags)
        printf("tag %s %s %d\n", hex(t).c_str(), hex(local_tag_name(t)).c_str(), int(is_texture_resource_tag(t)));
    for (int k = 0; k < 100; ++k) {
        std::string t = rstr("m:texture2dgroup", 18);
        printf("tag %s %s %d\n", hex(t).c_str(), hex(local_tag_name(t.c_str())).c_str(), int(is_texture_resource_tag(t.c_str())));
    }
    // add_vector<int>, as the exporter writes extruder types, nozzle volume types and filament maps.
    for (int k = 0; k < 100; ++k) {
        std::vector<int> v(rnd() % 6);
        for (int &x : v) x = int(rnd() % 2001) - 1000;
        std::stringstream ss;
        add_vector<int>(ss, v);
        printf("vec %zu", v.size());
        for (int x : v) printf(" %d", x);
        printf(" %s\n", hex(ss.str()).c_str());
    }
    // bbs_join_path_within_dir (boost::filesystem lexically_normal), fixed bases and relative paths, then random.
    const char *bases[] = {"", ".", "/", "/tmp/aux", "/tmp/aux/", "tmp/aux", "a/./b", "a//b", "a/b/..", "/tmp/aux/.", "..", "a/.."};
    const char *rels[] = {"", ".", "..", "x.png", "../x", "a/../../x", "./x", "a/b/../c", "a/..", "/abs", "a//b", "a\\b",
                          "...", "..x", "x/", "x/.", "x/..", "../aux/x", "a/b/../../..", "a/b/../../../aux/x"};
    for (const char *b : bases)
        for (const char *r : rels)
            printf("join %s %s %s\n", hex(b).c_str(), hex(r).c_str(), hex(bbs_join_path_within_dir(b, r)).c_str());
    for (int k = 0; k < 600; ++k) {
        std::string b = rstr("a./", 8), r = rstr("a./\\", 10);
        printf("join %s %s %s\n", hex(b).c_str(), hex(r).c_str(), hex(bbs_join_path_within_dir(b, r)).c_str());
    }
    // boost::filesystem::path::lexically_normal (Filesystem v3, boost's default), then generic_string(), as
    // bbs_join_path_within_dir uses it: fixed paths (root names "//net", trailing separators, dot and dot-dot
    // elements), then random ones.
    const char *norms[] = {"", ".", "..", "/", "//", "///", "//net", "//net/", "//net/a/..", "///a", "/..", "/../a",
                           "a/", "a/.", "a/..", "./", "../..", "a/../..", "../a/..", "a/b/../..", "a//b/./c/", "/./",
                           "a\\b/..", "...", "..a/..", "//net/..", "//net/../a", "/a/../../b"};
    auto norm = [](const std::string &v) {
        printf("norm %s %s\n", hex(v).c_str(), hex(boost::filesystem::path(v).lexically_normal().generic_string()).c_str());
    };
    for (const char *v : norms) norm(v);
    for (int k = 0; k < 1500; ++k) norm(rstr("a./", 10));
    // bbs_encoded_has_dotdot_component, bbs_auxiliary_subpath_safe_for_encoding, bbs_auxiliary_sanitize_after_encoding
    const char *subs[] = {"", ".", "..", "/", "\\", "a", "a/..", "../a", "a/../b", "foo..bar.png", "a/./b", "a//b",
                          "a\\..\\b", "\\a", "/a", "a/", "a/.", "...", "..a", "a..", "a/b/c.png", "\xef\xbc\x8e\xef\xbc\x8e\xef\xbc\x8f" "a"};
    auto dot = [](const std::string &v) {
        printf("dotdot %s %d %d %s\n", hex(v).c_str(), int(bbs_encoded_has_dotdot_component(v)),
               int(bbs_auxiliary_subpath_safe_for_encoding(v)), hex(bbs_auxiliary_sanitize_after_encoding(v)).c_str());
    };
    for (const char *v : subs) dot(v);
    for (int k = 0; k < 800; ++k) dot(rstr("a./\\", 9));
    // bbs_encoded_path_within_dir
    const char *dirs[] = {"", "/tmp/aux", "/tmp/aux/", "aux", "a\\b"};
    for (const char *d : dirs) {
        for (const char *v : subs) {
            std::string sd(d), p1 = sd + "/" + v, p2 = sd + "\\" + v, p3 = sd + v;
            for (const std::string &p : {p1, p2, p3, std::string(v)})
                printf("within %s %s %d\n", hex(sd).c_str(), hex(p).c_str(), int(bbs_encoded_path_within_dir(sd, p)));
        }
        for (int k = 0; k < 60; ++k) {
            std::string sd(d), p = (rnd() % 2 ? sd : std::string()) + rstr("a./\\", 8);
            printf("within %s %s %d\n", hex(sd).c_str(), hex(p).c_str(), int(bbs_encoded_path_within_dir(sd, p)));
        }
    }
    // bbs_auxiliary_shorten_subpath_for_max_path: short and over-long paths.
    for (int k = 0; k < 40; ++k) {
        std::string d = "/tmp/" + std::string(rnd() % 260, 'd'), sub = std::string(rnd() % 120, 'n') + (rnd() % 2 ? ".png" : "");
        printf("shorten %s %s %s\n", hex(d).c_str(), hex(sub).c_str(), hex(bbs_auxiliary_shorten_subpath_for_max_path(d, sub)).c_str());
    }
    // PlateData's G-code prediction and weight strings.
    for (int k = 0; k < 20; ++k) {
        PlateData pd;
        pd.gcode_prediction = rstr("0123456789", 6);
        pd.gcode_weight = rstr("0123456789.", 6);
        printf("plate %s %s %s %s\n", hex(pd.gcode_prediction).c_str(), hex(pd.gcode_weight).c_str(),
               hex(pd.get_gcode_prediction_str()).c_str(), hex(pd.get_gcode_weight_str()).c_str());
    }
    // modify_import_color (:4389-4405) over the three corner indices of a triangle, as the importer calls it.
    for (int k = 0; k < 120; ++k) {
        int c[3];
        for (int &v : c) v = int(rnd() % 7) - 3;
        printf("color %d %d %d ->", c[0], c[1], c[2]);
        modify_import_color(c, 3);
        printf(" %d %d %d\n", c[0], c[1], c[2]);
    }
    // check_painting_version (:4558-4562): throws version_error with the message when the loaded version is newer.
    for (int k = 0; k < 40; ++k) {
        unsigned loaded = unsigned(rnd() % 5), highest = unsigned(rnd() % 5);
        std::string msg = "version " + std::to_string(rnd() % 100);
        std::string what = "-";
        try {
            check_painting_version(loaded, highest, msg);
        } catch (const version_error &e) {
            what = hex(e.what());
        }
        printf("paint %u %u %s %s\n", loaded, highest, hex(msg).c_str(), what.c_str());
    }
    printf("skipped %zu\n", skipped);
    return 0;
}
