// Native vectors for tests/normalize_utf8_nfc_native_parity.rs: the pin's Slic3r::normalize_utf8_nfc (utils.cpp,
// boost::locale::normalize(src, norm_nfc) with a locale generated from the environment, here C.UTF-8, on the ICU
// backend) over (1) every code point but the surrogates, as a one-character string: the lines `S` list those
// whose NFC differs from the input, the others are their own NFC; (2) random strings of starters, combining marks
// of many classes, precomposed letters, Hangul jamo and syllables, composition exclusions, singletons and
// characters that compose with a following starter.
// Build against the slicer_cli build tree's flags; run with LANG=C.UTF-8 and no arguments, output on stdout.
#include "libslic3r/Utils.hpp"
#include <cinttypes>
#include <cstdio>
#include <string>
#include <vector>
using namespace Slic3r;
static uint64_t g = 0xF1357AEA2E62A9C5ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static void utf8(std::string &s, uint32_t cp) {
    if (cp < 0x80) s += char(cp);
    else if (cp < 0x800) { s += char(0xC0 | (cp >> 6)); s += char(0x80 | (cp & 0x3F)); }
    else if (cp < 0x10000) { s += char(0xE0 | (cp >> 12)); s += char(0x80 | ((cp >> 6) & 0x3F)); s += char(0x80 | (cp & 0x3F)); }
    else { s += char(0xF0 | (cp >> 18)); s += char(0x80 | ((cp >> 12) & 0x3F)); s += char(0x80 | ((cp >> 6) & 0x3F)); s += char(0x80 | (cp & 0x3F)); }
}
static void hex(const std::string &s) { for (unsigned char c : s) std::printf("%02x", c); if (s.empty()) std::printf("-"); }
int main() {
    // (1) every code point
    for (uint32_t cp = 1; cp <= 0x10FFFF; ++cp) {
        if (cp >= 0xD800 && cp <= 0xDFFF) continue;
        std::string s;
        utf8(s, cp);
        std::string n = normalize_utf8_nfc(s.c_str());
        if (n != s) { std::printf("S %X ", unsigned(cp)); hex(n); std::printf("\n"); }
    }
    // (2) random strings from a pool of ranges
    const uint32_t ranges[][2] = {
        {0x41, 0x5A}, {0x61, 0x7A}, {0x30, 0x39}, {0xC0, 0x17F}, {0x1E00, 0x1EFF},            // Latin, precomposed
        {0x300, 0x36F}, {0x1AB0, 0x1ACE}, {0x1DC0, 0x1DFF}, {0x20D0, 0x20F0}, {0xFE20, 0xFE2F}, // combining marks
        {0x591, 0x5C7}, {0x610, 0x61A}, {0x64B, 0x65F}, {0x93C, 0x94D}, {0x9BC, 0x9D7},        // Hebrew, Arabic, Indic marks
        {0x915, 0x939}, {0x9A1, 0x9AF}, {0xB47, 0xB57}, {0xBC6, 0xBD7}, {0xCC6, 0xCD6},        // Indic letters, two-part vowels
        {0xF71, 0xF84}, {0x1100, 0x1112}, {0x1161, 0x1175}, {0x11A8, 0x11C2}, {0xAC00, 0xAC30}, // Tibetan, Hangul jamo, syllables
        {0xD7A0, 0xD7A3}, {0x370, 0x3FF}, {0x1F00, 0x1FFF}, {0x400, 0x4FF}, {0x958, 0x95F},    // Greek, Cyrillic, exclusions
        {0x2126, 0x212B}, {0xF900, 0xF90F}, {0x2F800, 0x2F80F}, {0x1D15E, 0x1D164}, {0x1D1BB, 0x1D1C0}, // singletons, CJK compat, music
        {0x3099, 0x309A}, {0x304B, 0x3069}, {0x30AB, 0x30C9}, {0x1F600, 0x1F64F}, {0x4E00, 0x4E10},   // kana with voicing, emoji, CJK
        {0x110B9, 0x110BA}, {0x11099, 0x110AB}, {0x1133E, 0x11357}, {0x11347, 0x1134C}, {0x0, 0x0}};
    const int nr = int(sizeof(ranges) / sizeof(ranges[0])) - 1;
    for (int k = 0; k < 15000; ++k) {
        std::string s;
        int len = 1 + int(xs() % 10);
        for (int i = 0; i < len; ++i) {
            const auto &r = ranges[xs() % nr];
            utf8(s, r[0] + uint32_t(xs() % (r[1] - r[0] + 1)));
        }
        std::string n = normalize_utf8_nfc(s.c_str());
        std::printf("R ");
        hex(s);
        std::printf(" ");
        hex(n);
        std::printf("\n");
    }
    return 0;
}
