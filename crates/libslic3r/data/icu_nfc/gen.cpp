// Generates nfc.txt beside it: the NFC data of the ICU that slicer_cli's boost.locale normalizes with
// (utils.cpp normalize_utf8_nfc: boost::locale::normalize(src, norm_nfc) on the ICU backend), read through
// icu::Normalizer2::getNFCInstance(). utils.rs normalize_utf8_nfc decomposes, reorders and composes with it.
//
// Build: compile with ICU's include directory and link libicuuc and libicudata (the ICU the slicer_cli build
// links, as target/parity-tools/build.sh does), e.g.
//   c++ -std=c++17 -I<icu>/include gen.cpp -L<icu>/lib -licuuc -licudata -o gen && ./gen > nfc.txt
//
// Format: a first line `# ICU <version> Unicode <version>`, then one line per code point that has a non-zero
// canonical combining class or a raw canonical decomposition (Hangul syllables excepted: they decompose and
// compose arithmetically), in code point order:
//   <cp hex> <ccc> [<decomposition code points, hex, comma-separated> [c]]
// `-` stands for no decomposition. A trailing `c` marks a two code point decomposition (a, b) for which
// composePair(a, b) gives the code point back: the canonical composition pairs (exclusions and singletons
// have no `c`).
#include <unicode/normalizer2.h>
#include <unicode/uchar.h>
#include <unicode/unistr.h>
#include <unicode/uvernum.h>
#include <cstdio>
#include <vector>
int main() {
    UErrorCode err = U_ZERO_ERROR;
    const icu::Normalizer2 *nfc = icu::Normalizer2::getNFCInstance(err);
    if (U_FAILURE(err)) return 1;
    std::printf("# ICU %s Unicode %s\n", U_ICU_VERSION, U_UNICODE_VERSION);
    for (UChar32 cp = 0; cp <= 0x10FFFF; ++cp) {
        if (cp >= 0xD800 && cp <= 0xDFFF) continue;     // surrogates
        if (cp >= 0xAC00 && cp <= 0xD7A3) continue;     // Hangul syllables: arithmetic
        uint8_t ccc = nfc->getCombiningClass(cp);
        icu::UnicodeString d;
        bool has = nfc->getRawDecomposition(cp, d);
        if (ccc == 0 && ! has) continue;
        std::printf("%X %u", unsigned(cp), unsigned(ccc));
        if (has) {
            std::vector<UChar32> cps;
            for (int32_t i = 0; i < d.length(); i = d.moveIndex32(i, 1)) cps.push_back(d.char32At(i));
            std::printf(" ");
            for (size_t i = 0; i < cps.size(); ++i) std::printf("%s%X", i ? "," : "", unsigned(cps[i]));
            if (cps.size() == 2 && nfc->composePair(cps[0], cps[1]) == cp) std::printf(" c");
        } else
            std::printf(" -");
        std::printf("\n");
    }
    return 0;
}
