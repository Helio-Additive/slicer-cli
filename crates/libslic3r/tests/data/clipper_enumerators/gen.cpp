// Vectors for tests/clipper_enumerators_native_parity.rs (R1053): the enumerators and the integer and point types of
// the pin's clipper as slicer_cli compiles it: src/clipper/clipper.hpp (namespace ClipperLib) and its XYZ build
// clipper_z.hpp (namespace ClipperLib_Z, CLIPPERLIB_USE_XYZ).
// Build: slicer_cli's compile flags and its link line with this file in place of main.cpp.o (the round's build.sh
// recipe). Run: gen > vectors.txt
// Lines: <namespace> <name> <value>
#include "libslic3r/ClipperUtils.hpp"
#include "clipper/clipper_z.hpp"
#include <cstdio>
#include <type_traits>
// the pin puts both builds into namespace Slic3r (CLIPPERLIB_NAMESPACE_PREFIX)
using namespace Slic3r;
#define E(ns, x) std::printf(#ns " " #x " %d\n", int(ns::x))
#define T(ns)                                                                                              \
    std::printf(#ns " sizeof_cInt %zu\n", sizeof(ns::cInt));                                              \
    std::printf(#ns " cInt_is_signed %d\n", std::is_signed<ns::cInt>::value ? 1 : 0);                     \
    std::printf(#ns " sizeof_IntPoint %zu\n", sizeof(ns::IntPoint));                                      \
    std::printf(#ns " IntPoint_coordinates %zu\n", sizeof(ns::IntPoint) / sizeof(ns::cInt))
#define ALL(ns)                                                                                            \
    E(ns, ctIntersection); E(ns, ctUnion); E(ns, ctDifference); E(ns, ctXor);                             \
    E(ns, ptSubject); E(ns, ptClip);                                                                       \
    E(ns, pftEvenOdd); E(ns, pftNonZero); E(ns, pftPositive); E(ns, pftNegative);                         \
    E(ns, jtSquare); E(ns, jtRound); E(ns, jtMiter);                                                       \
    E(ns, etClosedPolygon); E(ns, etClosedLine); E(ns, etOpenButt); E(ns, etOpenSquare); E(ns, etOpenRound); \
    T(ns)
int main()
{
    ALL(ClipperLib);
    ALL(ClipperLib_Z);
    // the scoped spellings the engine also writes (NSVGUtils.cpp 503-522, CutSurface.cpp 3516)
    E(ClipperLib, EndType::etOpenButt); E(ClipperLib, EndType::etOpenRound); E(ClipperLib, EndType::etOpenSquare);
    E(ClipperLib, JoinType::jtMiter); E(ClipperLib, JoinType::jtRound); E(ClipperLib, JoinType::jtSquare);
    E(ClipperLib, PolyFillType::pftEvenOdd);
    return 0;
}
