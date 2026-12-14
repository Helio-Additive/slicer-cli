// Vectors for tests/zero_gap_contact_pieces_native_parity.rs: PrintObject.cpp's `is_significant_contact_piece`
// (698-707: the piece eroded by erode_r survives and its box exceeds scale_(2) on one axis) and
// `filter_significant_contact_pieces` (709-716) at the pin.
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// One line per case: `<erode_r as 8 hex digits of its float bits> <piece count> (<contour n x y ...> <hole count>
// (<n x y ...>)*)* | <is_significant per piece> <kept count> <index of each kept piece in the input>`.
#include <cstdio>
#include <cstdint>
#include <cstring>
// The two functions are in PrintObject.cpp's anonymous namespace: PrintObject.cpp is included, so its symbols come
// from this file.
#include "libslic3r/PrintObject.cpp"

using namespace Slic3r;

static uint64_t g_state = 0x3C6EF372FE94F82Bull;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static void ppts(const Points &pts)
{
    std::printf(" %d", (int)pts.size());
    for (const Point &p : pts) std::printf(" %lld %lld", (long long)p.x(), (long long)p.y());
}
// A quadrilateral around (cx, cy): a box of half sizes hx, hy with each corner moved by up to `jitter`.
static Polygon rquad(coord_t cx, coord_t cy, coord_t hx, coord_t hy, coord_t jitter, bool cw)
{
    auto j = [jitter]() { return jitter > 0 ? coord_t(lcg() % uint32_t(2 * jitter + 1)) - jitter : coord_t(0); };
    Polygon p;
    p.points = { Point(cx - hx + j(), cy - hy + j()), Point(cx + hx + j(), cy - hy + j()), Point(cx + hx + j(), cy + hy + j()),
                 Point(cx - hx + j(), cy + hy + j()) };
    if (cw) p.reverse();
    return p;
}

int main()
{
    for (int c = 0; c < 1500; ++c) {
        float erode_r = (lcg() % 10 == 0) ? -float(lcg() % 100000) : ((lcg() % 10 == 0) ? 0.f : float(1 + lcg() % 200000) / 1.3f);
        int count = int(lcg() % 4);
        ExPolygons pieces;
        for (int i = 0; i < count; ++i) {
            coord_t cx = coord_t(lcg() % 4000000), cy = coord_t(lcg() % 4000000);
            // half sizes from 0.01 mm to 6 mm, thin pieces often
            coord_t hx = coord_t(1000 + lcg() % 600000), hy = (lcg() % 3 == 0) ? coord_t(1000 + lcg() % 30000) : coord_t(1000 + lcg() % 600000);
            ExPolygon ex;
            ex.contour = rquad(cx, cy, hx, hy, std::min(hx, hy) / 4, false);
            if (lcg() % 3 == 0 && hx > 100000 && hy > 100000)
                ex.holes.push_back(rquad(cx, cy, hx / 2, hy / 2, 0, true));
            pieces.push_back(ex);
        }
        uint32_t bits; std::memcpy(&bits, &erode_r, 4);
        std::printf("%08x %d", (unsigned)bits, count);
        for (const ExPolygon &ex : pieces) {
            ppts(ex.contour.points);
            std::printf(" %d", (int)ex.holes.size());
            for (const Polygon &h : ex.holes) ppts(h.points);
        }
        std::printf(" |");
        for (const ExPolygon &ex : pieces) std::printf(" %d", is_significant_contact_piece(ex, erode_r) ? 1 : 0);
        ExPolygons kept = filter_significant_contact_pieces(pieces, erode_r);
        std::printf(" %d", (int)kept.size());
        for (const ExPolygon &k : kept) {
            int idx = -1;
            for (size_t i = 0; i < pieces.size(); ++i)
                if (pieces[i].contour.points == k.contour.points && pieces[i].holes.size() == k.holes.size()) { idx = int(i); break; }
            std::printf(" %d", idx);
        }
        std::printf("\n");
    }
    return 0;
}
