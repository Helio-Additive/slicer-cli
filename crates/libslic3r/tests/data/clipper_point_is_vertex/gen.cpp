// Native vectors for tests/clipper_point_is_vertex_native_parity.rs: ClipperLib's PointIsVertex(const IntPoint&,
// OutPt*) (clipper.cpp 205-215) of the pin's src/clipper (no CLIPPERLIB_USE_XYZ) over OutPt rings of 1 to 8 points,
// starting anywhere in the ring, for points of the ring and others.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "clipper.hpp"
#include <cstdio>
#include <vector>
namespace Slic3r { namespace ClipperLib { bool PointIsVertex(const IntPoint &Pt, OutPt *pp); } }
using namespace Slic3r::ClipperLib;
static uint64_t g = 0x123456789ABCDEF1ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static cInt rc(int64_t s) { return cInt(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
int main() {
    for (int c = 0; c < 3000; ++c) {
        int n = 1 + int(xs() % 8);
        std::vector<OutPt> ring(n);
        for (int i = 0; i < n; ++i) {
            ring[i].Idx = i;
            ring[i].Pt = IntPoint(rc(50), rc(50));
            ring[i].Next = &ring[(i + 1) % n];
            ring[i].Prev = &ring[(i + n - 1) % n];
        }
        int start = int(xs() % n);
        IntPoint q = (xs() % 2) ? ring[xs() % n].Pt : IntPoint(rc(50), rc(50));
        std::printf("%d", n);
        for (auto &op : ring) std::printf(" %d %d", int(op.Pt.x()), int(op.Pt.y()));
        std::printf(" %d %d %d -> %d\n", start, int(q.x()), int(q.y()), int(PointIsVertex(q, &ring[start])));
    }
    return 0;
}
