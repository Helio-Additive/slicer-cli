// Native vectors for tests/clipper_tree_walk_native_parity.rs: ClipperLib (src/clipper of the pin,
// the build without CLIPPERLIB_USE_XYZ): ReversePaths, CleanPolygons(in, out, distance),
// ClipperBase::GetBounds, Clipper::Execute into a PolyTree walked with PolyTree::GetFirst and
// PolyNode::GetNext, and Clipper::Clear followed by GetBounds and another Execute into Paths.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "clipper.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r::ClipperLib;
static uint64_t g = 0xA0761D6478BD642FULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static cInt rc(int64_t s) { return cInt(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static Paths rnd_paths() {
    Paths out;
    int np = 1 + int(xs() % 4);
    for (int i = 0; i < np; ++i) {
        Path p;
        int n = 3 + int(xs() % 12);
        double cx = double(rc(400000)), cy = double(rc(400000)), r = 20000 + double(xs() % 300000);
        for (int k = 0; k < n; ++k) {
            double a = 2. * M_PI * k / n, rr = r * ((k % 2 && xs() % 2) ? 0.4 : 1.0);
            IntPoint q(cInt(std::lround(cx + rr * std::cos(a))), cInt(std::lround(cy + rr * std::sin(a))));
            p.push_back(q);
            if (xs() % 5 == 0) p.push_back(IntPoint(q.x() + cInt(xs() % 3), q.y()));  // a near duplicate
            if (xs() % 7 == 0 && k + 1 < n) {  // a point on the next edge: nearly collinear
                double a2 = 2. * M_PI * (k + 1) / n;
                p.push_back(IntPoint(cInt(std::lround(cx + 0.5 * rr * (std::cos(a) + std::cos(a2)))), cInt(std::lround(cy + 0.5 * rr * (std::sin(a) + std::sin(a2))))));
            }
        }
        if (xs() % 2) ReversePath(p);
        out.push_back(p);
    }
    return out;
}
static void pr_paths(const Paths &ps) {
    std::printf(" %zu", ps.size());
    for (auto &p : ps) { std::printf(" %zu", p.size()); for (auto &q : p) std::printf(" %d %d", int(q.x()), int(q.y())); }
}
int main() {
    for (int c = 0; c < 600; ++c) {
        Paths subj = rnd_paths(), clip = rnd_paths();
        int ct = int(xs() % 4), sf = int(xs() % 4), cf = int(xs() % 4);
        double dist = double(xs() % 6) * 1.415;
        std::printf("C %d %d %d %016" PRIx64, ct, sf, cf, *reinterpret_cast<uint64_t *>(&dist));
        pr_paths(subj);
        pr_paths(clip);
        std::printf(" ->");
        Paths rev = subj;
        ReversePaths(rev);
        pr_paths(rev);
        Paths cleaned(subj.size());
        CleanPolygons(subj, cleaned, dist);
        pr_paths(cleaned);
        Clipper cl;
        cl.AddPaths(subj, ptSubject, true);
        cl.AddPaths(clip, ptClip, true);
        IntRect b = cl.GetBounds();
        std::printf(" | %d %d %d %d", int(b.left), int(b.top), int(b.right), int(b.bottom));
        PolyTree tree;
        bool ok = cl.Execute(ClipType(ct), tree, PolyFillType(sf), PolyFillType(cf));
        std::printf(" | %d %d %d", int(ok), tree.Total(), tree.ChildCount());
        for (PolyNode *n = tree.GetFirst(); n; n = n->GetNext()) {
            std::printf(" [%d %d %d", int(n->IsHole()), int(n->IsOpen()), n->ChildCount());
            pr_paths(Paths{n->Contour});
            std::printf("]");
        }
        cl.Clear();
        IntRect b2 = cl.GetBounds();
        std::printf(" | %d %d %d %d", int(b2.left), int(b2.top), int(b2.right), int(b2.bottom));
        cl.AddPaths(clip, ptSubject, true);
        Paths un;
        bool ok2 = cl.Execute(ctUnion, un, PolyFillType(cf), PolyFillType(cf));
        std::printf(" | %d", int(ok2));
        pr_paths(un);
        std::printf("\n");
    }
    return 0;
}
