// Vectors for tests/orient_candidates_native_parity.rs (R1042): Orient.cpp AutoOrienter::quantize_vec3f (113-116),
// add_supplements (289-298) and remove_duplicates (304-322), members of a class defined in the .cpp (the pin's
// translation unit is compiled here with the engine's flags), on an orienter of a cube whose candidate list is
// replaced by random unit-ish vectors with near duplicates and zeros.
// Q lines: a vector and its quantization; C lines: the candidates in, the tolerance, the list after
// add_supplements, the list after remove_duplicates. Floats as %08x, the tolerance as %016llx.
#include "Orient.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x510E527FADE682D1ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pv(const std::vector<Slic3r::Vec3f> &vs) { std::printf(" %zu", vs.size()); for (auto &v : vs) { pf(v.x()); pf(v.y()); pf(v.z()); } }
int main()
{
    using namespace Slic3r;
    TriangleMesh cube(its_make_cube(10., 20., 30.));
    orientation::AutoOrienter ao(&cube);
    for (int c = 0; c < 2000; ++c) {
        Vec3f v(float((rd() - 0.5) * 4.), float((rd() - 0.5) * 4.), float((rd() - 0.5) * 4.));
        Vec3f q = ao.quantize_vec3f(v);
        std::printf("Q"); pf(v.x()); pf(v.y()); pf(v.z()); pf(q.x()); pf(q.y()); pf(q.z()); std::printf("\n");
    }
    for (int c = 0; c < 400; ++c) {
        std::vector<Vec3f> in;
        int n = int(xs() % 30);
        for (int k = 0; k < n; ++k) {
            int kind = int(xs() % 6);
            if (kind == 0 && !in.empty()) { Vec3f b = in[xs() % in.size()]; in.push_back(b + Vec3f(float((rd() - 0.5) * 1e-6), float((rd() - 0.5) * 1e-6), 0.f)); }
            else if (kind == 1) in.emplace_back(0.f, 0.f, float((rd() - 0.5) * 1e-8));
            else if (kind == 2) in.emplace_back(0.70710678f, 0.f, -0.70710678f);
            else { Vec3f r(float(rd() - 0.5), float(rd() - 0.5), float(rd() - 0.5)); in.push_back(r.normalized()); }
        }
        double tol = (c % 2) ? 0.0000001 : std::pow(10., -int(1 + xs() % 6));
        ao.orientations = in;
        ao.add_supplements();
        std::vector<Vec3f> sup = ao.orientations;
        ao.remove_duplicates(tol);
        std::printf("C"); pv(in); pd(tol); pv(sup); pv(ao.orientations); std::printf("\n");
    }
    return 0;
}
