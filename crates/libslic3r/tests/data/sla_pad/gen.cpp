// Vectors for tests/sla_pad_native_parity.rs (R1041): SLA/Pad.hpp 64-80 PadConfig::bottom_offset,
// wing_distance, full_height, required_elevation and Pad.cpp 526-536 PadConfig::validate on random
// configurations (Q lines), and Pad.cpp 516-524 sla::create_pad (the engine's compiled function) on
// support / model blueprints (X blocks: the configuration, the blueprints, the output mesh).
#include "libslic3r/SLA/Pad.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static sla::PadConfig rand_cfg()
{
    sla::PadConfig c;
    c.wall_thickness_mm = 0.2 + rd() * 3.;
    c.wall_height_mm = (xs() % 3 == 0) ? 0. : rd() * 5.;
    c.max_merge_dist_mm = 1. + rd() * 60.;
    c.wall_slope = (10. + rd() * 80.) * PI / 180.;
    c.brim_size_mm = (xs() % 5 == 0) ? 0.05 : rd() * 10.;
    c.embed_object.enabled = (xs() % 3) == 0;
    c.embed_object.everywhere = (xs() & 1) != 0;
    c.embed_object.object_gap_mm = 0.5 + rd() * 3.;
    c.embed_object.stick_stride_mm = 2. + rd() * 15.;
    c.embed_object.stick_width_mm = 0.1 + rd();
    c.embed_object.stick_penetration_mm = rd() * 0.5;
    return c;
}
static void print_cfg(const sla::PadConfig &c)
{
    std::printf("G");
    pd(c.wall_thickness_mm); pd(c.wall_height_mm); pd(c.max_merge_dist_mm); pd(c.wall_slope); pd(c.brim_size_mm);
    pd(c.embed_object.object_gap_mm); pd(c.embed_object.stick_stride_mm); pd(c.embed_object.stick_width_mm); pd(c.embed_object.stick_penetration_mm);
    std::printf(" %d %d\n", int(c.embed_object.enabled), int(c.embed_object.everywhere));
}
static void print_expolys(const char *tag, const ExPolygons &ps)
{
    std::printf("%s %zu\n", tag, ps.size());
    for (const ExPolygon &e : ps) {
        std::printf("E %zu", e.contour.size());
        for (const Point &p : e.contour.points) std::printf(" %lld %lld", (long long)p.x(), (long long)p.y());
        std::printf("\n");
    }
}
static ExPolygon rect(double cx, double cy, double w, double h)
{
    ExPolygon e;
    e.contour.points = { Point(scaled(cx - w / 2), scaled(cy - h / 2)), Point(scaled(cx + w / 2), scaled(cy - h / 2)),
                         Point(scaled(cx + w / 2), scaled(cy + h / 2)), Point(scaled(cx - w / 2), scaled(cy + h / 2)) };
    return e;
}
static ExPolygon circle(double cx, double cy, double r, int n)
{
    ExPolygon e;
    for (int i = 0; i < n; ++i) e.contour.points.emplace_back(scaled(cx + r * std::cos(2. * PI * i / n)), scaled(cy + r * std::sin(2. * PI * i / n)));
    return e;
}
int main()
{
    for (int c = 0; c < 500; ++c) {
        sla::PadConfig cfg = rand_cfg();
        print_cfg(cfg);
        std::printf("Q");
        pd(cfg.bottom_offset()); pd(cfg.wing_distance()); pd(cfg.full_height()); pd(cfg.required_elevation());
        std::printf(" |%s|\n", cfg.validate().c_str());
    }
    for (int c = 0; c < 20; ++c) {
        sla::PadConfig cfg = rand_cfg();
        cfg.brim_size_mm = 1. + rd() * 5.;
        ExPolygons model, sup;
        int nm = 1 + int(xs() % 3);
        for (int i = 0; i < nm; ++i)
            model.emplace_back((xs() & 1) ? rect((rd() - 0.5) * 60., (rd() - 0.5) * 60., 5. + rd() * 30., 5. + rd() * 30.)
                                          : circle((rd() - 0.5) * 60., (rd() - 0.5) * 60., 3. + rd() * 15., 12 + int(xs() % 40)));
        int ns = (c % 4 == 0) ? 0 : int(5 + xs() % 30);
        for (int i = 0; i < ns; ++i) sup.emplace_back(circle((rd() - 0.5) * 80., (rd() - 0.5) * 80., 0.3 + rd(), 8 + int(xs() % 10)));
        print_cfg(cfg);
        print_expolys("SB", sup);
        print_expolys("MB", model);
        indexed_triangle_set out;
        bool ok = true;
        try { sla::create_pad(sup, model, out, cfg); } catch (...) { ok = false; }
        std::printf("O %d %zu %zu\n", int(ok), out.vertices.size(), out.indices.size());
        for (auto &v : out.vertices) { std::printf("V"); pf(v.x()); pf(v.y()); pf(v.z()); std::printf("\n"); }
        for (auto &f : out.indices) std::printf("F %d %d %d\n", f(0), f(1), f(2));
    }
    return 0;
}
