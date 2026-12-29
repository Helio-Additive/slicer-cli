// Vectors for tests/sla_print_cfg_native_parity.rs (R1041): SLAPrint.cpp 31-115, the engine's own compiled
// is_zero_elevation, make_support_cfg, builtin_pad_cfg, make_pad_cfg and validate_pad, on SLAPrintObjectConfig
// defaults with random values. Each case prints the values it set (K lines: key and the value as text),
// then Z (is_zero_elevation), S (every SupportTreeConfig member), P (every PadConfig member) and V
// (validate_pad of an empty and of a one-triangle pad).
#include "libslic3r/SLAPrint.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
// SLAPrint.cpp's translation unit references four symbols of SLA/Hollowing.cpp, which the engine's build
// leaves out (OpenVDB); nothing here calls them. Link-only definitions:
namespace Slic3r { namespace sla {
void InteriorDeleter::operator()(Interior *) {}
indexed_triangle_set &get_mesh(Interior &) { static indexed_triangle_set m; return m; }
const indexed_triangle_set &get_mesh(const Interior &) { static indexed_triangle_set m; return m; }
InteriorPtr generate_interior(const TriangleMesh &, const HollowingConfig &, const JobController &) { return {}; }
bool DrainHole::operator==(const DrainHole &) const { return false; }
} }
using namespace Slic3r;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void setf(ConfigOptionFloat &o, const char *key, double scale)
{
    if (xs() % 4 == 0) return; // keep the default
    o.value = (xs() % 8 == 0) ? 0. : rd() * scale;
    std::printf("K %s %.17g\n", key, o.value);
}
static void setb(ConfigOptionBool &o, const char *key)
{
    if (xs() % 4 == 0) return;
    o.value = (xs() & 1) != 0;
    std::printf("K %s %d\n", key, int(o.value));
}
int main()
{
    for (int c = 0; c < 400; ++c) {
        SLAPrintObjectConfig cfg;
        std::printf("C %d\n", c);
        setb(cfg.supports_enable, "supports_enable");
        setf(cfg.support_head_front_diameter, "support_head_front_diameter", 2.);
        setf(cfg.support_pillar_diameter, "support_pillar_diameter", 3.);
        if (xs() % 4) { cfg.support_small_pillar_diameter_percent.value = rd() * 100.; std::printf("K support_small_pillar_diameter_percent %.17g%%\n", cfg.support_small_pillar_diameter_percent.value); }
        setf(cfg.support_head_penetration, "support_head_penetration", 1.);
        setf(cfg.support_head_width, "support_head_width", 5.);
        setf(cfg.support_object_elevation, "support_object_elevation", 10.);
        setf(cfg.support_critical_angle, "support_critical_angle", 90.);
        setf(cfg.support_max_bridge_length, "support_max_bridge_length", 30.);
        setf(cfg.support_max_pillar_link_distance, "support_max_pillar_link_distance", 30.);
        if (xs() % 4) {
            static const char *names[] = { "zigzag", "cross", "dynamic" };
            int m = int(xs() % 3);
            cfg.support_pillar_connection_mode.value = SLAPillarConnectionMode(m);
            std::printf("K support_pillar_connection_mode %s\n", names[m]);
        }
        setb(cfg.support_buildplate_only, "support_buildplate_only");
        setf(cfg.support_pillar_widening_factor, "support_pillar_widening_factor", 1.);
        setf(cfg.support_base_diameter, "support_base_diameter", 10.);
        setf(cfg.support_base_height, "support_base_height", 3.);
        setf(cfg.support_base_safety_distance, "support_base_safety_distance", 1.);
        if (xs() % 4) { cfg.support_max_bridges_on_pillar.value = int(xs() % 50); std::printf("K support_max_bridges_on_pillar %d\n", cfg.support_max_bridges_on_pillar.value); }
        setb(cfg.pad_enable, "pad_enable");
        setb(cfg.pad_around_object, "pad_around_object");
        setb(cfg.pad_around_object_everywhere, "pad_around_object_everywhere");
        setf(cfg.pad_object_gap, "pad_object_gap", 10.);
        setf(cfg.pad_object_connector_width, "pad_object_connector_width", 1.);
        setf(cfg.pad_object_connector_stride, "pad_object_connector_stride", 20.);
        setf(cfg.pad_object_connector_penetration, "pad_object_connector_penetration", 1.);
        setf(cfg.pad_wall_thickness, "pad_wall_thickness", 30.);
        setf(cfg.pad_wall_slope, "pad_wall_slope", 90.);
        setf(cfg.pad_max_merge_distance, "pad_max_merge_distance", 60.);
        setf(cfg.pad_wall_height, "pad_wall_height", 30.);
        setf(cfg.pad_brim_size, "pad_brim_size", 30.);
        std::printf("Z %d\n", int(is_zero_elevation(cfg)));
        sla::SupportTreeConfig s = make_support_cfg(cfg);
        std::printf("S %d", int(s.enabled));
        pd(s.head_front_radius_mm); pd(s.head_penetration_mm); pd(s.head_back_radius_mm); pd(s.head_fallback_radius_mm);
        pd(s.head_width_mm);
        std::printf(" %d %d", int(s.pillar_connection_mode), int(s.ground_facing_only));
        pd(s.pillar_widening_factor); pd(s.base_radius_mm); pd(s.base_height_mm); pd(s.bridge_slope);
        pd(s.max_bridge_length_mm); pd(s.max_pillar_link_distance_mm); pd(s.object_elevation_mm);
        pd(s.pillar_base_safety_distance_mm);
        std::printf(" %u\n", s.max_bridges_on_pillar);
        sla::PadConfig p = make_pad_cfg(cfg);
        std::printf("P");
        pd(p.wall_thickness_mm); pd(p.wall_height_mm); pd(p.max_merge_dist_mm); pd(p.wall_slope); pd(p.brim_size_mm);
        pd(p.embed_object.object_gap_mm); pd(p.embed_object.stick_stride_mm); pd(p.embed_object.stick_width_mm);
        pd(p.embed_object.stick_penetration_mm);
        std::printf(" %d %d\n", int(p.embed_object.enabled), int(p.embed_object.everywhere));
        sla::PadConfig::EmbedObject e = builtin_pad_cfg(cfg);
        std::printf("B");
        pd(e.object_gap_mm); pd(e.stick_stride_mm); pd(e.stick_width_mm); pd(e.stick_penetration_mm);
        std::printf(" %d %d\n", int(e.enabled), int(e.everywhere));
        indexed_triangle_set empty_pad, pad;
        pad.vertices = { Vec3f(0.f, 0.f, 0.f), Vec3f(1.f, 0.f, 0.f), Vec3f(0.f, 1.f, 0.f) };
        pad.indices = { Vec3i(0, 1, 2) };
        std::printf("V %d %d\n", int(validate_pad(empty_pad, p)), int(validate_pad(pad, p)));
    }
    return 0;
}
