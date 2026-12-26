// R1036: surface_type_to_color_name of every SurfaceType and of SurfaceType(-1) (Surface.cpp 34-48) and
// export_surface_type_legend_to_svg_box_size (50-53) from the pinned engine.
#include <cinttypes>
#include <cstdio>
#include "libslic3r/Surface.hpp"

using namespace Slic3r;

int main() {
    for (int t = 0; t < int(stCount); ++t) std::printf("%d %s\n", t, surface_type_to_color_name(SurfaceType(t)));
    std::printf("-1 %s\n", surface_type_to_color_name(SurfaceType(-1)));
    Point box = export_surface_type_legend_to_svg_box_size();
    std::printf("box %" PRId64 " %" PRId64 "\n", int64_t(box.x()), int64_t(box.y()));
    return 0;
}
