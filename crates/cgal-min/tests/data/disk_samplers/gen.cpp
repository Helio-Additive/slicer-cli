// Native vectors for crates/cgal-min/tests/disk_samplers_native_parity.rs: CGAL 5.4's
// Surface_mesh_segmentation/internal/Disk_samplers.h (Vogel_disk_sampling with and without uniform
// weights, Polar_disk_sampling, Concentric_disk_sampling) for 1 to 150 points, built with the
// engine's compile line (clang folds each sample's cos and sin into __sincos_stret). Built with
// CGAL 5.4's headers (build.sh). Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include <boost/tuple/tuple.hpp>
#include <CGAL/Surface_mesh_segmentation/internal/Disk_samplers.h>

typedef boost::tuple<double, double, double> T;
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static void pr(const char *tag, std::size_t n, const std::vector<T> &s) {
    std::printf("%s %zu %zu", tag, n, s.size());
    for (auto &t : s) std::printf(" %llx %llx %llx", bits(t.get<0>()), bits(t.get<1>()), bits(t.get<2>()));
    std::printf("\n");
}

int main() {
    for (std::size_t n = 1; n <= 150; ++n) {
        std::vector<T> a, b, c, d;
        CGAL::internal::Vogel_disk_sampling<T>()(n, std::back_inserter(a));
        CGAL::internal::Vogel_disk_sampling<T, true>()(n, std::back_inserter(b));
        CGAL::internal::Polar_disk_sampling<T>()(n, std::back_inserter(c));
        CGAL::internal::Concentric_disk_sampling<T>()(n, std::back_inserter(d));
        pr("V", n, a);
        pr("U", n, b);
        pr("P", n, c);
        pr("K", n, d);
    }
    return 0;
}
