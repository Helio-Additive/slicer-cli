// Native vectors for crates/cgal-min/tests/disk_samplers_native_parity.rs: CGAL 5.4's
// Surface_mesh_segmentation/internal/Disk_samplers.h (Vogel_disk_sampling with and without uniform
// weights, Polar_disk_sampling, Concentric_disk_sampling) for 1 to 150 points, built with the
// engine's compile line (clang folds each sample's cos and sin into __sincos_stret). Built with
// CGAL 5.4's headers (build.sh). Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <cstdint>
#include <cstdio>
#include <cmath>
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

// The pin's Concentric_disk_sampling (Disk_samplers.h 214-250) evaluates cos(Q) and sin(Q) of one
// argument; clang folds the pair into one __sincos_stret call, whose result differs by an ulp
// from separate cos / sin calls on some angles. This replica of the same loop reads Q through a
// volatile so the two calls stay separate; "KD n k x y" lines give its x and y where they differ
// from the pin's sample k of the "K n" line (a finding, not a pass, in the test).
static void concentric_separate_calls(std::size_t number_of_points, const std::vector<T> &pin) {
    const std::size_t number_of_points_sqrt = static_cast<std::size_t>(std::sqrt(static_cast<double>(number_of_points)));
    const double fraction = (number_of_points_sqrt == 1) ? 0.0 : 2.0 / (number_of_points_sqrt - 1);
    std::size_t k = 0;
    for (std::size_t i = 0; i < number_of_points_sqrt; ++i)
        for (std::size_t j = 0; j < number_of_points_sqrt; ++j, ++k) {
            double w1 = -1 + i * fraction;
            double w2 = -1 + j * fraction;
            double R, Q;
            if (w1 == 0 && w2 == 0) { R = 0; Q = 0; }
            else if (w1 > -w2) { if (w1 > w2) { R = w1; Q = (w2 / w1); } else { R = w2; Q = (2 - w1 / w2); } }
            else { if (w1 < w2) { R = -w1; Q = (4 + w2 / w1); } else { R = -w2; Q = (6 - w1 / w2); } }
            Q *= (CGAL_PI / 4.0);
            volatile double vq = Q;
            const double c = std::cos(vq);
            const double s = std::sin(vq);
            const double x = R * c, y = R * s;
            if (bits(x) != bits(pin[k].get<0>()) || bits(y) != bits(pin[k].get<1>()))
                std::printf("KD %zu %zu %llx %llx\n", number_of_points, k, bits(x), bits(y));
        }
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
        concentric_separate_calls(n, d);
    }
    return 0;
}
