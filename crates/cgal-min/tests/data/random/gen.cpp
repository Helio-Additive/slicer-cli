// Native vectors for crates/cgal-min/tests/random_native_parity.rs: CGAL 5.4's CGAL::Random
// (Random(seed), its random_value, get_double(), get_int(lower, upper)) and
// Random_points_on_sphere_3<Epick::Point_3>(1., rng) as Point_inside_vertical_ray_cast draws its
// ray directions (seed 1340818006). Lines: "seed <s> <random_value>", then "d <bits>" per double,
// "i <lower> <upper> <value>" per int, then "p <x> <y> <z>" per sphere point.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Random.h>
#include <CGAL/point_generators_3.h>
#include <cstdint>
#include <cstdio>
#include <cstring>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

int main()
{
    const unsigned seeds[] = {1340818006u, 0u, 1u, 12345u, 2147483647u, 4000000000u};
    for (unsigned s : seeds) {
        CGAL::Random rg(s);
        std::printf("seed %u\n", s);
        for (int k = 0; k < 200; ++k) {
            int kind = k % 3;
            if (kind == 0) std::printf("d %llx\n", bits(rg.get_double()));
            else if (kind == 1) { int lo = -(k % 7), hi = lo + 1 + (k * 37) % 5000; std::printf("i %d %d %d\n", lo, hi, rg.get_int(lo, hi)); }
            else std::printf("r %llx\n", bits(rg.get_double(-2.5, 7.0)));
        }
    }
    CGAL::Random rg(1340818006);
    CGAL::Random_points_on_sphere_3<K::Point_3> random_point(1., rg);
    for (int k = 0; k < 4000; ++k) {
        K::Point_3 p = *random_point++;
        std::printf("p %llx %llx %llx\n", bits(p.x()), bits(p.y()), bits(p.z()));
    }
    return 0;
}
