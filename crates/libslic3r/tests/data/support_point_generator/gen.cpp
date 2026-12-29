// The pin's SupportPointGenerator (SupportPointGenerator.cpp 88-155) on cubes with preloaded
// points (execute -> point projection) and on four layer sequences (make_layers): writes
// parallel.txt. Compile with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/
// flags.make, plus -I<repository root>) and link with its link line in place of main.cpp.o.
// Exercise the pinned generator's parallel projections through execute(),
// and inspect its intermediate island records as formed by make_layers.
#include "libslic3r/SLA/SupportPointGenerator.cpp"
#include "libslic3r/TriangleMesh.hpp"
#include <atomic>
#include <cstdint>
#include <cstring>
#include <iostream>

using namespace Slic3r;
using namespace Slic3r::sla;

static uint32_t bits(float v)
{
    uint32_t u;
    std::memcpy(&u, &v, sizeof u);
    return u;
}

int main()
{
    indexed_triangle_set triangles = its_make_cube(8.,8.,4.);
    IndexedMesh mesh(triangles);
    for (unsigned n : {0, 1, 17, 65, 137}) {
        std::atomic<unsigned> checks(0);
        SupportPointGenerator gen(mesh, {}, [&]{++checks;}, [](int){});
        for (unsigned i=0; i<n; ++i) {
            float x = i%7 == 0 ? -1.f : 0.75f + (i%6);
            float z = -1.f + (i%16)*0.5f;
            gen.output().emplace_back(x, 2.25f, z, 0.25f+(i%3)*0.125f, i%2 != 0);
        }
        gen.execute(std::vector<ExPolygons>(2), {0.125f,0.25f});
        std::cout << "points " << n << ' ' << checks << '\n';
        for(const auto &p : gen.output()) {
            std::cout << bits(p.pos.x()) << ' ' << bits(p.pos.y()) << ' ' << bits(p.pos.z()) << ' '
                      << bits(p.head_front_radius) << ' ' << p.is_new_island << '\n';
        }
    }
    for (int n : {2, 9, 33, 66}) {
        std::atomic<unsigned> checks(0);
        std::vector<ExPolygons> slices(n);
        std::vector<float> heights;
        for (int i=0; i<n; ++i) {
            heights.push_back((i+1)*0.125f);
            if (i%5==3) continue;
            int x=(i%3)*150000;
            auto rect=[](int x,int y,int w,int h){
                return ExPolygon(Polygon({Point(x,y),Point(x+w,y),Point(x+w,y+h),Point(x,y+h)}));
            };
            slices[i].push_back(rect(x,0,1500000,1000000));
            slices[i].push_back(rect(x,2000000,10000,10000));
            if(i%3==0) slices[i].push_back(rect(x,3000000,300000,500000));
        }
        auto layers = make_layers(slices, heights, [&]{++checks;});
        std::cout << "layers " << n << ' ' << checks << '\n';
        for (const auto &l : layers) {
            std::cout << l.layer_id << ' ' << bits(float(l.print_z)) << ' ' << l.islands.size() << '\n';
            for (const auto &s : l.islands) {
                std::cout << bits(s.centroid.x()) << ' ' << bits(s.centroid.y()) << ' ' << bits(s.area) << ' '
                          << bits(s.zlevel) << ' ' << s.islands_below.size() << ' ' << s.islands_above.size() << '\n';
            }
        }
    }
}
