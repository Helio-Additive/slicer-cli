// Native vectors for crates/cgal-min/tests/boost_unordered_native_parity.rs: the order of iteration
// of Boost's closed-addressing tables as CGAL 5.4's corefinement instantiates them
// (Corefinement/intersection_impl.h 196-197: boost::unordered_set<Surface_mesh::Face_index> and
// boost::unordered_map<Surface_mesh::Edge_index, Face_set>), after random sequences of insert,
// operator[], erase(key) and erase(begin()). Key ranges from 8 to 6,000 make the tables grow
// through several prime sizes and past one 64-bucket group, so the group list's order shows.
// Each line: "case <n> <ops>" then per op its code and key, then after every op batch the
// iteration order ("it <bucket_count> <size> <keys...>").
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// and Boost 1.90 headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <boost/unordered_map.hpp>
#include <boost/unordered_set.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using FD = Mesh::Face_index;
using ED = Mesh::Edge_index;
using HD = Mesh::Halfedge_index;
using Face_set = boost::unordered_set<FD>;
using Edge_to_faces = boost::unordered_map<ED, Face_set>;

static uint64_t g_state = 0xB0057ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }

int main()
{
    const unsigned ranges[] = {8, 20, 60, 130, 300, 700, 2000, 6000};
    int case_id = 0;
    // sets of faces
    for (unsigned range : ranges)
        for (int rep = 0; rep < 6; ++rep) {
            Face_set s;
            int nops = 50 + int(lcg() % (3 * range + 50));
            std::string out;
            char buf[64];
            for (int i = 0; i < nops; ++i) {
                unsigned r = lcg() % 100;
                unsigned k = lcg() % range;
                if (r < 65) { s.insert(FD(k)); std::snprintf(buf, sizeof buf, " i %u", k); }
                else if (r < 85) { s.erase(FD(k)); std::snprintf(buf, sizeof buf, " e %u", k); }
                else { if (!s.empty()) s.erase(s.begin()); std::snprintf(buf, sizeof buf, " b 0"); }
                out += buf;
                if (i % (17 + range / 2) == 16 || i + 1 == nops) {
                    std::snprintf(buf, sizeof buf, " it %zu %zu", s.bucket_count(), s.size());
                    out += buf;
                    for (FD f : s) { std::snprintf(buf, sizeof buf, " %u", (unsigned) f.idx()); out += buf; }
                    out += " ;";
                }
            }
            std::printf("set %d%s\n", case_id++, out.c_str());
        }
    // maps of edges to sets of faces (operator[] then insert into the set)
    for (unsigned range : ranges)
        for (int rep = 0; rep < 6; ++rep) {
            Edge_to_faces m;
            int nops = 50 + int(lcg() % (3 * range + 50));
            std::string out;
            char buf[64];
            for (int i = 0; i < nops; ++i) {
                unsigned r = lcg() % 100;
                unsigned e = lcg() % range;
                unsigned f = lcg() % 40;
                if (r < 75) { m[ED(HD(2 * e))].insert(FD(f)); std::snprintf(buf, sizeof buf, " i %u %u", e, f); }
                else if (r < 90) { auto it = m.find(ED(HD(2 * e))); if (it != m.end()) it->second.erase(FD(f)); std::snprintf(buf, sizeof buf, " f %u %u", e, f); }
                else { m.erase(ED(HD(2 * e))); std::snprintf(buf, sizeof buf, " e %u 0", e); }
                out += buf;
                if (i % (23 + range / 2) == 22 || i + 1 == nops) {
                    std::snprintf(buf, sizeof buf, " it %zu %zu", m.bucket_count(), m.size());
                    out += buf;
                    for (auto& kv : m) {
                        std::snprintf(buf, sizeof buf, " %u:%zu", (unsigned) kv.first.idx(), kv.second.size());
                        out += buf;
                        for (FD fd : kv.second) { std::snprintf(buf, sizeof buf, ",%u", (unsigned) fd.idx()); out += buf; }
                    }
                    out += " ;";
                }
            }
            std::printf("map %d%s\n", case_id++, out.c_str());
        }
    return 0;
}
