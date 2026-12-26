// Vectors for tests/conflict_checker_paths_native_parity.rs: ConflictChecker.cpp 145-161 getExtrusionPathsFromEntity
// on random nested ExtrusionEntityCollections (paths, multi-paths, loops and collections, three levels deep), run by the
// pin's own function (the pin's GCode/ConflictChecker.cpp is included). Built with slicer_cli's compile flags
// (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line in place of main.cpp.o:
//   sh target/parity-tools/build.sh <abs path of this gen.cpp> <abs path of the binary>
// then `<binary> > vectors.txt; gzip -9n vectors.txt`. Each case: the tree in prefix order ("C n", "P role npts x y ...", "M k" / "L k"
// followed by k paths), then "E count" and per flattened path its role index and points.
#include "libslic3r/GCode/ConflictChecker.cpp"
#include <cstdio>
#include <cstdint>

using namespace Slic3r;

static uint64_t s = 0x2545F4914F6CDD1DULL;
static uint32_t lcg() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(s >> 33); }
static int64_t rnd(int64_t lo, int64_t hi) { return lo + int64_t(lcg() % uint32_t(hi - lo + 1)); }

static const ExtrusionRole ROLES[5] = {erPerimeter, erExternalPerimeter, erInternalInfill, erSupportMaterial, erGapFill};

static ExtrusionPath rnd_path(std::string &out)
{
    int role = int(rnd(0, 4));
    ExtrusionPath path(ROLES[role]);
    int n = int(rnd(2, 5));
    out += "P " + std::to_string(role) + " " + std::to_string(n);
    for (int i = 0; i < n; ++i) {
        Point p(rnd(-500000, 500000), rnd(-500000, 500000));
        path.polyline.points.push_back(p);
        out += " " + std::to_string(p.x()) + " " + std::to_string(p.y());
    }
    out += "\n";
    return path;
}

static void rnd_collection(ExtrusionEntityCollection &c, int depth, std::string &out)
{
    int n = int(rnd(0, 4));
    out += "C " + std::to_string(n) + "\n";
    for (int i = 0; i < n; ++i) {
        int kind = int(rnd(0, depth < 3 ? 3 : 2));
        if (kind == 0) {
            c.append(rnd_path(out));
        } else if (kind == 1 || kind == 2) {
            int k = int(rnd(1, 3));
            out += std::string(kind == 1 ? "M " : "L ") + std::to_string(k) + "\n";
            ExtrusionPaths paths;
            for (int j = 0; j < k; ++j) paths.push_back(rnd_path(out));
            if (kind == 1)
                c.append(ExtrusionMultiPath(paths));
            else
                c.append(ExtrusionLoop(paths));
        } else {
            ExtrusionEntityCollection child;
            rnd_collection(child, depth + 1, out);
            c.append(child);
        }
    }
}

static int role_index(ExtrusionRole r)
{
    for (int i = 0; i < 5; ++i)
        if (ROLES[i] == r) return i;
    return -1;
}

int main()
{
    const int cases = 600;
    printf("%d\n", cases);
    for (int c = 0; c < cases; ++c) {
        std::string tree;
        ExtrusionEntityCollection root;
        rnd_collection(root, 0, tree);
        ExtrusionPaths paths;
        getExtrusionPathsFromEntity(&root, paths);
        printf("%s", tree.c_str());
        printf("E %zu\n", paths.size());
        for (const ExtrusionPath &p : paths) {
            printf("%d %zu", role_index(p.role()), p.polyline.points.size());
            for (const Point &pt : p.polyline.points) printf(" %lld %lld", (long long)pt.x(), (long long)pt.y());
            printf("\n");
        }
    }
    return 0;
}
