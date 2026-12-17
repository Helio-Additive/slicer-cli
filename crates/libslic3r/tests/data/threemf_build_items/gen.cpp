// R1041 (#55 step 2): what the pin's 3MF load makes of each build item. For each file, Model::read_from_file
// (Model.cpp 306-491, bbs_3mf.cpp `_load_model_from_file`: one ModelObject per build item, one instance each) and per
// object its first instance's model parts in the world frame: `instance matrix * volume matrix` applied to the
// volume's float vertices (Transform3d, then cast to float as TriangleMesh::transform stores them), the counts and the
// bounding box of those vertices, as `%a`.
//
//   gen <temporary dir> <path>...   (the temporary dir is where load_bbs_3mf puts its backup)
//
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o, against the pinned libslic3r; cubes.3mf and cube_tee.3mf are slicer_cli's own
// `--slice 1 --export-3mf` of two Cube_25.6 and of a cube and the support pillar under a slab.
#include <cstdio>
#include <string>
#include <algorithm>
#include "libslic3r/Model.hpp"
#include "libslic3r/Format/bbs_3mf.hpp"
#include "libslic3r/Utils.hpp"

using namespace Slic3r;

int main(int argc, char **argv) {
    if (argc < 3) return 2;
    set_temporary_dir(argv[1]);
    for (int a = 2; a < argc; ++a) {
        std::string path = argv[a];
        ConfigSubstitutionContext subs(ForwardCompatibilitySubstitutionRule::EnableSilent);
        DynamicPrintConfig config;
        Model model = Model::read_from_file(path, &config, &subs, LoadStrategy::LoadModel | LoadStrategy::LoadConfig);
        std::string name = path.substr(path.find_last_of('/') + 1);
        printf("file %s %zu\n", name.c_str(), model.objects.size());
        for (const ModelObject *o : model.objects) {
            const ModelInstance *inst = o->instances.front();
            size_t nv = 0, nf = 0;
            float mn[3] = {1e30f, 1e30f, 1e30f}, mx[3] = {-1e30f, -1e30f, -1e30f};
            for (const ModelVolume *v : o->volumes) {
                if (!v->is_model_part()) continue;
                const Transform3d m = inst->get_matrix() * v->get_matrix();
                for (const stl_vertex &p : v->mesh().its.vertices) {
                    const Vec3f w = (m * p.cast<double>()).cast<float>();
                    for (int k = 0; k < 3; ++k) { mn[k] = std::min(mn[k], w[k]); mx[k] = std::max(mx[k], w[k]); }
                }
                nv += v->mesh().its.vertices.size();
                nf += v->mesh().its.indices.size();
            }
            printf("obj %zu %zu %zu %a %a %a %a %a %a\n", o->instances.size(), nv, nf, mn[0], mn[1], mn[2], mx[0], mx[1], mx[2]);
        }
    }
    return 0;
}
