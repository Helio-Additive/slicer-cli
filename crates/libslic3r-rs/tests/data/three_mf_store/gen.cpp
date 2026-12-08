// The pin's Format/3mf.cpp store_3mf and load_3mf on one Model: every archive entry the exporter writes (its text in
// hex) and what the importer gives back from that file (config, objects, instances, volumes). Writes pin.3mf beside
// vectors.txt. Build against the engine build's libslic3r; run with the data directory as the argument.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#include <algorithm>
#include <miniz.h>
#include "libslic3r/Model.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Format/3mf.hpp"

using namespace Slic3r;

static indexed_triangle_set box_its(double sx, double sy, double sz, float ox, float oy, float oz) {
    indexed_triangle_set its = its_make_cube(sx, sy, sz);
    for (auto &v : its.vertices) v += Vec3f(ox, oy, oz);
    return its;
}

static void print_hex(const std::string &s) {
    if (s.empty()) { printf("-"); return; }
    for (unsigned char c : s) printf("%02x", c);
}

static void print_matrix(const char *tag, const Transform3d &t) {
    printf("%s", tag);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c) printf(" %.17g", t.matrix()(r, c));
    printf("\n");
}

static void print_config(const char *tag, const ModelConfig &config) {
    std::vector<std::string> keys = config.keys();
    std::sort(keys.begin(), keys.end());
    printf("%s %d", tag, (int)keys.size());
    for (const std::string &key : keys) printf(" %s=%s", key.c_str(), config.opt_serialize(key).c_str());
    printf("\n");
}

int main(int argc, char **argv) {
    std::string dir = argc > 1 ? argv[1] : ".";
    std::string path = dir + "/pin.3mf";
    Model model;
    {
        ModelObject *ob = model.add_object();
        ob->name = "box";
        ob->input_file = "box.stl";
        ob->config.set_key_value("layer_height", new ConfigOptionFloat(0.12));
        ModelVolume *v = ob->add_volume(TriangleMesh(box_its(10., 20., 30., 5.f, -3.f, 2.f)));
        v->name = "box_v";
        v->config.set_key_value("wall_loops", new ConfigOptionInt(3));
        ModelInstance *i0 = ob->add_instance();
        i0->set_offset(Vec3d(20., 30., 15.));
        i0->set_rotation(Vec3d(0., 0., 0.5));
        ModelInstance *i1 = ob->add_instance();
        i1->set_offset(Vec3d(-40., 10., 15.));
        // R1046: a layer height profile and two layer config ranges (Slic3r_PE_layer_heights_profile.txt,
        // Slic3r_PE_layer_config_ranges.txt).
        ob->layer_height_profile.set(std::vector<double>{0., 0.2, 10., 0.3, 30., 0.2});
        ModelConfig &r0 = ob->layer_config_ranges[{2.0, 5.5}];
        r0.set_key_value("layer_height", new ConfigOptionFloat(0.1));
        r0.set_key_value("wall_loops", new ConfigOptionInt(3));
        ModelConfig &r1 = ob->layer_config_ranges[{10.25, 12.125}];
        r1.set_key_value("sparse_infill_density", new ConfigOptionPercent(30));
    }
    {
        ModelObject *ob = model.add_object();
        ob->name = "two";
        ModelVolume *p = ob->add_volume(TriangleMesh(box_its(4., 4., 4., 0.f, 0.f, 0.f)));
        p->name = "part";
        ModelVolume *m = ob->add_volume(TriangleMesh(box_its(2., 3., 1., 1.f, 1.f, 1.f)), ModelVolumeType::PARAMETER_MODIFIER);
        m->name = "modifier";
        m->set_offset(Vec3d(1.5, -0.5, 0.25));
        m->config.set_key_value("sparse_infill_density", new ConfigOptionPercent(40));
        ob->add_instance()->set_offset(Vec3d(60., 60., 2.));
    }
    DynamicPrintConfig config;
    config.set_key_value("layer_height", new ConfigOptionFloat(0.2));
    config.set_key_value("wall_loops", new ConfigOptionInt(2));
    config.set_key_value("filament_colour", new ConfigOptionStrings({"#FF0000", "#00FF00"}));
    bool stored = store_3mf(path.c_str(), &model, &config, false);
    printf("store %d\n", stored ? 1 : 0);

    mz_zip_archive archive;
    std::memset(&archive, 0, sizeof(archive));
    if (mz_zip_reader_init_file(&archive, path.c_str(), 0)) {
        mz_uint n = mz_zip_reader_get_num_files(&archive);
        for (mz_uint k = 0; k < n; ++k) {
            mz_zip_archive_file_stat stat;
            mz_zip_reader_file_stat(&archive, k, &stat);
            size_t size = 0;
            void *data = mz_zip_reader_extract_to_heap(&archive, k, &size, 0);
            std::string text = data ? std::string((const char *)data, size) : std::string();
            if (data) mz_free(data);
            printf("entry %s ", stat.m_filename);
            print_hex(text);
            printf("\n");
        }
        mz_zip_reader_end(&archive);
    }

    Model loaded;
    DynamicPrintConfig loaded_config;
    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Enable);
    bool ok = load_3mf(path.c_str(), loaded_config, substitutions, &loaded, false);
    printf("load %d objects %d\n", ok ? 1 : 0, (int)loaded.objects.size());
    {
        std::vector<std::string> keys = loaded_config.keys();
        std::sort(keys.begin(), keys.end());
        printf("config %d", (int)keys.size());
        for (const std::string &key : keys) printf(" %s=%s", key.c_str(), loaded_config.opt_serialize(key).c_str());
        printf("\n");
    }
    for (const ModelObject *ob : loaded.objects) {
        printf("object %s volumes %d instances %d\n", ob->name.c_str(), (int)ob->volumes.size(), (int)ob->instances.size());
        print_config("object_config", ob->config);
        for (const ModelInstance *inst : ob->instances) print_matrix("instance", inst->get_matrix());
        for (const ModelVolume *v : ob->volumes) {
            const TriangleMesh &mesh = v->mesh();
            BoundingBoxf3 bb = mesh.bounding_box();
            printf("volume %s type %d facets %d vertices %d bbox %.17g %.17g %.17g %.17g %.17g %.17g\n", v->name.c_str(),
                   (int)v->type(), (int)mesh.facets_count(), (int)mesh.its.vertices.size(), bb.min.x(), bb.min.y(),
                   bb.min.z(), bb.max.x(), bb.max.y(), bb.max.z());
            print_config("volume_config", v->config);
            print_matrix("volume_matrix", v->get_matrix());
            printf("source %s %d %d %.17g %.17g %.17g\n", v->source.input_file.empty() ? "-" : v->source.input_file.c_str(),
                   v->source.object_idx, v->source.volume_idx, v->source.mesh_offset.x(), v->source.mesh_offset.y(),
                   v->source.mesh_offset.z());
        }
    }
    // R1046: handle_legacy_project_loaded (3mf.cpp 3244-3253) on the config load_3mf is given: brim_object_gap from
    // elefant_foot_compensation when absent, unchanged when present.
    for (int with_gap = 0; with_gap < 2; ++with_gap) {
        DynamicPrintConfig legacy;
        legacy.set_key_value("elefant_foot_compensation", new ConfigOptionFloat(0.15));
        if (with_gap)
            legacy.set_key_value("brim_object_gap", new ConfigOptionFloat(0.3));
        Model again;
        ConfigSubstitutionContext subs(ForwardCompatibilitySubstitutionRule::Enable);
        load_3mf(path.c_str(), legacy, subs, &again, false);
        std::vector<std::string> keys = legacy.keys();
        std::sort(keys.begin(), keys.end());
        printf("legacy %d", with_gap);
        for (const std::string &key : keys) printf(" %s=%s", key.c_str(), legacy.opt_serialize(key).c_str());
        printf("\n");
    }
    return 0;
}
