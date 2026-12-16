// Generator of the vectors of tests/validate.rs: Print::validate() of Print.cpp at the pin
// (references/SnapmakerOrca/src/libslic3r; the override layer has no copy of it) after Print::apply() twice.
//
// Build as tests/data/g_code_processor/gen.cpp says, then:
//
//   ./gen vectors.txt && gzip -9 -n < vectors.txt > $DATA/validate.txt.gz
//
// The vectors in this directory were made on macOS arm64 with Apple clang. The cases come from a fixed sequence of
// numbers. One case:
//
//   case <filaments> <is a printer of Bambu Lab>
//   set <key> <value>             a value of the full configuration, over the defaults of the options of FullPrintConfig
//   object <name>                 an object, with
//   ocfg <key> <value>            its configuration
//   range <from> <to> <layer height>        a height range
//   profile <z height ...>        its drawn layer heights
//   volume <type> <x y z> <size x y z> <has painted enforcers>      a box, with its values `v <key> <value>`
//   instance <x y z> <rotation x y z>
//   error <type> <opt_key> <text>           what Print::validate() returned; an empty option is "-", a line end "\n"
//   param <text>                            one of its parameters
//   warning <opt_key> <text>                the warning
//   polygon <x y ...>             one of the hulls that stand too close
//   tall <height> <x y ...>       one of the hulls that are too tall
//   end

#include "libslic3r/Print.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <cstdio>
#include <string>
#include <vector>

#include <boost/log/core.hpp>

using namespace Slic3r;

struct Random
{
    uint64_t s;
    uint32_t next()
    {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return uint32_t(s >> 33);
    }
    uint32_t below(uint32_t n) { return next() % n; }
    template<class T> const T &of(const std::vector<T> &v) { return v[below(uint32_t(v.size()))]; }
};

static FILE *out;

static std::string escaped(const std::string &text)
{
    std::string line;
    for (char c : text)
        if (c == '\n')
            line += "\\n";
        else
            line += c;
    return line;
}

struct Choice
{
    const char *key;
    uint32_t    one_in;
    std::vector<std::string> values;
};

// The values of a group are changed together in one case of three, each of them in one case of `one_in`.
static const std::vector<std::vector<Choice>> groups = {
    // a print by object
    { { "extruder_clearance_radius", 2, { "10", "25.5", "47", "65" } },
      { "extruder_clearance_height_to_rod", 2, { "8", "20", "40" } },
      { "extruder_clearance_height_to_lid", 2, { "12", "30", "140" } },
      { "nozzle_height", 2, { "2.5", "4", "10", "40" } },
      { "print_sequence", 1, { "by object", "by object", "by object", "by layer" } } },
    // the skirt of every object
    { { "skirt_type", 1, { "perobject", "perobject", "combined" } },
      { "skirt_loops", 2, { "0", "1", "2", "5" } },
      { "skirt_distance", 2, { "0", "2", "7.3" } },
      { "skirt_height", 2, { "0", "1", "3", "80" } },
      { "draft_shield", 3, { "disabled", "enabled" } },
      { "initial_layer_line_width", 2, { "0", "0.5", "120%" } },
      { "print_sequence", 2, { "by object" } } },
    // the bed
    { { "bed_exclude_area", 1, { "0x0,30x0,30x30,0x30", "0x0,40x0,40x200,0x200", "100x100,100x140,160x140,160x100" } } },
    { { "printable_height", 1, { "9.9", "10", "20", "20.1", "39.95", "250" } }, { "precise_z_height", 3, { "1" } } },
    { { "spiral_mode", 1, { "1" } } },
    // the prime tower
    { { "enable_prime_tower", 1, { "1" } },
      { "wipe_tower_x", 2, { "10", "60", "110.5" } },
      { "wipe_tower_y", 2, { "20", "70", "140" } },
      { "prime_tower_width", 2, { "20", "35", "60.5" } },
      { "wipe_tower_rotation_angle", 3, { "1", "30", "90" } },
      { "prime_volume", 2, { "15", "45", "90.7" } },
      { "filament_minimal_purge_on_wipe_tower", 2, { "5", "15,80" } },
      { "flush_multiplier", 3, { "0.3", "1.7" } },
      { "single_extruder_multi_material", 2, { "0", "1" } },
      { "purge_in_prime_tower", 2, { "0", "1" } },
      { "ooze_prevention", 4, { "1" } },
      { "wipe_tower_filament", 4, { "1", "2" } },
      { "timelapse_type", 4, { "0", "1" } } },
    { { "timelapse_type", 1, { "1" } } },
    { { "use_relative_e_distances", 1, { "0", "0", "1" } },
      { "gcode_flavor", 2, { "marlin", "klipper", "reprapfirmware", "marlin2", "repetier" } },
      { "before_layer_change_gcode", 2, { "", "G92 E0", "M117 x\\nG92 E0.0 ; reset\\n", "G92 E1" } },
      { "layer_change_gcode", 2, { "", " g92e.0;", "G1 X0\\nG92 E0", "; G92 E0" } } },
    // the supports
    { { "enable_support", 1, { "1" } },
      { "support_type", 1, { "normal(auto)", "tree(auto)", "tree(manual)", "normal(manual)" } },
      { "support_style", 2, { "default", "grid", "organic", "organic", "tree_hybrid" } },
      { "support_base_pattern", 1, { "default", "rectilinear", "honeycomb", "lightning", "hollow" } },
      { "tree_support_wall_count", 2, { "0", "1", "2" } },
      { "tree_support_branch_diameter_organic", 2, { "0.5", "0.8", "1", "2" } },
      { "tree_support_tip_diameter", 2, { "0.4", "0.8", "1.5" } },
      { "support_line_width", 2, { "0", "0.1", "0.45", "110%", "2.4" } },
      { "support_filament", 2, { "0", "1", "2" } },
      { "support_interface_filament", 2, { "0", "1", "2" } } },
    { { "raft_layers", 1, { "1", "2", "3" } }, { "support_filament", 2, { "1", "2" } }, { "support_interface_filament", 2, { "1", "2" } } },
    // the layer heights and the line widths
    { { "layer_height", 2, { "0.1", "0.3", "0.45", "0.7" } }, { "initial_layer_print_height", 2, { "0.1", "0.3", "0.45", "0.7" } } },
    { { "line_width", 3, { "0", "0.1", "0.4", "50%", "2.1", "600%" } },
      { "inner_wall_line_width", 4, { "0", "0.2", "0.4", "40%", "2.1" } },
      { "outer_wall_line_width", 4, { "0", "0.2", "0.4", "40%", "2.1" } },
      { "sparse_infill_line_width", 4, { "0", "0.2", "0.4", "40%", "2.1" } },
      { "internal_solid_infill_line_width", 4, { "0", "0.2", "0.4", "40%", "2.1" } },
      { "top_surface_line_width", 4, { "0", "0.2", "0.4", "40%", "2.1" } },
      { "skin_infill_line_width", 4, { "0.5", "0.2", "0.4", "40%", "2.1" } },
      { "skeleton_infill_line_width", 4, { "0.5", "0.2", "0.4", "40%", "2.1" } } },
    // the plate
    { { "curr_bed_type", 1, { "Cool Plate", "Engineering Plate", "High Temp Plate", "Textured PEI Plate" } },
      { "cool_plate_temp", 2, { "0", "35", "35,0" } },
      { "eng_plate_temp", 2, { "0", "60,0" } },
      { "hot_plate_temp", 2, { "0", "60,0,60" } },
      { "textured_plate_temp", 2, { "0,0", "60" } } },
    // the limits of the printer
    { { "default_jerk", 1, { "0", "1", "9", "30" } },
      { "outer_wall_jerk", 3, { "1", "9", "40" } },
      { "inner_wall_jerk", 3, { "1", "9", "40" } },
      { "top_surface_jerk", 3, { "9", "40,1" } },
      { "travel_jerk", 3, { "9", "12" } },
      { "machine_max_jerk_x", 2, { "9,9", "12,5", "30" } },
      { "machine_max_jerk_y", 2, { "9,9", "12,5", "30" } },
      { "default_junction_deviation", 3, { "0", "0.02", "0.3" } },
      { "machine_max_junction_deviation", 3, { "0.01", "0.1" } } },
    { { "default_jerk", 2, { "0" } },
      { "default_acceleration", 1, { "0", "500", "10000", "25000" } },
      { "inner_wall_acceleration", 3, { "500", "25000" } },
      { "bridge_acceleration", 3, { "50%", "90000" } },
      { "sparse_infill_acceleration", 3, { "100%", "90000" } },
      { "internal_solid_infill_acceleration", 3, { "100%", "90000" } },
      { "initial_layer_acceleration", 3, { "500", "25000" } },
      { "first_layer_travel_acceleration", 2, { "100%", "250%", "25000" } },
      { "travel_acceleration", 2, { "500", "10000", "25000" } },
      { "machine_max_acceleration_extruding", 2, { "0", "5000", "20000", "30000" } },
      { "machine_max_acceleration_travel", 2, { "0", "5000", "20000", "30000" } },
      { "gcode_flavor", 2, { "marlin", "klipper", "reprapfirmware", "marlin2", "repetier" } } },
    { { "default_junction_deviation", 1, { "0.3", "0.05" } }, { "machine_max_junction_deviation", 2, { "0.01", "0.1", "0" } } },
    { { "precise_outer_wall", 1, { "0", "1", "1" } }, { "wall_sequence", 1, { "inner wall/outer wall", "outer wall/inner wall", "inner-outer-inner wall" } } },
    // the filaments
    { { "nozzle_diameter", 1, { "0.4,0.6,0.4", "0.4,0.4,0.2", "0.4,0.4005,0.4", "0.8,0.8,0.8", "0.4,0.40000001,0.4" } } },
    { { "filament_diameter", 1, { "1.75,2.85,1.75", "1.75,1.8,1.75", "1.75,1.75,1.5" } } },
    { { "filament_shrink", 1, { "100%", "99%", "99%,100%,99%", "101%,101%,101%" } }, { "filament_shrinkage_compensation_z", 2, { "100%", "98%", "98%,98%,98%", "98%,100%,98%" } },
      { "printable_height", 2, { "10.1", "15.5", "20.2", "39.95" } } },
};

static void set(DynamicPrintConfig &config, const char *tag, const std::string &key, const std::string &value)
{
    config.set_deserialize_strict(key, value);
    fprintf(out, "%s %s %s\n", tag, key.c_str(), value.c_str());
}

static void one_case(Random &r)
{
    const uint32_t filaments = 1 + r.below(3);
    const bool     bbl       = r.below(5) == 0;
    fprintf(out, "case %u %d\n", filaments, int(bbl));

    DynamicPrintConfig config;
    for (const std::string &key : FullPrintConfig::defaults().keys())
        config.option(key, true);
    auto of_every_filament = [&](const std::string &value) {
        std::string values = value;
        for (uint32_t i = 1; i < filaments; ++i)
            values += "," + value;
        return values;
    };
    set(config, "set", "nozzle_diameter", of_every_filament("0.4"));
    set(config, "set", "filament_diameter", of_every_filament("1.75"));
    set(config, "set", "filament_colour", of_every_filament("#FFFFFF"));
    set(config, "set", "max_layer_height", of_every_filament("0.3"));
    set(config, "set", "printable_height", "250");
    set(config, "set", "printable_area", "0x0,200x0,200x200,0x200");
    set(config, "set", "before_layer_change_gcode", "G92 E0");
    set(config, "set", "hot_plate_temp", "60");
    set(config, "set", "cool_plate_temp", "35");
    std::string flush;
    for (uint32_t i = 0; i < filaments; ++i)
        for (uint32_t j = 0; j < filaments; ++j)
            flush += (flush.empty() ? "" : ",") + std::string(i == j ? "0" : j == 0 ? "140" : "280");
    set(config, "set", "flush_volumes_matrix", flush);

    for (const std::vector<Choice> &group : groups)
        if (r.below(6) == 0)
            for (const Choice &choice : group)
                if (r.below(choice.one_in) == 0) {
                    std::string value = r.of(choice.values);
                    // The printer and the filaments have as many places as there are filaments.
                    const std::string key = choice.key;
                    if (key == "nozzle_diameter" || key == "filament_diameter") {
                        size_t end = 0;
                        for (uint32_t i = 0; i < filaments; ++i)
                            end = value.find(',', end + (i ? 1 : 0));
                        value = value.substr(0, end);
                    }
                    set(config, "set", key, value);
                }

    Model model;
    for (uint32_t i = 0, n = 1 + r.below(3); i < n; ++i) {
        ModelObject *object = model.add_object();
        object->name        = "o" + std::to_string(i + 1);
        fprintf(out, "object %s\n", object->name.c_str());
        DynamicPrintConfig values;
        if (r.below(3) == 0)
            set(values, "ocfg", "extruder", std::to_string(1 + r.below(filaments)));
        if (r.below(12) == 0)
            set(values, "ocfg", "layer_height", "0.15");
        if (r.below(12) == 0)
            set(values, "ocfg", "raft_layers", "2");
        if (r.below(8) == 0)
            set(values, "ocfg", "enable_support", "1");
        if (r.below(12) == 0)
            set(values, "ocfg", "line_width", "0.15");
        object->config.assign_config(values);
        static const std::vector<double> sizes = { 8, 10, 15.3, 20, 20.05, 39.9, 40.1 };
        const Vec3d size(r.of(sizes), r.of(sizes), r.of(sizes));
        if (r.below(8) == 0) {
            const double height = r.below(2) ? 0.2 : 0.1;
            fprintf(out, "range 2 6 %.17g\n", height);
            object->layer_config_ranges[{ 2., 6. }].set_key_value("layer_height", new ConfigOptionFloat(height));
        }
        if (r.below(8) == 0) {
            const double top = r.below(2) ? 0.2 : 0.28;
            const std::vector<double> profile{ 0., 0.2, 0.2, 0.2, size.z() / 2, 0.2, size.z(), top };
            fprintf(out, "profile");
            for (double value : profile)
                fprintf(out, " %.17g", value);
            fprintf(out, "\n");
            object->layer_height_profile.set(profile);
        }
        for (uint32_t v = 0, m = 1 + r.below(2) * r.below(2); v < m; ++v) {
            const ModelVolumeType type = v == 0 ? ModelVolumeType::MODEL_PART :
                r.below(2) ? ModelVolumeType::PARAMETER_MODIFIER : r.below(2) ? ModelVolumeType::SUPPORT_ENFORCER : ModelVolumeType::MODEL_PART;
            const Vec3d at   = v == 0 ? Vec3d(0., 0., 0.) : Vec3d(r.below(6), r.below(6), 0.);
            const Vec3d box  = v == 0 ? size : Vec3d(12., 6., 7.);
            const bool  paint = r.below(10) == 0;
            fprintf(out, "volume %d %g %g %g %.17g %.17g %.17g %d\n", int(type), at.x(), at.y(), at.z(), box.x(), box.y(), box.z(), int(paint));
            ModelVolume *volume = object->add_volume(TriangleMesh(its_make_cube(box.x(), box.y(), box.z())), type, false);
            volume->set_offset(at);
            if (paint)
                volume->supported_facets.set_triangle_from_string(0, "4");
            DynamicPrintConfig volume_values;
            if (v > 0 && r.below(2))
                set(volume_values, "v", "extruder", std::to_string(1 + r.below(filaments)));
            if (v > 0 && r.below(3) == 0)
                set(volume_values, "v", "wall_loops", "5");
            if (v > 0 && r.below(3) == 0)
                set(volume_values, "v", "sparse_infill_line_width", "0.18");
            if (v > 0 && r.below(3) == 0)
                set(volume_values, "v", "sparse_infill_density", "40%");
            volume->config.assign_config(volume_values);
        }
        for (uint32_t k = 0, m = 1 + r.below(3) / 2; k < m; ++k) {
            const Vec3d at(10. + r.below(1600) / 10., 10. + r.below(1600) / 10., 0.);
            static const std::vector<double> angles = { 0., 0., 0., 0.3, 1.5707963267948966, -2.1 };
            const Vec3d turn(0., 0., r.of(angles));
            fprintf(out, "instance %.17g %.17g %.17g %.17g %.17g %.17g\n", at.x(), at.y(), at.z(), turn.x(), turn.y(), turn.z());
            ModelInstance *instance = object->add_instance();
            instance->set_offset(at);
            instance->set_rotation(turn);
        }
    }

    Print print;
    print.is_BBL_printer() = bbl;
    print.set_plate_index(0);
    print.set_plate_origin(Vec3d(0., 0., 0.));
    // Twice, as the front end applies (src/cli_plate_print.cpp): the first finds the filaments of the objects, from which the
    // second takes the compensation of their shrinkage.
    print.apply(model, config);
    print.apply(model, config);

    StringObjectException                  warning{};
    Polygons                               polygons;
    std::vector<std::pair<Polygon, float>> height_polygons;
    StringObjectException                  error;
    std::string                            thrown;
    error.type = STRING_EXCEPT_NOT_DEFINED;
    bool returned = true;
    try {
        error = print.validate(&warning, &polygons, &height_polygons);
    } catch (const std::exception &e) {
        fprintf(out, "thrown %s\n", escaped(e.what()).c_str());
        returned = false;
    }
    auto key = [](const std::string &opt_key) { return opt_key.empty() ? "-" : opt_key.c_str(); };
    if (returned && !error.string.empty()) {
        // The type has no value where the check does not set one.
        const bool typed = error.type >= STRING_EXCEPT_FILAMENT_NOT_MATCH_BED_TYPE && error.type <= STRING_EXCEPT_OBJECT_COLLISION_IN_LAYER_PRINT;
        fprintf(out, "error %d %s %s\n", typed ? int(error.type) : 0, key(error.opt_key), escaped(error.string).c_str());
        for (const std::string &param : error.params)
            fprintf(out, "param %s\n", param.c_str());
    }
    if (!warning.string.empty())
        fprintf(out, "warning %s %s\n", key(warning.opt_key), escaped(warning.string).c_str());
    auto points = [](const Polygon &polygon) {
        for (const Point &point : polygon.points)
            fprintf(out, " %lld %lld", (long long) point.x(), (long long) point.y());
        fprintf(out, "\n");
    };
    for (const Polygon &polygon : polygons) {
        fprintf(out, "polygon");
        points(polygon);
    }
    for (const auto &[polygon, height] : height_polygons) {
        fprintf(out, "tall %.9g", height);
        points(polygon);
    }
    fprintf(out, "end\n");
}

int main(int argc, char **argv)
{
    if (argc < 2)
        return 2;
    boost::log::core::get()->set_logging_enabled(false);
    out = fopen(argv[1], "wb");
    Random r{ 20261215 };
    for (int i = 0; i < 2500; ++i)
        one_case(r);
    fclose(out);
    return 0;
}
