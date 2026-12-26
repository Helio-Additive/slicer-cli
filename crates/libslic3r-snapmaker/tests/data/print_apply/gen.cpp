// Generator of the vectors of tests/print_apply.rs: the static functions of PrintApply.cpp at the pin
// (references/SnapmakerOrca/src/libslic3r; the override layer has no copy of it), which this file includes, with
// object_config_from_model_object() and region_config_from_model_volume() of PrintObject.cpp behind them.
//
// Build as tests/data/g_code_processor/gen.cpp says, then:
//
//   ./gen vectors.txt && gzip -9 -n < vectors.txt > $DATA/print_apply.txt.gz
//
// The vectors in this directory were made on macOS arm64 with Apple clang. Two kinds of cases, from a fixed sequence
// of numbers:
//
//   case diffs <plate>            print_config_diffs() and full_print_config_diffs() from one configuration to another
//   cur <key> <value>             a value of the old one, over the defaults of the options of FullPrintConfig
//   new <key> <value>             a value of the new one
//   print <keys>                  what print_config_diffs() returned
//   override <key> <value>        an option it put in filament_overrides
//   full <keys>                   what full_print_config_diffs() returned
//
//   case regions <filaments> <has painted fuzzy skin> <xy contour compensation> <painted filaments>
//   default <key> <value>         a value of the print's PrintRegionConfig
//   object <key> <value>          a value of the object
//   material <key> <value>        a value of the material "m"
//   range <from> <to>             a layer range, with its values `r <key> <value>` after it
//   volume <type> <x y z> <size x y z> <has painted facets> <is of the material>, with its values `v <key> <value>`
//   o <key> <value>               object_config_from_model_object(): an option that is not the default
//   region <id>                   generate_print_object_regions(): a region, with `c <key> <value>` for every option that is
//                                 not the print's
//   layers <from> <to>            a layer range, with
//   vr <volume> <parent> <region>            its volume regions
//   pr <filament> <parent> <region>          its painted regions
//   fr <type> <parent> <region>              its fuzzy skin regions
//   end

#include "libslic3r/PrintApply.cpp"

#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include <boost/log/core.hpp>

using namespace Slic3r;

// PrintObject::object_config_from_model_object() is private; an explicit instantiation may name it.
using ObjectConfigFunction = PrintObjectConfig (*)(const PrintObjectConfig &, const ModelObject &, size_t);
ObjectConfigFunction object_config_from_model_object();
template<ObjectConfigFunction F> struct Access
{
    friend ObjectConfigFunction object_config_from_model_object() { return F; }
};
template struct Access<&PrintObject::object_config_from_model_object>;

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

static std::string number(Random &r)
{
    static const std::vector<std::string> numbers = { "0", "1", "2", "0.2", "0.42", "12.5", "100", "0.001", "0.00001", "220", "150" };
    return r.of(numbers);
}

static std::string item(Random &r, const ConfigOptionDef &def)
{
    switch (int(def.type) & ~int(coVectorType)) {
    case coFloat: return number(r);
    case coInt: return std::to_string(int(r.below(6)));
    case coPercent: return number(r) + "%";
    case coFloatOrPercent: return number(r) + (r.below(2) ? "%" : "");
    case coBool: return r.below(2) ? "1" : "0";
    case coEnum: return def.enum_values[r.below(uint32_t(def.enum_values.size()))];
    default: return "a";
    }
}

static std::string value_of(Random &r, const std::string &key)
{
    const ConfigOptionDef &def = *print_config_def.get(key);
    if (def.type & coVectorType) {
        std::string value;
        for (uint32_t i = 0, n = 1 + r.below(4); i < n; ++i) {
            if (i)
                value += ",";
            value += def.nullable && r.below(3) == 0 ? "nil" : item(r, def);
        }
        return value;
    }
    return item(r, def);
}

static void set(DynamicPrintConfig &config, const char *tag, const std::string &key, const std::string &value)
{
    config.set_deserialize_strict(key, value);
    fprintf(out, "%s %s %s\n", tag, key.c_str(), value.c_str());
}

static void write_keys(const char *tag, const t_config_option_keys &keys)
{
    fprintf(out, "%s", tag);
    for (const std::string &key : keys)
        fprintf(out, " %s", key.c_str());
    fprintf(out, "\n");
}

static void diffs(Random &r)
{
    const int plate = int(r.below(3));
    fprintf(out, "case diffs %d\n", plate);
    static const std::vector<std::string> retract = print_config_def.extruder_retract_keys();
    static const std::vector<std::string> others  = { "wipe_tower_x", "wipe_tower_y", "layer_height", "filament_type", "nozzle_diameter", "travel_speed", "printer_model" };
    // From the definitions: a vector of enums from the static class does not know the names of its values.
    DynamicPrintConfig current;
    for (const std::string &key : FullPrintConfig::defaults().keys())
        current.option(key, true);
    DynamicPrintConfig full = current;
    auto change = [&](DynamicPrintConfig &config, const char *tag) {
        if (r.below(4))
            set(config, tag, "enable_long_retraction_when_cut", std::to_string(r.below(3)));
        for (uint32_t i = r.below(12); i > 0; --i) {
            const std::string &key = r.of(retract);
            if (r.below(2))
                set(config, tag, key, value_of(r, key));
            const std::string filament = "filament_" + key;
            if (print_config_def.get(filament) != nullptr && r.below(3))
                set(config, tag, filament, value_of(r, filament));
        }
        for (const std::string &key : others)
            if (r.below(3) == 0)
                set(config, tag, key, value_of(r, key));
    };
    change(current, "cur");
    change(full, "new");
    PrintConfig config;
    config.apply(current, true);
    DynamicPrintConfig overrides;
    write_keys("print", print_config_diffs(config, full, overrides, plate));
    for (const std::string &key : overrides.keys())
        fprintf(out, "override %s %s\n", key.c_str(), overrides.opt_serialize(key).c_str());
    write_keys("full", full_print_config_diffs(current, full, plate));
    fprintf(out, "end\n");
}

static void regions(Random &r)
{
    static const std::vector<std::string> region_keys = PrintRegionConfig::defaults().keys();
    static const std::vector<std::string> common = { "wall_filament", "sparse_infill_filament", "solid_infill_filament", "extruder", "extruder", "fuzzy_skin",
                                                     "fuzzy_skin_thickness", "fuzzy_skin_point_distance", "sparse_infill_density", "wall_loops" };
    const uint32_t filaments = 1 + r.below(4);
    const bool     fuzzy     = r.below(3) == 0;
    const float    xy        = r.below(2) ? 0.f : 0.25f;
    std::vector<unsigned int> painted;
    for (unsigned int i = 1; i <= filaments; ++i)
        if (filaments > 1 && r.below(2))
            painted.emplace_back(i);
    fprintf(out, "case regions %u %d %g", filaments, int(fuzzy), xy);
    for (unsigned int i : painted)
        fprintf(out, " %u", i);
    fprintf(out, "\n");

    auto fill = [&](DynamicPrintConfig &config, const char *tag, uint32_t most) {
        for (uint32_t i = r.below(most + 1); i > 0; --i) {
            const std::string &key = r.below(3) ? r.of(common) : r.of(region_keys);
            set(config, tag, key, value_of(r, key));
        }
    };
    DynamicPrintConfig region_defaults;
    region_defaults.apply(PrintRegionConfig::defaults());
    for (uint32_t i = r.below(4); i > 0; --i) {
        const std::string &key = r.of(region_keys);
        set(region_defaults, "default", key, value_of(r, key));
    }
    PrintRegionConfig default_region_config;
    default_region_config.apply(region_defaults, true);

    Model        model;
    ModelObject *object = model.add_object();
    DynamicPrintConfig object_values;
    fill(object_values, "object", 3);
    for (const char *key : { "support_filament", "support_interface_filament", "brim_width", "raft_layers" })
        if (r.below(3) == 0)
            set(object_values, "object", key, value_of(r, key));
    object->config.assign_config(object_values);
    DynamicPrintConfig material_values;
    fill(material_values, "material", 2);
    model.add_material("m")->config.assign_config(material_values);
    double z = 0.;
    for (uint32_t i = r.below(3); i > 0; --i) {
        const double from = z + r.below(3), to = from + 1 + r.below(6);
        fprintf(out, "range %g %g\n", from, to);
        DynamicPrintConfig values;
        fill(values, "r", 3);
        object->layer_config_ranges[{ from, to }].assign_config(values);
        z = to;
    }
    static const std::vector<ModelVolumeType> types = { ModelVolumeType::MODEL_PART,         ModelVolumeType::MODEL_PART,       ModelVolumeType::PARAMETER_MODIFIER,
                                                        ModelVolumeType::PARAMETER_MODIFIER, ModelVolumeType::NEGATIVE_VOLUME, ModelVolumeType::SUPPORT_BLOCKER };
    for (uint32_t i = 0, n = 1 + r.below(5); i < n; ++i) {
        const ModelVolumeType type = i == 0 ? ModelVolumeType::MODEL_PART : r.of(types);
        const Vec3d           at(r.below(20), r.below(20), r.below(8)), size(2 + r.below(15), 2 + r.below(15), 2 + r.below(15));
        const bool            paint = r.below(2), material = r.below(4) == 0;
        fprintf(out, "volume %d %g %g %g %g %g %g %d %d\n", int(type), at.x(), at.y(), at.z(), size.x(), size.y(), size.z(), int(paint), int(material));
        ModelVolume *volume = object->add_volume(TriangleMesh(its_make_cube(size.x(), size.y(), size.z())), type, false);
        volume->set_offset(at);
        if (paint)
            volume->mmu_segmentation_facets.set_triangle_from_string(0, "8");
        if (material)
            volume->set_material_id("m");
        DynamicPrintConfig values;
        fill(values, "v", 4);
        volume->config.assign_config(values);
    }

    const PrintObjectConfig &object_defaults = PrintObjectConfig::defaults();
    const PrintObjectConfig  object_config   = object_config_from_model_object()(object_defaults, *object, filaments);
    for (const std::string &key : object_config.keys())
        if (*object_config.option(key) != *object_defaults.option(key))
            fprintf(out, "o %s %s\n", key.c_str(), object_config.opt_serialize(key).c_str());

    const std::unique_ptr<PrintObjectRegions> made(generate_print_object_regions(nullptr, object->volumes, LayerRanges(object->layer_config_ranges), default_region_config,
                                                                                 Transform3d::Identity(), filaments, xy, painted, fuzzy));
    for (const auto &region : made->all_regions) {
        fprintf(out, "region %d\n", region->print_object_region_id());
        for (const std::string &key : region->config().keys())
            if (*region->config().option(key) != *default_region_config.option(key))
                fprintf(out, "c %s %s\n", key.c_str(), region->config().opt_serialize(key).c_str());
    }
    auto id = [](const PrintRegion *region) { return region == nullptr ? -1 : region->print_object_region_id(); };
    for (const PrintObjectRegions::LayerRangeRegions &layers : made->layer_ranges) {
        fprintf(out, "layers %g %g\n", layers.layer_height_range.first, layers.layer_height_range.second);
        for (const auto &region : layers.volume_regions) {
            const auto volume = std::find(object->volumes.begin(), object->volumes.end(), region.model_volume) - object->volumes.begin();
            fprintf(out, "vr %d %d %d\n", int(volume), region.parent, id(region.region));
        }
        for (const auto &region : layers.painted_regions)
            fprintf(out, "pr %u %d %d\n", region.extruder_id, region.parent, id(region.region));
        for (const auto &region : layers.fuzzy_skin_painted_regions)
            fprintf(out, "fr %d %d %d\n", int(region.parent_type), region.parent, id(region.region));
    }
    fprintf(out, "end\n");
}

int main(int argc, char **argv)
{
    if (argc < 2)
        return 2;
    boost::log::core::get()->set_logging_enabled(false);
    out = fopen(argv[1], "wb");
    Random r{ 20260102 };
    for (int i = 0; i < 300; ++i)
        diffs(r);
    for (int i = 0; i < 900; ++i)
        regions(r);
    fclose(out);
    return 0;
}
