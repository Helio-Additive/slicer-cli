// R1040 SET_DESERIALIZE_ALL_KEYS: a settings file with a non-default value for every option of the pin's
// PrintConfig, PrintObjectConfig and PrintRegionConfig (settings.json), and what the pin's
// ConfigBase::load_from_json (Config.cpp 885) followed by StaticPrintConfig::apply leaves in each
// (vectors.txt: key, struct, serialized value; enums through the definition's key map).
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with
// this file in place of main.cpp.o, against the pinned libslic3r; run as `gen <dir>` (this directory).
#include <cstdio>
#include <string>
#include <vector>
#include <map>
#include <algorithm>
#include <cmath>

#include "libslic3r/PrintConfig.hpp"

using namespace Slic3r;

static std::string json_escape(const std::string &s)
{
    std::string out;
    for (char c : s) {
        if (c == '"' || c == '\\') { out += '\\'; out += c; }
        else if (c == '\n') out += "\\n";
        else out += c;
    }
    return out;
}

// The first value the option's screen offers (def->enum_values) that is not the current one, else the first key of
// the map that is not.
static std::string other_enum(const ConfigOptionDef *def, int current)
{
    if (def == nullptr || def->enum_keys_map == nullptr) return "";
    for (const std::string &v : def->enum_values) {
        auto it = def->enum_keys_map->find(v);
        if (it != def->enum_keys_map->end() && it->second != current) return v;
    }
    std::vector<std::pair<std::string, int>> items(def->enum_keys_map->begin(), def->enum_keys_map->end());
    std::sort(items.begin(), items.end());
    for (const auto &kv : items)
        if (kv.second != current) return kv.first;
    return "";
}

static std::string enum_text(const ConfigOptionDef *def, int value)
{
    if (def != nullptr && def->enum_keys_map != nullptr)
        for (const auto &kv : *def->enum_keys_map)
            if (kv.second == value) return kv.first;
    return "?";
}

// The JSON value (already quoted) for a non-default value of the option, or "" to skip it.
static std::string non_default(const ConfigOptionDef *def, const ConfigOption *opt)
{
    char buf[256];
    switch (opt->type()) {
    case coFloat: { std::snprintf(buf, sizeof buf, "%g", opt->getFloat() + 1.25); return std::string("\"") + buf + "\""; }
    case coInt: { std::snprintf(buf, sizeof buf, "%d", opt->getInt() + 1); return std::string("\"") + buf + "\""; }
    case coBool: return opt->getBool() ? "\"0\"" : "\"1\"";
    case coPercent: { std::snprintf(buf, sizeof buf, "%g%%", opt->getFloat() + 5.); return std::string("\"") + buf + "\""; }
    case coFloatOrPercent: {
        auto *o = static_cast<const ConfigOptionFloatOrPercent *>(opt);
        std::snprintf(buf, sizeof buf, o->percent ? "%g%%" : "%g", o->value + 1.5);
        return std::string("\"") + buf + "\"";
    }
    case coString: return "\"v1\"";
    case coEnum: { std::string e = other_enum(def, opt->getInt()); return e.empty() ? "" : "\"" + e + "\""; }
    case coPoint: { auto *o = static_cast<const ConfigOptionPoint *>(opt); std::snprintf(buf, sizeof buf, "%gx%g", o->value.x() + 1, o->value.y() + 1); return std::string("\"") + buf + "\""; }
    case coFloats: {
        auto *o = static_cast<const ConfigOptionFloats *>(opt);
        double v = (o->values.empty() || std::isnan(o->values[0])) ? 0. : o->values[0];
        std::snprintf(buf, sizeof buf, "%g", v + 1.25); return std::string("[\"") + buf + "\"]";
    }
    case coInts: {
        auto *o = static_cast<const ConfigOptionInts *>(opt);
        int v = o->values.empty() ? 0 : o->values[0];
        if (v == ConfigOptionIntsNullable::nil_value()) v = 0;
        std::snprintf(buf, sizeof buf, "%d", v + 1); return std::string("[\"") + buf + "\"]";
    }
    case coBools: { auto *o = static_cast<const ConfigOptionBools *>(opt); bool v = !o->values.empty() && o->values[0] == 1; return v ? "[\"0\"]" : "[\"1\"]"; }
    case coPercents: { auto *o = static_cast<const ConfigOptionPercents *>(opt); double v = o->values.empty() ? 0. : o->values[0]; std::snprintf(buf, sizeof buf, "%g%%", v + 5.); return std::string("[\"") + buf + "\"]"; }
    case coFloatsOrPercents: {
        auto *o = static_cast<const ConfigOptionFloatsOrPercents *>(opt);
        bool pct = !o->values.empty() && o->values[0].percent; double v = o->values.empty() ? 0. : o->values[0].value;
        std::snprintf(buf, sizeof buf, pct ? "%g%%" : "%g", v + 1.5); return std::string("[\"") + buf + "\"]";
    }
    case coStrings: return "[\"v1\"]";
    case coEnums: { auto *o = static_cast<const ConfigOptionInts *>(opt); std::string e = other_enum(def, o->values.empty() ? -1 : o->values[0]); return e.empty() ? "" : "[\"" + e + "\"]"; }
    case coPoints: { auto *o = static_cast<const ConfigOptionPoints *>(opt); Vec2d p = o->values.empty() ? Vec2d(0, 0) : o->values[0]; std::snprintf(buf, sizeof buf, "%gx%g", p.x() + 1, p.y() + 1); return std::string("[\"") + buf + "\"]"; }
    default: return "";
    }
}

static void dump(FILE *f, const char *name, const ConfigBase &config, const std::vector<std::string> &keys)
{
    for (const std::string &key : keys) {
        const ConfigOption *opt = config.option(key);
        if (opt == nullptr) continue;
        const ConfigOptionDef *def = config.def()->get(key);
        std::string text;
        if (opt->type() == coEnum) text = enum_text(def, opt->getInt());
        else if (opt->type() == coEnums) {
            auto *ints = static_cast<const ConfigOptionInts *>(opt);
            for (size_t i = 0; i < ints->values.size(); ++i) { if (i) text += ","; text += enum_text(def, ints->values[i]); }
        } else text = opt->serialize();
        for (char &c : text) if (c == '\n' || c == '\t') c = ' ';
        std::fprintf(f, "%s\t%s\t%s\n", key.c_str(), name, text.c_str());
    }
}

int main(int argc, char **argv)
{
    if (argc < 2) return 1;
    const std::string dir = argv[1];
    const DynamicPrintConfig defaults = DynamicPrintConfig::full_print_config();
    std::vector<std::string> keys = defaults.keys();
    std::sort(keys.begin(), keys.end());
    PrintConfig p0; PrintObjectConfig o0; PrintRegionConfig r0;
    std::vector<std::string> written;
    FILE *js = std::fopen((dir + "/settings.json").c_str(), "w");
    if (!js) return 1;
    std::fprintf(js, "{\n");
    bool first = true;
    for (const std::string &key : keys) {
        if (p0.option(key) == nullptr && o0.option(key) == nullptr && r0.option(key) == nullptr) continue;
        std::string value = non_default(defaults.def()->get(key), defaults.option(key));
        if (value.empty()) continue;
        std::fprintf(js, "%s    \"%s\": %s", first ? "" : ",\n", json_escape(key).c_str(), value.c_str());
        first = false;
        written.push_back(key);
    }
    std::fprintf(js, "\n}\n");
    std::fclose(js);

    DynamicPrintConfig loaded;
    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Enable);
    std::map<std::string, std::string> key_values;
    std::string reason;
    if (loaded.load_from_json(dir + "/settings.json", substitutions, true, key_values, reason) != 0) {
        std::fprintf(stderr, "load_from_json: %s\n", reason.c_str());
        return 2;
    }
    PrintConfig p; PrintObjectConfig o; PrintRegionConfig r;
    p.apply(loaded, true); o.apply(loaded, true); r.apply(loaded, true);
    FILE *f = std::fopen((dir + "/vectors.txt").c_str(), "w");
    if (!f) return 1;
    dump(f, "print", p, written);
    dump(f, "object", o, written);
    dump(f, "region", r, written);
    std::fclose(f);
    return 0;
}
