// Generator of print_config_def.txt of libslic3r-orca and libslic3r-snapmaker (their tests/data): the
// option table and the static configuration classes of that engine's PrintConfig.cpp at its pin.
// ../print_config/gen.cpp is the one it was made from, for Bambu Studio's pin.
//
// Build, with REPO = this repository and BUILD = a built tree of the engine (docs/building.md,
// -DENGINE=orca or -DENGINE=snapmaker): compile with the compile line the build uses for a libslic3r
// source (CXX_DEFINES, CXX_INCLUDES and CXX_FLAGS of
// $BUILD/CMakeFiles/libslic3r_core.dir/flags.make; ENGINE_SNAPMAKER among the defines leaves out the
// option classes that pin does not have), then link with what the build links slicer_cli from, less its
// own objects but standalone_stubs (the last line of $BUILD/CMakeFiles/slicer_cli.dir/link.txt):
//
//   c++ <defines, include directories, flags> -c gen.cpp -o gen.o
//   c++ gen.o <standalone_stubs.cpp.o, $BUILD/libslic3r_core.a and the libraries> -o gen
//   ./gen <output directory>
//   gzip -9 -n -c <output directory>/print_config_def.txt \
//       > $REPO/crates/libslic3r-<engine>/tests/data/print_config_def.txt.gz
//
// OrcaSlicer's build applies libslic3r/orcaslicer-pellet, so its dump has those settings too.
//
// The dumps in the repository were made on macOS arm64 with Apple clang and libc++; the run is
// deterministic. scripts/parity/engine_options.py reads them, and the engine's headers, and writes the
// Rust tables; the crates' tests/print_config.rs compares the tables with the dump line by line.
//
// Lines, tokens separated by one space (a text is the hexadecimal of its bytes, "-" for none; a double
// its 16 hexadecimal digits; a list its length and its items): "def", "ordinals" and "keys" as
// ../print_config/gen.cpp writes them, and
//
//   exact <key> <n> <double>*n     the values of a default made of doubles, which serialize() rounds
//   static <class> <n> (<key> <class of the option> <value>)*n
//                                  T::defaults() of a static configuration class ("*" and the numbers
//                                  for an enum vector without a key map)

#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/libslic3r.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <map>
#include <string>
#include <vector>

using namespace Slic3r;

typedef std::vector<std::string> Toks;

static FILE *g_out = nullptr;

static std::string hex(const std::string &s)
{
    if (s.empty()) return "-";
    static const char *d = "0123456789abcdef";
    std::string        o;
    for (unsigned char c : s) {
        o += d[c >> 4];
        o += d[c & 15];
    }
    return o;
}
static std::string num(long long v) { return std::to_string(v); }
static std::string dbl(double v)
{
    uint64_t b;
    memcpy(&b, &v, 8);
    char buf[32];
    snprintf(buf, sizeof(buf), "%016llx", (unsigned long long) b);
    return buf;
}
static void emit(const Toks &l)
{
    for (size_t i = 0; i < l.size(); ++i) {
        if (i) fputc(' ', g_out);
        fputs(l[i].c_str(), g_out);
    }
    fputc('\n', g_out);
}
static void push_list(Toks &l, const std::vector<std::string> &v)
{
    l.push_back(num(v.size()));
    for (const std::string &s : v) l.push_back(hex(s));
}
static void open_out(const std::string &dir, const char *name)
{
    if (g_out) fclose(g_out);
    g_out = fopen((dir + "/" + name).c_str(), "wb");
    if (!g_out) {
        perror(name);
        exit(1);
    }
}

static const char *class_name(const ConfigOption *o)
{
    if (dynamic_cast<const ConfigOptionEnumsGeneric *>(o)) return "EnumsGeneric";
    if (dynamic_cast<const ConfigOptionEnumsGenericNullable *>(o)) return "EnumsGenericNullable";
    if (dynamic_cast<const ConfigOptionEnumGeneric *>(o)) return "EnumGeneric";
    if (o->type() == coEnum) return "Enum";
    if (dynamic_cast<const ConfigOptionFloatOrPercent *>(o)) return "FloatOrPercent";
    if (dynamic_cast<const ConfigOptionPercent *>(o)) return "Percent";
    if (dynamic_cast<const ConfigOptionFloat *>(o)) return "Float";
    if (dynamic_cast<const ConfigOptionPercents *>(o)) return "Percents";
    if (dynamic_cast<const ConfigOptionPercentsNullable *>(o)) return "PercentsNullable";
    if (dynamic_cast<const ConfigOptionFloats *>(o)) return "Floats";
    if (dynamic_cast<const ConfigOptionFloatsNullable *>(o)) return "FloatsNullable";
    if (dynamic_cast<const ConfigOptionInt *>(o)) return "Int";
    if (dynamic_cast<const ConfigOptionInts *>(o)) return "Ints";
    if (dynamic_cast<const ConfigOptionIntsNullable *>(o)) return "IntsNullable";
    if (dynamic_cast<const ConfigOptionString *>(o)) return "String";
    if (dynamic_cast<const ConfigOptionStrings *>(o)) return "Strings";
    if (dynamic_cast<const ConfigOptionFloatsOrPercents *>(o)) return "FloatsOrPercents";
    if (dynamic_cast<const ConfigOptionFloatsOrPercentsNullable *>(o)) return "FloatsOrPercentsNullable";
    if (dynamic_cast<const ConfigOptionPoint *>(o)) return "Point";
    if (dynamic_cast<const ConfigOptionPoints *>(o)) return "Points";
    if (dynamic_cast<const ConfigOptionPoint3 *>(o)) return "Point3";
#ifndef ENGINE_SNAPMAKER
    if (dynamic_cast<const ConfigOptionPointsGroups *>(o)) return "PointsGroups";
    if (dynamic_cast<const ConfigOptionIntsGroups *>(o)) return "IntsGroups";
#endif
    if (dynamic_cast<const ConfigOptionBool *>(o)) return "Bool";
    if (dynamic_cast<const ConfigOptionBools *>(o)) return "Bools";
    if (dynamic_cast<const ConfigOptionBoolsNullable *>(o)) return "BoolsNullable";
    return "?";
}

// ---------------------------------------------------------------------------------------------
// print_config_def.txt
// ---------------------------------------------------------------------------------------------

static void gen_defs()
{
    const PrintConfigDef &d = print_config_def;
    std::map<size_t, size_t> rank;
    {
        Toks l{"ordinals", num(d.by_serialization_key_ordinal.size())};
        size_t i = 0;
        for (const auto &kvp : d.by_serialization_key_ordinal) {
            rank[kvp.first] = i++;
            l.push_back(hex(kvp.second->opt_key));
        }
        emit(l);
    }
    for (const auto &kvp : d.options) {
        const ConfigOptionDef &def = kvp.second;
        Toks l{"def", hex(kvp.first), num(def.type), num(def.nullable), num((int) def.gui_type), hex(def.gui_flags),
               hex(def.label), hex(def.full_label), num(def.printer_technology), hex(def.category), hex(def.tooltip),
               hex(def.sidetext), hex(def.cli), hex(def.cli_params), hex(def.ratio_over), num(def.multiline),
               num(def.full_width), num(def.is_code), num(def.readonly), num(def.height), num(def.width), dbl(def.min),
               dbl(def.max), dbl(def.max_literal), num(def.mode)};
        push_list(l, def.aliases);
        push_list(l, def.shortcut);
        push_list(l, def.enum_values);
        push_list(l, def.enum_labels);
        if (def.enum_keys_map == nullptr)
            l.push_back("-");
        else {
            l.push_back(num(def.enum_keys_map->size()));
            for (const auto &kv : *def.enum_keys_map) {
                l.push_back(hex(kv.first));
                l.push_back(num(kv.second));
            }
        }
        l.push_back(num(rank.at(def.serialization_key_ordinal)));
        const ConfigOption *dv = def.default_value.get();
        if (dv == nullptr)
            l.push_back("-");
        else {
            const char *cls = class_name(dv);
            l.push_back(cls);
            l.push_back(num(dv->type()));
            l.push_back(num(dv->nullable()));
            l.push_back(num(dv->is_nil()));
            if (strcmp(cls, "EnumsGeneric") == 0 || strcmp(cls, "EnumsGenericNullable") == 0) {
                const std::vector<int> &v = static_cast<const ConfigOptionInts *>(dv)->values;
                l.push_back(num(v.size()));
                for (int x : v) l.push_back(num(x));
            } else
                l.push_back(hex(dv->serialize()));
        }
        if ((def.type == coEnum || def.type == coEnums) && def.enum_keys_map == nullptr)
            l.push_back("-");
        else {
            std::unique_ptr<ConfigOption> created(def.create_default_option());
            l.push_back(class_name(created.get()));
            l.push_back(hex(created->serialize()));
        }
        emit(l);
    }
    for (const auto &kvp : d.options) {
        const ConfigOption *o = kvp.second.default_value.get();
        std::vector<double> v;
        if (auto *p = dynamic_cast<const ConfigOptionFloat *>(o)) v = {p->value};
        else if (auto *p = dynamic_cast<const ConfigOptionFloatOrPercent *>(o)) v = {p->value};
        else if (auto *p = dynamic_cast<const ConfigOptionFloats *>(o)) v = p->values;
        else if (auto *p = dynamic_cast<const ConfigOptionFloatsNullable *>(o)) v = p->values;
        else if (auto *p = dynamic_cast<const ConfigOptionFloatsOrPercents *>(o)) { for (const auto &x : p->values) v.push_back(x.value); }
        else if (auto *p = dynamic_cast<const ConfigOptionFloatsOrPercentsNullable *>(o)) { for (const auto &x : p->values) v.push_back(x.value); }
        else if (auto *p = dynamic_cast<const ConfigOptionPoint *>(o)) v = {p->value.x(), p->value.y()};
        else if (auto *p = dynamic_cast<const ConfigOptionPoints *>(o)) { for (const auto &x : p->values) { v.push_back(x.x()); v.push_back(x.y()); } }
        else continue;
        Toks l{"exact", hex(kvp.first), num(v.size())};
        for (double x : v) l.push_back(dbl(x));
        emit(l);
    }
    {
        Toks l{"keys", "extruder_option_keys"};
        push_list(l, d.extruder_option_keys());
        emit(l);
    }
    {
        Toks l{"keys", "extruder_retract_keys"};
        push_list(l, d.extruder_retract_keys());
        emit(l);
    }
    {
        Toks l{"keys", "filament_option_keys"};
        push_list(l, d.filament_option_keys());
        emit(l);
    }
    {
        Toks l{"keys", "filament_retract_keys"};
        push_list(l, d.filament_retract_keys());
        emit(l);
    }
}

// The options of a configuration with their classes; an enum vector without a keys map (a member of a
// static configuration) is written as its values.
static void push_config_classes(Toks &l, const ConfigBase &cfg)
{
    t_config_option_keys keys = cfg.keys();
    l.push_back(num(keys.size()));
    for (const std::string &k : keys) {
        const ConfigOption *o   = cfg.option(k);
        const char         *cls = class_name(o);
        l.push_back(hex(k));
        l.push_back(cls);
        if ((strcmp(cls, "EnumsGeneric") == 0 && static_cast<const ConfigOptionEnumsGeneric *>(o)->keys_map == nullptr) ||
            (strcmp(cls, "EnumsGenericNullable") == 0 && static_cast<const ConfigOptionEnumsGenericNullable *>(o)->keys_map == nullptr)) {
            const std::vector<int> &v = static_cast<const ConfigOptionInts *>(o)->values;
            std::string             e = "*" + num(v.size());
            for (int x : v) e += "," + num(x);
            l.push_back(e);
        } else {
            try {
                l.push_back(hex(o->serialize()));
            } catch (const std::exception &e) {
                l.push_back("!" + hex(e.what()));
            }
        }
    }
}

template<typename T> static void gen_static(const char *name)
{
    Toks l{"static", name};
    push_config_classes(l, T::defaults());
    emit(l);
}

static void gen_static_configs()
{
    gen_static<PrintObjectConfig>("PrintObjectConfig");
    gen_static<PrintRegionConfig>("PrintRegionConfig");
    gen_static<MachineEnvelopeConfig>("MachineEnvelopeConfig");
    gen_static<GCodeConfig>("GCodeConfig");
#ifndef ENGINE_SNAPMAKER
    gen_static<PelletConfig>("PelletConfig"); // libslic3r/orcaslicer-pellet
#endif
    gen_static<PrintConfig>("PrintConfig");
    gen_static<FullPrintConfig>("FullPrintConfig");
    gen_static<SLAPrintConfig>("SLAPrintConfig");
    gen_static<SLAPrintObjectConfig>("SLAPrintObjectConfig");
    gen_static<SLAMaterialConfig>("SLAMaterialConfig");
    gen_static<SLAPrinterConfig>("SLAPrinterConfig");
    gen_static<SLAFullPrintConfig>("SLAFullPrintConfig");
}

int main(int argc, char **argv)
{
    open_out(argv[1], "print_config_def.txt");
    gen_defs();
    gen_static_configs();
    fclose(g_out);
    return 0;
}
