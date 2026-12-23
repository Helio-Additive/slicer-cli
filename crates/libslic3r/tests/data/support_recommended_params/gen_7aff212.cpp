// Reference vectors for the part of crates/libslic3r/src/support_recommended_params.rs that follows
// SupportRecommendedParams.cpp at the pin 7aff212 (gate PIN_7AFF212_SUPPORT_RECOMMENDED_PARAMS).
//
// The program compiles references/BambuStudio/src/libslic3r/SupportRecommendedParams.cpp of that pin as it is,
// with the pin's nlohmann/json.hpp and the system's Boost (filesystem, log, nowide, string algorithms). Utils.hpp
// and libslic3r.h are replaced by the two declarations the file needs (resources_dir() and EPSILON), by defining
// their include guards first.
//
// Build and run, from the repository root (macOS arm64 clang is the reference build; BOOST is the prefix Boost is
// installed under):
//   clang++ -std=c++17 -O2 -ffp-contract=on -DBOOST_LOG_DYN_LINK \
//       -I references/BambuStudio/src/libslic3r -I references/BambuStudio/src -I $BOOST/include \
//       crates/libslic3r/tests/data/support_recommended_params/gen_7aff212.cpp \
//       -L $BOOST/lib -lboost_filesystem -lboost_log -lboost_thread -o /tmp/srp_gen_7aff212
//   D=crates/libslic3r/tests/data/support_recommended_params
//   /tmp/srp_gen_7aff212 table $D/resources_7aff212 > $D/vectors_7aff212.txt
//   /tmp/srp_gen_7aff212 dump references/BambuStudio/resources > $D/pin_table_7aff212.txt
//
// "dump" prints the table loaded from <resources>/profiles/BBL/filament/support_recommended_params.json.
// "table" prints that, then the cases. Strings are the hex of their bytes ("-" when empty), doubles the hex of
// their bits.
//   ENTRIES n
//   ENTRY model_material_type support_material_type priority use_as_support_base
//         n model_materials.. n support_materials.. n printer_models.. n params { key kind value }
//         kind: 0 double, 1 bool, 2 string, 3 vector<double> (n values..)
//   EVAL n { support(name type soluble support) model(name type soluble support) printer_model
//            -> entry zero_top zero_bottom use_as_support_base }    entry: the index of the entry found, -1 for none
//   EVALN n { support(..) m { model(..) } printer_model
//            -> entry zero_top zero_bottom use_as_support_base model_index }   model_index: -1 when it was not written

#define slic3r_Utils_hpp_
#define _libslic3r_h_

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

namespace Slic3r {
constexpr double EPSILON = 1e-4;
static std::string g_resources_dir;
inline const std::string &resources_dir() { return g_resources_dir; }
} // namespace Slic3r

#include "SupportRecommendedParams.cpp"

#include <boost/log/core.hpp>

using namespace Slic3r;

static uint64_t s = 0x2545F4914F6CDD1Dull;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
static uint64_t rnd(uint64_t n) { return rnd() % n; }
static void pd(double v) { uint64_t b; memcpy(&b, &v, 8); printf(" %llx", (unsigned long long) b); }
static void ps(const std::string &v)
{
    printf(" ");
    if (v.empty()) printf("-");
    for (unsigned char c : v) printf("%02x", c);
}
static void pl(const std::vector<std::string> &list)
{
    printf(" %zu", list.size());
    for (const std::string &v : list) ps(v);
}

static void dump()
{
    const auto &table = support_recommended_params();
    printf("ENTRIES %zu\n", table.size());
    for (const SupportRecommendedParams &e : table) {
        printf("ENTRY"); ps(e.model_material_type); ps(e.support_material_type); printf(" %d %d", e.priority, int(e.use_as_support_base));
        pl(e.model_material_list); pl(e.support_material_list); pl(e.printer_models);
        printf(" %zu", e.params.params.size());
        for (const auto &p : e.params.params) {
            ps(p.first);
            printf(" %zu", p.second.index());
            if (const double *v = std::get_if<double>(&p.second)) pd(*v);
            else if (const bool *v = std::get_if<bool>(&p.second)) printf(" %d", int(*v));
            else if (const std::string *v = std::get_if<std::string>(&p.second)) ps(*v);
            else if (const std::vector<double> *v = std::get_if<std::vector<double>>(&p.second)) {
                printf(" %zu", v->size());
                for (double d : *v) pd(d);
            }
        }
        printf("\n");
    }
}

static const char *support_names[] = { "", "Support W", "PETG-N", "Generic PETG", "PVA", "Mat\xc3\xa9riau" };
static const char *support_types[] = { "", "PETG", "PLA", "PVA", "TPU", "ABS", "pla" };
static const char *model_names[]   = { "", "Generic PLA", "ABS", "PVA-M", "PLA", "\xe4\xb8\xad\xe6\x96\x87" };
static const char *model_types[]   = { "", "PLA", "PETG", "TPU", "TPU-AMS", "ABS", "PVA-M" };
static const char *printers[]      = { "", "P1", "P2", "P3", "P4", "PX", "1" };

static SupportMaterialProperties random_support()
{
    SupportMaterialProperties m;
    m.name    = support_names[rnd(6)];
    m.type    = support_types[rnd(7)];
    m.soluble = rnd(5) == 0;
    m.support = rnd(4) == 0;
    return m;
}
static SupportMaterialProperties random_model()
{
    SupportMaterialProperties m;
    m.name    = model_names[rnd(6)];
    m.type    = model_types[rnd(7)];
    m.soluble = rnd(6) == 0;
    m.support = rnd(6) == 0;
    return m;
}
static void pm(const SupportMaterialProperties &m) { ps(m.name); ps(m.type); printf(" %d %d", int(m.soluble), int(m.support)); }
static int entry_index(const SupportMaterialCombination &c)
{
    return c.recommended_params == nullptr ? -1 : int(c.recommended_params - support_recommended_params().data());
}

int main(int argc, char **argv)
{
    if (argc != 3) return 1;
    // The log would go to the same stream as the vectors.
    boost::log::core::get()->set_logging_enabled(false);
    g_resources_dir = argv[2];
    load_support_recommended_params();
    dump();
    if (std::string(argv[1]) != "table") return 0;

    const int num_evals = 2500;
    printf("EVAL %d\n", num_evals);
    for (int i = 0; i < num_evals; ++ i) {
        const SupportMaterialProperties support = random_support();
        const SupportMaterialProperties model   = random_model();
        const std::string printer = printers[rnd(7)];
        const SupportMaterialCombination result = evaluate_support_material_combination(support, model, printer);
        pm(support); pm(model); ps(printer);
        printf(" -> %d %d %d %d\n", entry_index(result), int(result.zero_top), int(result.zero_bottom), int(result.use_as_support_base));
    }

    const int num_lists = 1200;
    printf("EVALN %d\n", num_lists);
    for (int i = 0; i < num_lists; ++ i) {
        const SupportMaterialProperties support = random_support();
        std::vector<SupportMaterialProperties> models;
        const size_t count = rnd(4);
        // Mostly materials the support filament has an entry for, so that lists without a miss are common.
        for (size_t k = 0; k < count; ++ k) {
            SupportMaterialProperties model = random_model();
            if (rnd(3) != 0) {
                for (int attempt = 0; attempt < 20 && evaluate_support_material_combination(support, model, "").recommended_params == nullptr; ++ attempt)
                    model = random_model();
            }
            models.push_back(model);
        }
        const std::string printer = printers[rnd(7)];
        size_t model_index = size_t(-1);
        const SupportMaterialCombination result = evaluate_support_material_combination(support, models, printer, &model_index);
        pm(support); printf(" %zu", models.size());
        for (const SupportMaterialProperties &model : models) pm(model);
        ps(printer);
        printf(" -> %d %d %d %d %d\n", entry_index(result), int(result.zero_top), int(result.zero_bottom), int(result.use_as_support_base),
               model_index == size_t(-1) ? -1 : int(model_index));
    }
    return 0;
}
