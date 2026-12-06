// R1036: DynamicConfig's typed accessors, erase, size and cbegin order (Config.hpp 2755-2843, Config.cpp 1967-1976)
// from the pinned engine on a DynamicConfig holding one option of each kind. (opt_int of a ConfigOptionEnumGeneric and
// opt_int(key, idx) of a ConfigOptionEnumsGeneric, dynamic_casts to the base class, crash in this harness: left out.)
#include <cstdio>
#include "libslic3r/Config.hpp"
#include "libslic3r/PrintConfig.hpp"

using namespace Slic3r;

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    DynamicConfig cfg;
    cfg.set_key_value("i", new ConfigOptionInt(7));
    cfg.set_key_value("eg", new ConfigOptionEnumGeneric(&ConfigOptionEnum<SeamPosition>::get_enum_values(), 2));
    cfg.set_key_value("e", new ConfigOptionEnum<SeamPosition>(SeamPosition(3)));
    cfg.set_key_value("b", new ConfigOptionBool(true));
    cfg.set_key_value("b0", new ConfigOptionBool(false));
    { auto *o = new ConfigOptionBools(); o->values = {0, 1, 1}; cfg.set_key_value("bs", o); }
    { auto *o = new ConfigOptionBoolsNullable(); o->values = {1, ConfigOptionBoolsNullable::nil_value(), 0}; cfg.set_key_value("bn", o); }
    cfg.set_key_value("is", new ConfigOptionInts({4, 5, 6}));
    cfg.set_key_value("in", new ConfigOptionIntsNullable({8, ConfigOptionIntsNullable::nil_value()}));
    cfg.set_key_value("es", new ConfigOptionEnumsGeneric({1, 0, 2}));
    cfg.set_key_value("en", new ConfigOptionEnumsGenericNullable({2, ConfigOptionIntsNullable::nil_value()}));
    std::printf("opt_int i %d\n", cfg.opt_int("i"));
    std::printf("opt_enum e %d\n", int(cfg.opt_enum<SeamPosition>("e")));
    std::printf("opt_enum eg %d\n", int(cfg.opt_enum<SeamPosition>("eg")));
    std::printf("opt_bool b %d\n", int(cfg.opt_bool("b")));
    std::printf("opt_bool b0 %d\n", int(cfg.opt_bool("b0")));
    std::printf("opt_bool_at bs"); for (unsigned i = 0; i < 5; ++i) std::printf(" %d", int(cfg.opt_bool("bs", i))); std::printf("\n");
    std::printf("opt_bool_at bn"); for (unsigned i = 0; i < 5; ++i) std::printf(" %d", int(cfg.opt_bool("bn", i))); std::printf("\n");
    std::printf("opt_bool_nullable bn"); for (unsigned i = 0; i < 5; ++i) std::printf(" %d", int(cfg.opt_bool_nullable("bn", i))); std::printf("\n");
    std::printf("opt_int_at is"); for (unsigned i = 0; i < 5; ++i) std::printf(" %d", cfg.opt_int("is", i)); std::printf("\n");
    std::printf("opt_int_nullable in"); for (unsigned i = 0; i < 4; ++i) std::printf(" %d", cfg.opt_int_nullable("in", i)); std::printf("\n");
    std::printf("opt_enum_at es"); for (unsigned i = 0; i < 5; ++i) std::printf(" %d", cfg.opt_enum("es", i)); std::printf("\n");
    std::printf("opt_enum_nullable en"); for (unsigned i = 0; i < 4; ++i) std::printf(" %d", cfg.opt_enum_nullable("en", i)); std::printf("\n");
    std::printf("opt i %d x %d\n", int(cfg.opt<ConfigOptionInt>("i") != nullptr), int(cfg.opt<ConfigOptionInt>("x") != nullptr));
    std::printf("size %zu\n", cfg.size());
    std::printf("keys"); for (auto it = cfg.cbegin(); it != cfg.cend(); ++it) std::printf(" %s", it->first.c_str()); std::printf("\n");
    bool e1 = cfg.erase("bs"); bool e2 = cfg.erase("bs"); bool e3 = cfg.erase("nothing");
    std::printf("erase %d %d %d %zu\n", int(e1), int(e2), int(e3), cfg.size());
    std::printf("keys"); for (auto it = cfg.cbegin(); it != cfg.cend(); ++it) std::printf(" %s", it->first.c_str()); std::printf("\n");
    return 0;
}
