// The pin's Config.hpp / Config.cpp accessors on a DynamicPrintConfig and a bare DynamicConfig: ConfigOptionResolver::
// option, ConfigOptionResolver::option_throw (and its typed form), ConfigBase::option_throw with and without create, DynamicConfig::optptr with and without create, DynamicConfig::
// def, DynamicConfig::opt<T>; one line each, the option serialized or the exception's what().
#include <cstdio>
#include <string>
#include "libslic3r/Config.hpp"
#include "libslic3r/PrintConfig.hpp"
using namespace Slic3r;

int main() {
    DynamicPrintConfig cfg;
    cfg.set_key_value("layer_height", new ConfigOptionFloat(0.2));
    cfg.set_key_value("wall_loops", new ConfigOptionInt(3));
    const ConfigOptionResolver &resolver = cfg;
    for (const char *key : {"layer_height", "wall_loops", "no_such_key", "sparse_infill_density"}) {
        const ConfigOption *opt = resolver.option(key);
        printf("option %s %s\n", key, opt ? opt->serialize().c_str() : "-");
    }
    for (const char *key : {"layer_height", "no_such_key", "sparse_infill_density"}) {
        try {
            const ConfigOption *opt = cfg.option_throw(key);
            printf("option_throw %s %s\n", key, opt->serialize().c_str());
        } catch (const ConfigurationError &e) {
            printf("option_throw %s ! %s\n", key, e.what());
        }
    }
    try {
        printf("option_throw_float layer_height %s\n", cfg.option_throw<ConfigOptionFloat>("layer_height")->serialize().c_str());
    } catch (const ConfigurationError &e) { printf("option_throw_float layer_height ! %s\n", e.what()); }
    try {
        printf("option_throw_int layer_height %s\n", cfg.option_throw<ConfigOptionInt>("layer_height")->serialize().c_str());
    } catch (const ConfigurationError &e) { printf("option_throw_int layer_height ! %s\n", e.what()); }
    for (const char *key : {"top_shell_layers", "no_such_key", "wall_loops"}) {
        ConfigOption *opt = cfg.optptr(key, true);
        printf("optptr_create %s %s\n", key, opt ? opt->serialize().c_str() : "-");
    }
    printf("keys %zu\n", cfg.keys().size());
    printf("def_print %d\n", cfg.def() == &print_config_def ? 1 : 0);
    DynamicConfig bare;
    printf("def_bare %d\n", bare.def() == nullptr ? 1 : 0);
    printf("optptr_bare_nocreate %s\n", bare.optptr("layer_height", false) ? "found" : "-");
    try {
        bare.optptr("layer_height", true);
        printf("optptr_bare_create ok\n");
    } catch (const ConfigurationError &e) { printf("optptr_bare_create ! %s\n", e.what()); }
    for (const char *key : {"wall_loops", "no_such_key", "brim_width"}) {
        try {
            ConfigOption *opt = cfg.option_throw(key, true);
            printf("option_throw_create %s %s\n", key, opt->serialize().c_str());
        } catch (const ConfigurationError &e) { printf("option_throw_create %s ! %s\n", key, e.what()); }
    }
    try {
        ConfigOption *opt = cfg.option_throw("skirt_loops", false);
        printf("option_throw_nocreate skirt_loops %s\n", opt->serialize().c_str());
    } catch (const ConfigurationError &e) { printf("option_throw_nocreate skirt_loops ! %s\n", e.what()); }
    ConfigOptionInt *bottom = cfg.opt<ConfigOptionInt>("bottom_shell_layers", true);
    printf("opt_create bottom_shell_layers %s\n", bottom ? bottom->serialize().c_str() : "-");
    printf("opt_wrong_type %s\n", cfg.opt<ConfigOptionInt>("layer_height") ? "found" : "-");
    return 0;
}
