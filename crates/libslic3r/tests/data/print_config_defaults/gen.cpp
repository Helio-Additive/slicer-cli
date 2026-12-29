// Generator of the vectors of tests/print_config_defaults_native_parity.rs: every option of the pin's
// full print config with its default value (DynamicPrintConfig::full_print_config(), the defaults of
// PrintConfigDef, PrintConfig.cpp), one line per key, sorted: "<key>\t<serialized value>".
//
// Build with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link
// line in place of main.cpp.o, then run: ./gen <out file>
#include <cstdio>
#include <string>
#include <vector>
#include <algorithm>

#include "libslic3r/PrintConfig.hpp"

using namespace Slic3r;

int main(int argc, char **argv)
{
    if (argc < 2) return 1;
    FILE *f = std::fopen(argv[1], "w");
    if (!f) return 1;
    const DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    std::vector<std::string> keys = config.keys();
    std::sort(keys.begin(), keys.end());
    for (const std::string &key : keys) {
        // Enum options are written through their definition's key map (an option made from a default
        // value may carry no key map of its own, and its serialize() would dereference it).
        const ConfigOptionDef *def = config.def()->get(key);
        const ConfigOption    *opt = config.option(key);
        if (opt != nullptr && (opt->type() == coEnum || opt->type() == coEnums)) {
            std::string text;
            if (def != nullptr && def->enum_keys_map != nullptr) {
                std::vector<int> values; if (opt->is_scalar()) values.push_back(opt->getInt()); else if (auto *ints = dynamic_cast<const ConfigOptionInts *>(opt)) values = ints->values;
                for (size_t i = 0; i < values.size(); ++i) {
                    if (i) text += ",";
                    for (const auto &kv : *def->enum_keys_map)
                        if (kv.second == values[i]) { text += kv.first; break; }
                }
            } else
                text = "?";
            std::fprintf(f, "%s\t%s\n", key.c_str(), text.c_str());
            continue;
        }
        std::string value = config.opt_serialize(key);
        for (char &c : value)
            if (c == '\n' || c == '\t') c = ' ';
        std::fprintf(f, "%s\t%s\n", key.c_str(), value.c_str());
    }
    std::fclose(f);
    return 0;
}
