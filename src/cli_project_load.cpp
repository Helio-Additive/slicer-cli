#include "cli_project_load.hpp"
#include "libslic3r/PrintConfig.hpp"

#include <algorithm>

#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "libslic3r/libslic3r.h"

namespace slicer_cli {

#ifdef ENGINE_BAMBU
void project_load_tower_inside_plate(Slic3r::DynamicPrintConfig& config, int plate_index, int plate_count,
                                     const Slic3r::BoundingBoxf& reach, int plate_filaments,
                                     const std::function<Slic3r::Vec3d(int)>& tower_size) {
    using namespace Slic3r;
    if (plate_index < 0)
        return;
    if (plate_index >= plate_count)
        return;
    project_load_tower_positions_per_plate(config, plate_count);
    auto* wipe_x = config.option<ConfigOptionFloats>("wipe_tower_x");
    auto* wipe_y = config.option<ConfigOptionFloats>("wipe_tower_y");
    if (wipe_x == nullptr || wipe_y == nullptr || (int)wipe_x->values.size() <= plate_index ||
        (int)wipe_y->values.size() <= plate_index)
        return;
    Vec3d tower = tower_size(plate_filaments);
    if (is_approx(tower(0), 0.0) || is_approx(tower(1), 0.0))
        tower = tower_size(2);
    if (is_approx(tower(0), 0.0) || is_approx(tower(1), 0.0))
        return;
    // The build volume is the reach area widened by SceneEpsilon
    // (PartPlate::get_build_volume, PartPlate.cpp 3711-3733): a tower the app
    // put on the low edge is saved at 15 - 0.0001.
    const double m = WIPE_TOWER_MARGIN, eps = BuildVolume::SceneEpsilon;
    const double lo_x = reach.min.x() - eps + m, lo_y = reach.min.y() - eps + m;
    const double hi_x = std::max(lo_x, reach.max.x() + eps - tower(0) - m);
    const double hi_y = std::max(lo_y, reach.max.y() + eps - tower(1) - m);
    ConfigOptionFloat wt_x_opt(std::clamp((float)wipe_x->values[plate_index], (float)lo_x, (float)hi_x));
    ConfigOptionFloat wt_y_opt(std::clamp((float)wipe_y->values[plate_index], (float)lo_y, (float)hi_y));
    wipe_x->set_at(&wt_x_opt, plate_index, 0);
    wipe_y->set_at(&wt_y_opt, plate_index, 0);
}
#endif

void project_load_tower_positions_per_plate(Slic3r::DynamicPrintConfig& config, int plate_count) {
    using namespace Slic3r;
    for (const char* key : {"wipe_tower_x", "wipe_tower_y"})
        if (auto* opt = config.option<ConfigOptionFloats>(key); opt != nullptr && !opt->values.empty() &&
                                                                 (int)opt->values.size() < plate_count)
            opt->values.resize(plate_count, opt->values.front());
}

// Two lists that hold one same value, repeated a different number of times
// (one value where the other holds it once per extruder or variant).
static bool same_value_repeated(const Slic3r::ConfigOption* a, const Slic3r::ConfigOption* b) {
    using namespace Slic3r;
    const auto* va = dynamic_cast<const ConfigOptionVectorBase*>(a);
    const auto* vb = dynamic_cast<const ConfigOptionVectorBase*>(b);
    if (va == nullptr || vb == nullptr)
        return false;
    const std::vector<std::string> sa = va->vserialize(), sb = vb->vserialize();
    if (sa.empty() || sb.empty())
        return false;
    const auto all_are = [](const std::vector<std::string>& v, const std::string& x) {
        return std::all_of(v.begin(), v.end(), [&x](const std::string& e) { return e == x; });
    };
    return all_are(sa, sa.front()) && all_are(sb, sa.front());
}

#if !defined(ENGINE_SNAPMAKER)
// A file's per-variant value, narrowed to the variants the print used, holds
// the printed value. The print keeps, for each extruder (each filament for a
// filament setting), the value at the position whose variant name and, where
// the list has one, extruder or filament number match the extruder's
// (DynamicPrintConfig::get_index_for_extruder, BambuStudio PrintConfig.cpp
// 9438-9470 at 7aff212, OrcaSlicer PrintConfig.cpp 10853 at 74449c7; a
// printer_options_with_variant_2 setting holds two values per variant, the
// call's stride 2, PresetBundle.cpp 359 at 7aff212, 472 at 74449c7). The
// printed configuration states the variant and number of each value it holds,
// so the file's value is narrowed by the same match.
static bool narrowed_file_value_printed(const std::string& key, const Slic3r::ConfigOption& stated,
                                        const Slic3r::ConfigOption& used,
                                        const std::map<std::string, std::vector<std::string>>& file_index,
                                        const Slic3r::DynamicPrintConfig& printed) {
    using namespace Slic3r;
    const char* id_key      = nullptr;
    const char* variant_key = nullptr;
    if (print_options_with_variant.count(key) != 0) {
        id_key = "print_extruder_id";
        variant_key = "print_extruder_variant";
    } else if (filament_options_with_variant.count(key) != 0) {
        id_key = "filament_self_index";
        variant_key = "filament_extruder_variant";
    } else if (printer_options_with_variant_1.count(key) != 0 || printer_options_with_variant_2.count(key) != 0) {
        id_key = "printer_extruder_id";
        variant_key = "printer_extruder_variant";
    } else
        return false;
    const auto* file_vector = dynamic_cast<const ConfigOptionVectorBase*>(&stated);
    const auto* used_vector = dynamic_cast<const ConfigOptionVectorBase*>(&used);
    const auto  file_variants = file_index.find(variant_key);
    const auto* printed_variants = dynamic_cast<const ConfigOptionVectorBase*>(printed.option(variant_key));
    if (file_vector == nullptr || used_vector == nullptr || file_variants == file_index.end() ||
        file_variants->second.empty() || printed_variants == nullptr || printed_variants->size() == 0)
        return false;
    const std::vector<std::string> file_values = file_vector->vserialize(), used_values = used_vector->vserialize();
    const std::vector<std::string> printed_variant_names = printed_variants->vserialize();
    const size_t stride = file_values.size() / file_variants->second.size();
    if (stride == 0 || file_values.size() != stride * file_variants->second.size() ||
        used_values.size() != stride * printed_variant_names.size())
        return false;
    // The numbers, where both lists hold one per variant.
    const auto  file_ids = file_index.find(id_key);
    const auto* printed_id_option = dynamic_cast<const ConfigOptionVectorBase*>(printed.option(id_key));
    const std::vector<std::string> printed_ids =
        printed_id_option != nullptr ? printed_id_option->vserialize() : std::vector<std::string>();
    const bool match_ids = file_ids != file_index.end() && file_ids->second.size() == file_variants->second.size() &&
                           printed_ids.size() == printed_variant_names.size();
    bool compared = false;   // no variant in common: the file's value printed nowhere
    for (size_t p = 0; p < printed_variant_names.size(); ++p) {
        size_t j = 0;
        while (j < file_variants->second.size() &&
               (file_variants->second[j] != printed_variant_names[p] || (match_ids && file_ids->second[j] != printed_ids[p])))
            ++j;
        if (j == file_variants->second.size()) {
            // A variant the file does not state at all: the new printer's preset
            // adds it (the A1 mini's filaments hold a high flow value beside the
            // standard one), and it replaces no value of the file. A variant the
            // file states for another extruder is compared with that value.
            const auto named = std::find(file_variants->second.begin(), file_variants->second.end(), printed_variant_names[p]);
            if (named == file_variants->second.end())
                continue;
            j = size_t(named - file_variants->second.begin());
        }
        compared = true;
        for (size_t s = 0; s < stride; ++s)
            if (file_values[j * stride + s] != used_values[p * stride + s])
                return false;
    }
    return compared;
}
#endif

bool same_setting_value(const std::string& key, const Slic3r::ConfigOption& stated, const Slic3r::ConfigOption& used,
                        const std::map<std::string, std::vector<std::string>>& stated_variant_index,
                        const Slic3r::DynamicPrintConfig& printed) {
    if (stated == used || same_value_repeated(&stated, &used))
        return true;
#if !defined(ENGINE_SNAPMAKER)
    return narrowed_file_value_printed(key, stated, used, stated_variant_index, printed);
#else
    // Snapmaker Orca has no per-variant settings.
    (void)key; (void)stated_variant_index; (void)printed;
    return false;
#endif
}

std::map<std::string, std::vector<std::string>> variant_index_lists(const Slic3r::DynamicPrintConfig& config) {
    std::map<std::string, std::vector<std::string>> lists;
    for (const char* key : {"print_extruder_id", "print_extruder_variant", "printer_extruder_id",
                            "printer_extruder_variant", "filament_self_index", "filament_extruder_variant"})
        if (const auto* list = dynamic_cast<const Slic3r::ConfigOptionVectorBase*>(config.option(key)))
            lists[key] = list->vserialize();
    return lists;
}

void keep_replaced_printed_differently(std::vector<std::string>& replaced,
                                       const std::map<std::string, std::vector<std::string>>& file_values,
                                       const std::map<std::string, std::vector<std::string>>& file_variant_index,
                                       const Slic3r::DynamicPrintConfig& printed,
                                       const std::set<std::string>& command_line) {
    using namespace Slic3r;
    // The keys that index each preset type's per-variant lists, not settings
    // of the print: Preset::get_extruder_names_and_keysets (BambuStudio
    // Preset.cpp 957-980 at v02.09.01.70), and filament_self_index, which the
    // engine sizes to filament_extruder_variant (PresetBundle.cpp 4866-4868).
    static const std::set<std::string> variant_index = {"print_extruder_id",       "print_extruder_variant",
                                                        "printer_extruder_id",     "printer_extruder_variant",
                                                        "filament_extruder_variant", "filament_self_index"};
    replaced.erase(std::remove_if(replaced.begin(), replaced.end(),
                                  [&](const std::string& key) {
                                      if (command_line.count(key) != 0 || variant_index.count(key) != 0)
                                          return true;
                                      // A setting the app shows: one with a
                                      // label, outside the developer mode
                                      // (comDevelop; the device's AMS drying
                                      // values have no label at all, BambuStudio
                                      // PrintConfig.cpp 7479-7486 at v02.09.01.70).
                                      const ConfigOptionDef* def = print_config_def.get(key);
                                      if (def == nullptr || def->label.empty() || def->mode == comDevelop)
                                          return true;
                                      // A project-level setting is the
                                      // project's, never a preset's: the
                                      // desktop takes it from the file
                                      // (s_project_options, project_config;
                                      // BambuStudio PresetBundle.cpp 59-90,
                                      // 428, 5574; OrcaSlicer 391, 4565;
                                      // Snapmaker Orca 303, 3135).
                                      static const std::set<std::string> project_level = [] {
                                          const PresetBundle bundle;
                                          const t_config_option_keys keys = bundle.project_config.keys();
                                          return std::set<std::string>(keys.begin(), keys.end());
                                      }();
                                      if (project_level.count(key) != 0)
                                          return true;
                                      const ConfigOption* used = printed.option(key);
                                      const auto file = file_values.find(key);
                                      if (used == nullptr || file == file_values.end())
                                          return true;
                                      // The file's value as the engine read
                                      // it and, for a text value, as the file
                                      // writes it (a reader can rewrite the
                                      // text: OrcaSlicer's thumbnails, PrintConfig.cpp
                                      // 8292-8312 at 8500fcd).
                                      for (const std::string& value : file->second) {
                                          if (value == used->serialize())
                                              return true;
                                          std::unique_ptr<ConfigOption> stated(used->clone());
                                          try {
                                              if (!stated->deserialize(value))
                                                  continue;
                                          } catch (const std::exception&) {
                                              continue;
                                          }
                                          if (same_setting_value(key, *stated, *used, file_variant_index, printed))
                                              return true;
                                      }
                                      return false;
                                  }),
                   replaced.end());
}

std::vector<std::string> settings_replaced_by_presets(const Slic3r::DynamicPrintConfig& file,
                                                      const Slic3r::DynamicPrintConfig& loaded) {
    using namespace Slic3r;
    std::vector<std::string> replaced;
    for (const std::string& key : file.diff(loaded))
        if (key != "different_settings_to_system" && key != "inherits_group" &&
            !same_value_repeated(file.option(key), loaded.option(key)))
            replaced.push_back(key);
    return replaced;
}

} // namespace slicer_cli
