#include "cli_plate_report.hpp"
#include "cli_load_settings.hpp"

#include "cli_run_context.hpp"
#include "cli_result_json.hpp"
#include "cli_events.hpp"
#include "cli_failure_reason.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Support/TreeSupport.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/Format/bbs_3mf.hpp"
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
#include "libslic3r/GCode/GCodeStatistics.hpp"
#endif
#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
#include <cstdlib>
#include <map>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <set>
#include "cli_plate_arrange.hpp"
#include "cli_plate_arrange.hpp"

namespace slicer_cli {

using json = nlohmann::json;

#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
/// OrcaSlicer from 2.5 names filaments by ids of its own ("OF..."), also the
/// Bambu Lab ones. A Bambu printer reads the sliced file's slice_info.config
/// and knows only Bambu's catalog ids ("GF..."), so the app and the official
/// command line write those for a Bambu printer
/// (BBLPrinterAgent::from_orca_filament_id, slic3r/Utils/BBLPrinterAgent.cpp
/// 56-84 and 226-236; OrcaSlicer.cpp 7407-7447 at f92a7c0), from the engine's
/// own table resources/printers/bambu_filament_ids.json. An id the table does
/// not hold, or a missing table, passes through.
static std::string bambu_catalog_filament_id(const std::string& orca_filament_id) {
    static const std::map<std::string, std::string> to_bambu = [] {
        std::map<std::string, std::string> m;
        const std::string path = Slic3r::resources_dir() + "/printers/bambu_filament_ids.json";
        try {
            boost::nowide::ifstream file(path);
            if (!file.is_open()) {
                std::cerr << "warning: " << path << " is missing; filament ids are written as OrcaSlicer names them, "
                                                    "which a Bambu Lab printer does not know\n";
                return m;
            }
            json doc;
            file >> doc;
            for (const auto& [id, row] : doc.at("filaments").items())
                m.emplace(id, row.at("bambu_id").get<std::string>());
        } catch (const std::exception& e) {
            std::cerr << "warning: " << path << " cannot be read (" << e.what() << "); filament ids are written as "
                                                                                 "OrcaSlicer names them\n";
            m.clear();
        }
        return m;
    }();
    const auto it = to_bambu.find(orca_filament_id);
    return it != to_bambu.end() ? it->second : orca_filament_id;
}
#endif

/// Per-plate figures the official CLI records after export (BambuStudio.cpp
/// 7262-7356 at 5873b5f): print time, filament per slot in grams, and each
/// object with its bounding box. OrcaSlicer's statistics carry no per-role
/// times (they are summed from the moves, below) and name the change count
/// total_filament_changes.
void record_plate_statistics(const Slic3r::Print& print, const Slic3r::Model& model,
                                    const Slic3r::DynamicPrintConfig& config, const Slic3r::DynamicPrintConfig& project,
                                    const Slic3r::GCodeProcessorResult& result, PlateOutcome& outcome,
                                    const Slic3r::Vec2d& plate_origin) {
    using Slic3r::PrintEstimatedStatistics;
    const PrintEstimatedStatistics& stat = result.print_statistics;
    const PrintEstimatedStatistics::Mode& mode =
        stat.modes[static_cast<size_t>(PrintEstimatedStatistics::ETimeMode::Normal)];
    outcome.total_predication = mode.time;
    outcome.main_predication  = mode.time - mode.prepare_time;
    outcome.prepare_predication = mode.prepare_time;
#ifdef ENGINE_BAMBU
    outcome.filament_change_times = int(stat.total_flush_filament_changes);
    for (const auto& [role, t] : mode.roles_times) {
        if (role == Slic3r::ExtrusionRole::erWipeTower || role == Slic3r::ExtrusionRole::erFlush)
            outcome.main_predication -= t;
        if (t > 0.f)
            outcome.feature_type_times.emplace_back(Slic3r::ExtrusionEntity::role_to_string(role), t);
    }
    for (const auto& [move, t] : mode.moves_times)
        if (move == Slic3r::EMoveType::Travel) {
            if (t > 0.f) outcome.feature_type_times.emplace_back("Travel", t);
            break;
        }
#else
#ifdef ENGINE_SNAPMAKER
    // Snapmaker Orca names the counter total_filamentchanges
    // (references/SnapmakerOrca/src/libslic3r/GCode/GCodeProcessor.hpp at bac6fd5).
    outcome.filament_change_times = int(stat.total_filamentchanges);
    // Snapmaker Orca keeps the time of each feature, as BambuStudio does
    // (roles_times: GCodeProcessor.hpp 60, filled at GCodeProcessor.cpp 5010,
    // at bac6fd5). The result left it out.
    for (const auto& [role, t] : mode.roles_times)
        if (t > 0.f)
            outcome.feature_type_times.emplace_back(Slic3r::ExtrusionEntity::role_to_string(role), t);
    for (const auto& [move, t] : mode.moves_times)
        if (move == Slic3r::EMoveType::Travel) {
            if (t > 0.f) outcome.feature_type_times.emplace_back("Travel", t);
            break;
        }
#else
    outcome.filament_change_times = int(stat.total_filament_changes);
    // OrcaSlicer from 2.5 keeps no time per feature in its statistics
    // (GCodeProcessor.hpp 94-106 at f92a7c0). Its preview shows them from a
    // sum of each move's own time, by the move's feature, and of the travels
    // (libvgcode ViewerImpl.cpp 1144-1155; MoveVertex::time,
    // GCodeProcessor.hpp 236-256). The same sum.
    {
        const size_t normal = static_cast<size_t>(PrintEstimatedStatistics::ETimeMode::Normal);
        std::map<Slic3r::ExtrusionRole, float> roles;
        float travel = 0.f;
        for (const auto& move : result.moves) {
            if (move.type == Slic3r::EMoveType::Extrude)
                roles[move.extrusion_role] += move.time[normal];
            else if (move.type == Slic3r::EMoveType::Travel)
                travel += move.time[normal];
        }
        for (const auto& [role, t] : roles)
            if (t > 0.f)
                outcome.feature_type_times.emplace_back(Slic3r::ExtrusionEntity::role_to_string(role), t);
        if (travel > 0.f)
            outcome.feature_type_times.emplace_back("Travel", travel);
    }
#endif
#endif
    const auto* filament_ids = dynamic_cast<const Slic3r::ConfigOptionStrings*>(config.option("filament_ids"));
    for (const auto& [extruder, volume] : stat.total_volumes_per_extruder) {
        const double density = extruder < result.filament_densities.size() ? result.filament_densities[extruder] : 1.;
        double main_volume = 0.;
        if (auto it = stat.model_volumes_per_extruder.find(extruder); it != stat.model_volumes_per_extruder.end())
            main_volume += it->second;
        if (auto it = stat.support_volumes_per_extruder.find(extruder); it != stat.support_volumes_per_extruder.end())
            main_volume += it->second;
        outcome.filaments.push_back(json{
            {"id", extruder + 1},
            {"filament_id", filament_ids && extruder < filament_ids->values.size() ? filament_ids->values[extruder] : std::string("unknown")},
            {"total_used_g", 0.001 * volume * density},
            {"main_used_g",  0.001 * main_volume * density}});
    }
#ifndef ENGINE_SNAPMAKER
    // A printer with more than one nozzle: the nozzle each filament printed
    // with (1 = left, 2 = right), the map the export writes to the plate's
    // slice_info filament_maps (record_plate_for_export), whether the
    // command line chose it (--filament-map, Manual) or the engine grouped
    // the filaments itself (the automatic modes write their grouping back to
    // the plate, BambuStudio.cpp 7660-7662 at v02.09.01.70). The project's
    // own filament_map is not this: an automatic mode leaves it as saved.
    // Snapmaker Orca's Print has no filament map at bac6fd5.
    if (const auto* nozzles = dynamic_cast<const Slic3r::ConfigOptionVectorBase*>(config.option("nozzle_diameter"));
        nozzles && nozzles->size() > 1) {
        outcome.filament_maps = print.get_filament_maps();
        if (const auto* mode = config.option("filament_map_mode"))
            outcome.filament_map_mode = mode->serialize();
        for (json& f : outcome.filaments) {
            const int id = f.value("id", 0);
            if (id >= 1 && id <= (int)outcome.filament_maps.size())
                f["extruder"] = outcome.filament_maps[id - 1];
        }
    }
#endif
#ifdef ENGINE_BAMBU
    // A nozzle rack (the H2C's right extruder, the H3C): the rack nozzle each
    // filament printed with, the map the grouping wrote back
    // (Print::get_filament_nozzle_maps; the G-code's filament_nozzle_map).
    if (const auto* counts = config.option<Slic3r::ConfigOptionIntsNullable>("extruder_max_nozzle_count");
        counts && std::any_of(counts->values.begin(), counts->values.end(), [](int v) { return v > 1; })) {
        outcome.filament_nozzle_map = print.get_filament_nozzle_maps();
        if (const auto* mode = config.option("filament_map_mode"))
            outcome.filament_map_mode = mode->serialize();
    }
#endif
    for (const Slic3r::ModelObject* object : model.objects) {
        bool printed = false;
        for (const Slic3r::ModelInstance* inst : object->instances)
            printed = printed || inst->print_volume_state != Slic3r::ModelInstancePVS_Fully_Outside;
        if (!printed) continue;
        // The box on this plate's bed. The model holds the project's scene,
        // where plate 2 and later sit at their place in the plate grid, so a
        // 132 mm object on a 256 mm bed read x = 369 there: off the bed, to
        // anything that checks the fit from the box. The plate's origin is
        // taken off, as the slice itself does (PlateScope).
        Slic3r::BoundingBoxf3 box = object_world_bbox(object);
        box.translate(Slic3r::Vec3d(-plate_origin.x(), -plate_origin.y(), 0.));
        const size_t triangles = object->facets_count();
        outcome.triangle_count += triangles;
        outcome.objects.push_back(json{
            {"id", object->id().id},
            {"name", object->name},
            {"triangle_count", triangles},
            {"bbox", {{"x", box.min.x()}, {"y", box.min.y()}, {"z", box.min.z()},
                      {"width", box.size().x()}, {"depth", box.size().y()}, {"height", box.size().z()}}}});
    }
    // The run's summary reads the project's settings, m_print_config, not
    // the plate's copy (BambuStudio.cpp 6905-6910; OrcaSlicer.cpp 6948-6953).
    if (project.has("layer_height"))          outcome.layer_height = float(project.opt_float("layer_height"));
    if (project.has("wall_loops"))            outcome.wall_loops   = project.opt_int("wall_loops");
    if (const auto* d = project.option<Slic3r::ConfigOptionPercent>("sparse_infill_density"))
        outcome.sparse_infill_density = float(d->value);
    (void)print;
}


void add_unsupported_heights(Slic3r::PrintObject& object, nlohmann::json& warning) {
    // The engine's check, run once more for what it throws away
    // (PrintObject::is_support_necessary: the same three lines, then
    // clear_support_layers, which also empties the regions it found).
    Slic3r::TreeSupport tree_support(object, object.slicing_parameters());
    tree_support.support_type = Slic3r::SupportType::stTreeAuto;
    tree_support.detect_overhangs(true);
    struct Clear {
        Slic3r::PrintObject& object;
        ~Clear() { object.clear_support_layers(); }
    } clear{object};
    int first = -1, last = -1, count = 0;
    double z_from = 0., z_to = 0.;
    const auto& layers = object.layers();
    for (size_t i = 0; i < layers.size(); ++i) {
        if (layers[i]->sharp_tails.empty() && layers[i]->cantilevers.empty())
            continue;
        if (first < 0) { first = int(i) + 1; z_from = layers[i]->print_z; }
        last = int(i) + 1; z_to = layers[i]->print_z;
        ++count;
    }
    if (first < 0)
        return;
    std::ostringstream where;
    where << std::fixed << std::setprecision(2) << "layers " << first << " to " << last << " (z " << z_from << " to " << z_to
          << " mm), " << count << " in all";
    // The engine's message stays as it is: callers read it. Where the regions
    // are is a field of its own.
    warning["unsupported_regions"] = where.str();
    warning["first_layer"] = first; warning["last_layer"] = last;
    warning["z_from"] = z_from;     warning["z_to"] = z_to;
    const std::string name = object.model_object()->name;
    emit_event({{"event","warning"}, {"tag","UnsupportedRegions"}, {"object", name},
                {"first_layer", first}, {"last_layer", last}, {"z_from", z_from}, {"z_to", z_to}, {"layers", count},
                {"message", name + " has regions without support in " + where.str() + "."}});
}

#ifdef ENGINE_ORCA
void note_support_coverage_not_checked(const Slic3r::Print& print, PlateOutcome& outcome) {
    // --no-check turns Bambu Studio's check off too.
    if (print.get_no_check_flag())
        return;
    std::string names;
    for (const Slic3r::PrintObject* object : print.objects()) {
        // The objects Bambu Studio checks: supports on, of a tree type
        // (PrintObject.cpp 1367 at 7aff212). loverhangs holds what the tree
        // supports were to cover (TreeSupport::detect_overhangs).
        if (!object->config().enable_support.value || !Slic3r::is_tree(object->config().support_type.value) ||
            std::none_of(object->layers().begin(), object->layers().end(),
                         [](const Slic3r::Layer* layer) { return !layer->loverhangs.empty(); }))
            continue;
        const std::string name = "'" + object->model_object()->name + "'";
        if (names.find(name) == std::string::npos)
            names += (names.empty() ? "" : ", ") + name;
    }
    if (names.empty())
        return;
#ifdef ENGINE_SNAPMAKER
    const std::string engine = "Snapmaker Orca";
#else
    const std::string engine = "OrcaSlicer";
#endif
    const std::string message = "The " + engine + " engine does not check whether tree supports reach every overhang, and "
                                "this plate has overhangs to support (" + names + "): no warning here does not mean that "
                                "all of them are supported.";
    emit_event({{"event","warning"}, {"tag","SupportCoverageNotChecked"}, {"plate_id", outcome.plate_id}, {"message", message}});
    outcome.warnings.push_back(json{{"message", message}, {"level", "warning"}, {"tag", "SupportCoverageNotChecked"}});
}
#endif

#ifdef ENGINE_BAMBU
void correct_filament_volume_line(const std::string& gcode_path) {
    boost::nowide::fstream file(gcode_path, std::ios::in | std::ios::out | std::ios::binary);
    if (!file)
        return;
    // The line is in the header block at the start of the file.
    std::string head(size_t(1) << 16, '\0');
    file.read(&head[0], std::streamsize(head.size()));
    head.resize(size_t(file.gcount()));
    file.clear();
    const std::string label = "; total filament volume [cm^3] : ";
    const size_t at = head.find(label);
    if (at == std::string::npos)
        return;
    const size_t begin = at + label.size();
    size_t end = head.find('\n', begin);
    if (end == std::string::npos)
        return;
    if (end > begin && head[end - 1] == '\r')
        --end;
    std::string corrected;
    std::istringstream values(head.substr(begin, end - begin));
    for (std::string value; std::getline(values, value, ',');) {
        char* rest = nullptr;
        const double mm3 = std::strtod(value.c_str(), &rest);
        if (rest == value.c_str())
            return;   // not a number: leave the line as the engine wrote it
        std::ostringstream text;
        text << std::fixed << std::setprecision(2) << mm3 / 1000.;
        corrected += (corrected.empty() ? "" : ",") + text.str();
    }
    if (corrected.empty() || corrected.size() > end - begin)
        return;
    corrected.resize(end - begin, ' ');
    file.seekp(std::streamoff(begin));
    file.write(corrected.data(), std::streamsize(corrected.size()));
}
#endif

void warn_purge_waste(PlateOutcome& outcome) {
    if (outcome.filament_change_times <= 0)
        return;   // one filament: nothing is purged
    double total_g = 0., main_g = 0.;
    for (const auto& filament : outcome.filaments) {
        total_g += filament.value("total_used_g", 0.);
        main_g  += filament.value("main_used_g", 0.);
    }
    const double waste_g = std::max(0., total_g - main_g);
    // The time spent purging: the flush into the chute and the prime tower
    // (erFlush and erWipeTower, the two the official takes off the model's
    // print time, BambuStudio.cpp 7262-7356).
    double flush_s = 0.;
    for (const auto& [feature, seconds] : outcome.feature_type_times)
        if (feature == "Flush" || feature == "Prime tower")
            flush_s += seconds;
    const double waste_share = total_g > 0. ? waste_g / total_g : 0.;
    const double time_share  = outcome.total_predication > 0.f ? flush_s / outcome.total_predication : 0.;
    if (waste_share < 0.3 && time_share < 0.3)
        return;
    const auto percent = [](double share) { return std::to_string(int(share * 100. + 0.5)) + "%"; };
    const auto grams   = [](double g) { std::ostringstream text; text << std::fixed << std::setprecision(1) << g; return text.str(); };
    const std::string message =
        "Purging takes " + grams(waste_g) + " g of the " + grams(total_g) + " g of filament (" + percent(waste_share) +
        ") and " + percent(time_share) + " of the print time, in " + std::to_string(outcome.filament_change_times) +
        " filament changes. Fewer colours on this plate, or a printer with a nozzle for each filament, reduce it.";
    emit_event({{"event","warning"}, {"tag","ExcessivePurgeWaste"},
                {"waste_g", waste_g}, {"waste_share", waste_share},
                {"flush_time_s", flush_s}, {"flush_time_share", time_share},
                {"filament_changes", outcome.filament_change_times},
                {"message", message}});
    if (outcome.warning_message.empty())   // the engine's own last warning stays
        outcome.warning_message = message;
    outcome.warnings.push_back(json{{"message", message}, {"level", "warning"}, {"tag", "ExcessivePurgeWaste"},
                                    {"waste_g", waste_g}, {"waste_share", waste_share},
                                    {"flush_time_s", flush_s}, {"flush_time_share", time_share},
                                    {"filament_changes", outcome.filament_change_times}});
}

/// The slice result of one plate in the shape the GUI stores it into a
/// project (PartPlateList::store_to_3mf_structure, slic3r/GUI/PartPlate.cpp
/// at 5873b5f): G-code file, predicted time, weight, filaments used per slot
/// (PlateData::parse_filament_info), and the processor's per-plate facts.
void record_plate_for_export(CliRunContext& context, const Slic3r::Print& print, const Slic3r::Model& model,
                                    const Slic3r::DynamicPrintConfig& config,
                                    Slic3r::GCodeProcessorResult& result, const std::string& gcode_file,
                                    PlateOutcome& outcome, const Slic3r::Vec2d& plate_origin) {
    auto pd = std::make_shared<Slic3r::PlateData>();
    pd->plate_index      = std::max(0, outcome.plate_id - 1);
    pd->gcode_file       = gcode_file;
    pd->is_sliced_valid  = true;
    pd->gcode_prediction = std::to_string(int(result.print_statistics
        .modes[static_cast<size_t>(Slic3r::PrintEstimatedStatistics::ETimeMode::Normal)].time));
    pd->toolpath_outside         = result.toolpath_outside;
    pd->timelapse_warning_code   = result.timelapse_warning_code;
    pd->is_label_object_enabled  = result.label_object_enabled;
#ifndef ENGINE_SNAPMAKER
    // OrcaSlicer 2.4 writes these per-plate filament-map facts into the 3MF;
    // Snapmaker's PlateData has no such fields at bac6fd5, so its plates carry
    // none of them.
    pd->limit_filament_maps      = result.limit_filament_maps;
    pd->layer_filaments          = result.layer_filaments;
    pd->filament_change_sequence = result.filament_change_sequence;
    pd->nozzle_change_sequence   = result.nozzle_change_sequence;
    pd->optimal_assignment       = result.optimal_assignment;
    pd->filament_maps            = print.get_filament_maps();
#endif
    const double weight = print.print_statistics().total_weight;
    if (weight != 0.) {
        char text[32];
        std::snprintf(text, sizeof text, "%.2f", weight);
        pd->gcode_weight = text;
    }
    pd->is_support_used = print.is_support_used();
    pd->parse_filament_info(&result);
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    // OrcaSlicer from 2.5 (PartPlateList::store_to_3mf_structure, PartPlate.cpp 8485-8523
    // at f92a7c0): the first layer's time comes from the slice result, and the
    // mixed filaments the plate printed with are listed (the slots the tool
    // ordering met, not the ones only assigned).
    pd->first_layer_time = std::to_string(result.initial_layer_time);
    {
        std::vector<unsigned int> used_mixed = result.used_mixed_filaments;
        if (used_mixed.empty())
            used_mixed = print.get_slice_used_mixed_filaments();
        const auto& fila_types  = print.config().filament_type.values;
        const auto& fila_colors = print.config().filament_colour.values;
        const auto& fila_comps  = print.config().filament_mixed_components.values;
        for (const unsigned int fid : used_mixed) {
            Slic3r::PlateMixedFilamentInfo mixed_info;
            mixed_info.id = (int)fid + 1;
            if (fid < fila_types.size())  mixed_info.type       = fila_types[fid];
            if (fid < fila_colors.size()) mixed_info.color      = fila_colors[fid];
            if (fid < fila_comps.size())  mixed_info.components = fila_comps[fid];
            pd->mixed_filaments_info.push_back(mixed_info);
        }
    }
#endif
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    // --export-statistics: the same JSON goes into the exported project
    // (PartPlate.cpp 8500-8501 and bbs_3mf.cpp 9080-9085 at f92a7c0).
    if (context.export_statistics)
        pd->statistics = Slic3r::gcode_statistics_json(result);
#endif
    // What the official export adds per plate (BambuStudio.cpp 7514-7532;
    // OrcaSlicer.cpp 6323-6343): the skipped objects, the printer model id,
    // the nozzle diameters, and each used filament's type, colour and id.
    pd->skipped_objects.assign(outcome.skipped_objects.begin(), outcome.skipped_objects.end());
    if (outcome.settings_merge && !outcome.settings_merge->printer_model_id.empty())
        pd->printer_model_id = outcome.settings_merge->printer_model_id;
    else if (!context.g_preset_printer_model_id.empty())
        pd->printer_model_id = context.g_preset_printer_model_id;
    if (const auto* nozzles = config.option("nozzle_diameter"))
        pd->nozzle_diameters = nozzles->serialize();
    {
        Slic3r::DynamicPrintConfig types = config;
        const auto* colours        = config.option<Slic3r::ConfigOptionStrings>("filament_colour");
        const auto* ids            = config.option<Slic3r::ConfigOptionStrings>("filament_ids");
        const auto* filament_types = config.option<Slic3r::ConfigOptionStrings>("filament_type");
        // An entry is read at the filament's index only while the list HAS one.
        // filament_ids' own default is an empty list (PrintConfig.cpp 2851-2852
        // at 5873b5f, `new ConfigOptionStrings()`), and BambuStudio saves every
        // project without it — it is a nocli key — so a project that states no
        // ids carries the option with no entry at all, and get_at() then reads
        // values.front() of an empty vector (Config.hpp 681-684), a null
        // dereference. The desktop never meets that shape because its
        // PresetBundle fans every per-filament array out to the filament count
        // (PresetBundle::full_fff_config), so filament_ids always has one entry
        // per filament there. Take upstream's own fallbacks for the empty case:
        // the empty tray id, "#FFFFFF", and get_filament_type's own empty return
        // for a project without a filament list of its own.
        for (auto& info : pd->slice_filaments_info) {
            std::string display_type;
            info.type        = filament_types && !filament_types->values.empty()
                                   ? types.get_filament_type(display_type, info.id) : std::string();
            info.color       = colours && !colours->values.empty() ? colours->get_at(info.id) : "#FFFFFF";
            info.filament_id = ids && !ids->values.empty() ? ids->get_at(info.id) : "";
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
            // A Bambu Lab printer, told as the engine tells it (Print::is_BBL_printer: the printer_model's start).
            if (const auto* printer_model = config.option<Slic3r::ConfigOptionString>("printer_model");
                printer_model != nullptr && printer_model->value.compare(0, 9, "Bambu Lab") == 0)
                info.filament_id = bambu_catalog_filament_id(info.filament_id);
#endif
        }
    }
#ifdef ENGINE_BAMBU
    // --skip-useless-pick: a plate of one object needs no object labels
    // (BambuStudio.cpp 7486-7498).
    if (context.g_skip_useless_pick) {
        int printable = 0;
        for (const Slic3r::ModelObject* object : model.objects)
            for (const Slic3r::ModelInstance* inst : object->instances)
                printable += inst->printable && inst->print_volume_state == Slic3r::ModelInstancePVS_Inside ? 1 : 0;
        if (printable == 1)
            pd->is_label_object_enabled = false;
    }
#endif
    outcome.plate_data = pd;
    // The plate's first-layer boxes, Metadata/plate_N.json (BambuStudio.cpp
    // 8021-8125; OrcaSlicer.cpp 6833-6935), on the plate: the objects' boxes
    // come without the plate offset (PrintObject::get_first_layer_bbox,
    // shift_without_plate_offset), and the tower's corners take the plate's
    // origin off (BambuStudio.cpp 8107-8108; OrcaSlicer.cpp 6938-6939).
    {
        auto bbox = std::make_shared<Slic3r::PlateBBoxData>();
        const auto* seq = config.option<Slic3r::ConfigOptionEnum<Slic3r::PrintSequence>>("print_sequence");
        bbox->is_seq_print = seq && seq->value == Slic3r::PrintSequence::ByObject;
        if (const auto* bed = config.option<Slic3r::ConfigOptionEnum<Slic3r::BedType>>("curr_bed_type"))
            bbox->bed_type = Slic3r::bed_type_to_gcode_string(bed->value);
        bbox->first_extruder = print.get_tool_ordering().first_extruder();
#ifdef ENGINE_BAMBU
        if (const auto* nozzles = dynamic_cast<const Slic3r::ConfigOptionFloatsNullable*>(config.option("nozzle_diameter")))
#else
        if (const auto* nozzles = dynamic_cast<const Slic3r::ConfigOptionFloats*>(config.option("nozzle_diameter")))
#endif
            bbox->nozzle_diameter = float(nozzles->get_at(bbox->first_extruder));
        Slic3r::BoundingBoxf bbox_all;
        for (Slic3r::PrintObject* obj : const_cast<Slic3r::Print&>(print).objects()) {
            Slic3r::BBoxData data;
            const auto bb = Slic3r::unscaled(obj->get_first_layer_bbox(data.area, data.layer_height, data.name));
            bbox_all.merge(bb);
            data.area *= float(SCALING_FACTOR * SCALING_FACTOR);
            data.id   = int(obj->id().id);
            data.bbox = {bb.min.x(), bb.min.y(), bb.max.x(), bb.max.y()};
            bbox->bbox_objs.emplace_back(std::move(data));
        }
        if (print.has_wipe_tower()) {
            const auto corners = print.first_layer_wipe_tower_corners();
            if (!corners.empty()) {
                auto bb = Slic3r::unscaled(Slic3r::BoundingBox(corners[0], corners[2]));
                bb.min -= plate_origin;
                bb.max -= plate_origin;
                bbox_all.merge(bb);
                Slic3r::BBoxData data;
                data.name = "wipe_tower";
                data.id   = std::max(0, outcome.plate_id - 1) + 1000;
                data.bbox = {bb.min.x(), bb.min.y(), bb.max.x(), bb.max.y()};
                bbox->bbox_objs.emplace_back(std::move(data));
            }
        }
        bbox->bbox_all = {bbox_all.min.x(), bbox_all.min.y(), bbox_all.max.x(), bbox_all.max.y()};
        for (const auto& info : pd->slice_filaments_info) {
            bbox->filament_ids.push_back(info.id);
            bbox->filament_colors.push_back(info.color);
        }
        outcome.plate_bbox = bbox;
    }
}

/// The objects a G-code check names: each instance's label id is the one the
/// G-code carries (ModelInstance::get_labeled_id, Model.hpp in both engines);
/// -1 is what the processor records for moves outside any object.
static std::string label_names(const Slic3r::Model& model, const std::set<int>& labels) {
    std::string out;
    for (int label : labels) {
        std::string name;
        if (label < 0) {
            name = "the prime tower, skirt or brim";
        } else {
            for (const Slic3r::ModelObject* object : model.objects)
                for (const Slic3r::ModelInstance* inst : object->instances)
                    if (int(inst->get_labeled_id()) == label) name = "'" + object->name + "'";
            if (name.empty()) name = "object " + std::to_string(label);
        }
        if (out.find(name) != std::string::npos) continue;
        out += (out.empty() ? "" : ", ") + name;
    }
    return out;
}

/// The official checks after export (BambuStudio.cpp 7024-7047, 7187-7243,
/// 7297-7326 at 5873b5f): toolpath conflicts, the critical slicing warnings
/// the official CLI refuses, the G-code check bits and unprintable filaments.
/// Each refusal names what it found. Orca's CLI maps every G-code check bit to
/// CLI_GCODE_PATH_IN_UNPRINTABLE_AREA (OrcaSlicer.cpp 7217-7227); both builds
/// use the finer Bambu mapping here.
bool post_slice_checks(const Slic3r::Print& print, const Slic3r::Model& model,
                              const Slic3r::GCodeProcessorResult& result, PlateOutcome& outcome) {
    (void)print;
    if (result.conflict_result.has_value()) {
        const auto& c = *result.conflict_result;
        set_outcome_failure(outcome, CLI_GCODE_PATH_CONFLICTS,
            "Toolpaths of '" + c._objName1 + "' and '" + c._objName2 + "' meet at height " +
            mm_text(c._height) + " mm.");
        return false;
    }
    // With --no-check the official CLI does not stop on the critical warnings
    // (BambuStudio.cpp 7132-7142; OrcaSlicer.cpp 7185-7197 at f92a7c0). With
    // --strict, OrcaSlicer from 2.5 stops on a non-critical one (7171-7183);
    // the warnings are walked in the order they came, as the official loop does.
    // Only the engine's slicing warnings count: the settings check's own notes
    // (level "warning") are not in the official list.
    for (const json& w : outcome.warnings) {
        const std::string tag = w.value("tag", ""), level = w.value("level", "");
        if (level == "non_critical") {
            if (outcome.strict) {
                // The engine's words first, then what the load noted (the
                // exception path does the same, cli_slice_run.cpp).
                slicer_cli::add_engine_reason(outcome.error_reason, w.value("message", "").c_str());
                set_outcome_failure(outcome, CLI_SLICING_ERROR, outcome.error_reason);
                return false;
            }
            continue;
        }
        if (level != "critical")
            continue;
        if (!outcome.no_check && (tag == "SlicingEmptyGcodeLayers" || tag == "SlicingGcodeOverlap")) {
            slicer_cli::add_engine_reason(outcome.error_reason, w.value("message", "").c_str());
            set_outcome_failure(outcome, CLI_SLICING_ERROR, outcome.error_reason);
            return false;
        }
    }
#ifdef ENGINE_SNAPMAKER
    // This engine checks no toolpath against the bed (below), so a tower that
    // cannot fit prints past the edge without a word. It is told, not refused:
    // the engine's own command line slices it. Only a tower larger than the bed:
    // the room beside the objects is judged by their boxes, and a tower can
    // stand inside a hollow one.
    if (print.has_wipe_tower() && outcome.tower_exceeds_bed) {
        emit_event({{"event","warning"}, {"tag","PrimeTowerDoesNotFit"}, {"plate_id", outcome.plate_id},
                    {"message", outcome.tower_misfit}});
        outcome.warnings.push_back(json{{"message", outcome.tower_misfit}, {"level", "warning"}, {"tag", "PrimeTowerDoesNotFit"}});
    }
#endif
#ifndef ENGINE_SNAPMAKER
    // The post-slice G-code check (gcode_check_result) and the unprintable
    // filament result are OrcaSlicer 2.4 only; the Snapmaker fork's
    // GCodeProcessorResult carries neither at bac6fd5, so its CLI has nothing
    // to check here (and no CLI_GCODE_PATH_IN_UNPRINTABLE_AREA code either).
    const int code = result.gcode_check_result.error_code;
    if (code != 0 && code != (1 << 11)) {
        std::set<int> labels;
        for (const auto& [extruder, entries] : result.gcode_check_result.print_area_error_infos)
            for (const auto& [filament, label] : entries) labels.insert(label);
        for (const auto& [extruder, entries] : result.gcode_check_result.print_height_error_infos)
            for (const auto& [filament, label] : entries) labels.insert(label);
        std::string where = label_names(model, labels);
        if (code & 0b1100) {
            std::string detail = where.empty()
                ? "The objects themselves are inside the bed, so the cause is the prime tower, a skirt, a brim or support."
                : "It comes from " + where + ".";
            // A negative label is the prime tower, skirt or brim (label_names):
            // say what moves it, after the existing text.
            if (!labels.empty() && *labels.begin() < 0)
                detail += outcome.tower_misfit.empty()
                    ? " Move the prime tower with --wipe-tower-x and --wipe-tower-y, or turn it off with --enable-prime-tower=0."
                    : " " + outcome.tower_misfit;
            set_outcome_failure(outcome, CLI_GCODE_PATH_OUTSIDE, detail);
        } else if (code & 0b10000) {
            set_outcome_failure(outcome, CLI_GCODE_IN_WRAPPING_DETECT_AREA,
                                where.empty() ? std::string() : "It comes from " + where + ".");
        } else {
            // The official sentence names no way out. On such a printer
            // each nozzle reaches only a part of the bed.
            set_outcome_failure(outcome, CLI_GCODE_PATH_IN_UNPRINTABLE_AREA,
                                (where.empty() ? std::string() : "It comes from " + where + ". ") +
                                "Each nozzle of this printer reaches only a part of the bed; --arrange 1 places the "
                                "plate's objects again.");
        }
        return false;
    }
    if (!result.filament_printable_reuslt.conflict_filament.empty()) {
        std::string slots;
        for (int f : result.filament_printable_reuslt.conflict_filament)
            slots += (slots.empty() ? "" : ", ") + std::to_string(f + 1);
        set_outcome_failure(outcome, CLI_FILAMENT_UNPRINTABLE_ON_FIRST_LAYER,
                            "Filament slot(s) " + slots + " cannot print on the " +
                            result.filament_printable_reuslt.plate_name + " plate.");
        return false;
    }
#endif // ENGINE_SNAPMAKER
    return true;
}

} // namespace slicer_cli
