// cli_import_positions.cpp — see cli_import_positions.hpp.
#include "cli_import_positions.hpp"
#include "cli_events.hpp"
#include "cli_options.hpp"
#include "cli_result_json.hpp"

#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"

#include <algorithm>
#include <map>

#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
#include <nlohmann/json.hpp>

namespace slicer_cli {

bool import_positions(const CliOptions& o, bool is_bbl_3mf, Slic3r::Model& model, Slic3r::DynamicPrintConfig& config,
                      Slic3r::PlateDataPtrs& plate_data, bool& applied, StepResult& result) {
    using namespace Slic3r;
    using json = nlohmann::json;
    applied = false;
#ifdef ENGINE_ORCA
    (void)o; (void)is_bbl_3mf; (void)model; (void)config; (void)plate_data; (void)result;
    return true;
#else
    const std::string json_path = o.given_flag("import_positions") ? o.cli.opt_string("import_positions") : std::string();
    if (json_path.empty())
        return true;
    const auto refuse = [&](int code, const std::string& message) {
        result.code    = code;
        result.message = message;
        return false;
    };
    // BambuStudio.cpp 2508-2534 at 7aff212.
    if (!is_bbl_3mf)
        return refuse(CLI_INVALID_PARAMS, "--import-positions places the objects of a Bambu Studio project 3MF; this input is not one");
    static const std::vector<std::string> conflict_opts = {
        "arrange", "orient", "rotate", "rotate_x", "rotate_y", "scale",
        "repetitions", "convert_unit", "assemble", "ensure_on_bed",
        "clone_objects", "load_assemble_list",
        "allow_rotations", "allow_multicolor_oneplate", "avoid_extrusion_cali_region"};
    for (const std::string& opt : conflict_opts)
        if (o.given_flag(opt)) {
            std::string flag = opt;
            std::replace(flag.begin(), flag.end(), '_', '-');
            return refuse(CLI_INVALID_PARAMS, "--import-positions cannot be used together with --" + flag +
                                                  ": the file gives every object's place; drop one of the two");
        }
    if (!boost::filesystem::exists(json_path))
        return refuse(CLI_FILE_NOTFOUND, "--import-positions: cannot find " + json_path + "; check the file's path");
    // BambuStudio.cpp 5537-5541 at 7aff212.
    if (model.objects.empty())
        return refuse(CLI_INVALID_PARAMS, "--import-positions: the project has no objects to place");

    // import_position_config_from_file (PositionConfigImport.cpp 19-158 at
    // 7aff212). A file that cannot be read is CLI_DATA_FILE_ERROR, another
    // printer model CLI_INVALID_PARAMS (BambuStudio.cpp 5546-5553).
    json root;
    try {
        boost::nowide::ifstream ifs(json_path.c_str());
        if (!ifs.is_open())
            return refuse(CLI_DATA_FILE_ERROR, "--import-positions: failed to open the positions file " + json_path);
        ifs >> root;
    } catch (const std::exception& e) {
        return refuse(CLI_DATA_FILE_ERROR, std::string("--import-positions: failed to parse the positions file: ") + e.what());
    }
    if (!root.contains("type") || !root["type"].is_string() || root["type"].get<std::string>() != "bbs_arrange_config" ||
        !root.contains("plates") || !root["plates"].is_array())
        return refuse(CLI_DATA_FILE_ERROR, "--import-positions: " + json_path + " is not a valid arrange positions file "
                                           "(type bbs_arrange_config, with a list of plates)");
    const std::string expected_printer_model = config.has("printer_model") ? config.opt_string("printer_model") : std::string();
    const std::string json_printer_model = root.value("printer_model", std::string());
    if (!json_printer_model.empty() && !expected_printer_model.empty() && json_printer_model != expected_printer_model)
        return refuse(CLI_INVALID_PARAMS, "--import-positions: printer model mismatch: the positions file has '" + json_printer_model +
                                              "', but the current printer model is '" + expected_printer_model + "'");

    try {
        // The plates the file names (PositionConfigImport.cpp 59-62;
        // PartPlateList::MAX_PLATES_COUNT, PartPlate.hpp 843).
        const int plate_count = root.value("plate_count", 1);
        while ((int)plate_data.size() < plate_count && (int)plate_data.size() < 36) {
            auto* pd = new PlateData();
            pd->plate_index = int(plate_data.size());
            plate_data.push_back(pd);
        }
        // PositionConfigImport.cpp 12-17, 64-109: an object is matched by its
        // first instance's 3MF p:UUID, else by its backup id.
        const auto identity = [&model](ModelObject* mo) {
            if (mo && !mo->instances.empty() && mo->instances.front() && !mo->instances.front()->uuid.empty())
                return mo->instances.front()->uuid;
            return std::to_string(mo ? model.get_object_backup_id(*mo) : -1);
        };
        std::map<std::string, int> uuid_to_obj;
        for (size_t i = 0; i < model.objects.size(); ++i)
            if (model.objects[i])
                uuid_to_obj[identity(model.objects[i])] = (int)i;
        int applied_count = 0, missing = 0;
        for (const auto& jplate : root["plates"]) {
            if (!jplate.contains("objects") || !jplate["objects"].is_array())
                continue;
            for (const auto& jobj : jplate["objects"]) {
                const std::string uuid = jobj.value("uuid", std::string());
                const auto it = uuid_to_obj.find(uuid);
                if (uuid.empty() || it == uuid_to_obj.end() || !jobj.contains("instances")) {
                    missing++;
                    continue;
                }
                ModelObject* mo = model.objects[it->second];
                for (const auto& jinst : jobj["instances"]) {
                    const int inst_idx = jinst.value("instance_index", -1);
                    if (inst_idx < 0 || inst_idx >= (int)mo->instances.size() || !mo->instances[inst_idx]) {
                        missing++;
                        continue;
                    }
                    ModelInstance* mi = mo->instances[inst_idx];
                    mi->set_offset(Vec3d(jinst.value("position_x", 0.0), jinst.value("position_y", 0.0), mi->get_offset().z()));
                    Vec3d rotation = mi->get_rotation();
                    rotation.z()   = jinst.value("rotation_z", 0.0);
                    mi->set_rotation(rotation);
                    mi->arrange_order = jinst.value("arrange_order", 0);
                    if (jinst.contains("printable"))
                        mi->printable = jinst["printable"].get<bool>();
                    mo->invalidate_bounding_box();
                    applied_count++;
                }
            }
        }
        // The prime tower of each plate (PositionConfigImport.cpp 114-151).
        auto* tower_x_opt = config.opt<ConfigOptionFloats>("wipe_tower_x", true);
        auto* tower_y_opt = config.opt<ConfigOptionFloats>("wipe_tower_y", true);
        const int cur_plates = std::max(1, (int)plate_data.size());
        tower_x_opt->values.resize(cur_plates, tower_x_opt->values.empty() ? 0.0 : tower_x_opt->values.front());
        tower_y_opt->values.resize(cur_plates, tower_y_opt->values.empty() ? 0.0 : tower_y_opt->values.front());
        bool has_enabled = false, enabled = false;
        for (const auto& jplate : root["plates"]) {
            const int p_idx = jplate.value("plate_index", -1);
            if (p_idx < 0 || p_idx >= cur_plates || !jplate.contains("prime_tower") || !jplate["prime_tower"].is_object())
                continue;
            const json& src = jplate["prime_tower"];
            if (src.contains("position_x"))
                tower_x_opt->values[p_idx] = src["position_x"].get<double>();
            if (src.contains("position_y"))
                tower_y_opt->values[p_idx] = src["position_y"].get<double>();
            if (!has_enabled && src.contains("enabled")) {
                enabled     = src["enabled"].get<bool>();
                has_enabled = true;
            }
        }
        if (has_enabled)
            config.set_key_value("enable_prime_tower", new ConfigOptionBool(enabled));
        model.wipe_tower.positions.clear();
        model.wipe_tower.positions.resize(tower_x_opt->values.size());
        for (size_t i = 0; i < tower_x_opt->values.size(); ++i)
            model.wipe_tower.positions[i] = Vec2d(tower_x_opt->get_at(i), tower_y_opt->get_at(i));
        if (config.has("wipe_tower_rotation_angle"))
            model.wipe_tower.rotation = config.opt_float("wipe_tower_rotation_angle");
        applied = true;
        emit_event({{"event", "arranged"}, {"tag", "PositionsImported"}, {"path", json_path},
                    {"applied", applied_count}, {"missing", missing},
                    {"message", "--import-positions placed " + std::to_string(applied_count) + " instance(s); " +
                                    std::to_string(missing) + " entr" + (missing == 1 ? "y" : "ies") +
                                    " of the file matched no object"}});
    } catch (const std::exception& e) {
        // A value of the wrong type is a file the official cannot read either.
        return refuse(CLI_DATA_FILE_ERROR, std::string("--import-positions: failed to read the positions file: ") + e.what());
    }
    return true;
#endif
}

} // namespace slicer_cli
