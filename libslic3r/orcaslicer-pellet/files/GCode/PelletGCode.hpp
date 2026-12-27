#ifndef slic3r_PelletGCode_hpp_
#define slic3r_PelletGCode_hpp_

// From GingerSlicer (https://github.com/gingeradditive/GingerSlicer, AGPL-3.0, commit 0df904f1),
// src/libslic3r/GCode.cpp and GCodeWriter.cpp: the commands for the heating zones and for the screw
// of a pellet printer. Every function gives an empty string when its feature is off.

#include "../GCodeWriter.hpp"
#include "../PrintConfig.hpp"

#include <set>
#include <sstream>
#include <string>
#include <string_view>

namespace Slic3r { namespace PelletGCode {

inline bool has_zones(const PrintConfig &config)
{
    return config.pellet_modded_printer.value && config.multi_zone.value;
}

// tool is -1 on a printer with one extruder. After the first layer only the zones that change are set, except
// after a change of filament, which sets every zone (not in GingerSlicer, which leaves those of the filament before).
inline std::string zone_temperatures(const PrintConfig &config, unsigned int filament_id, int tool, bool first_layer, bool wait, bool every_zone)
{
    std::string out;
    if (! has_zones(config))
        return out;
    for (int zone = config.multi_zone_number.value; zone > 0; -- zone) {
        const std::string key   = "multi_zone_" + std::to_string(zone);
        const int         first = config.option<ConfigOptionInts>(key + "_initial_layer")->get_at(filament_id);
        const int         later = config.option<ConfigOptionInts>(key + "_temperature")->get_at(filament_id);
        const int         temp  = first_layer || (every_zone && later <= 0) ? first : later;
        if (temp <= 0 || (! every_zone && first == later))
            continue;
        std::string  line = GCodeWriter::set_temperature(temp, config.gcode_flavor.value, wait, tool,
                                                         "set zone " + std::to_string(zone) + " temperature");
        const size_t pos  = line.find(" ; ");
        if (pos != std::string::npos)
            out += line.insert(pos, " Z" + std::to_string(zone));
    }
    return out;
}

// The volume of one turn of the screw, and of the motor that feeds the pellets.
inline std::string rotation_volumes(const PrintConfig &config, unsigned int filament_id)
{
    // The command is Klipper's.
    if (! config.pellet_modded_printer.value || ! config.use_extruder_rotation_volume.value || config.gcode_flavor.value != gcfKlipper)
        return {};
    std::ostringstream gcode;
    auto add = [&gcode](const std::string &name, double value) {
        gcode << "SET_EXTRUDER_ROTATION_DISTANCE EXTRUDER=" << name << " DISTANCE=" << value << "\n";
    };
    // The screw is the printer's: several filaments can share it. Its volume is the filament's.
    const bool         one_screw = config.single_extruder_multi_material.value || config.nozzle_diameter.values.size() < 2;
    const unsigned int screw     = one_screw ? 0 : filament_id;
    add(screw > 0 ? "extruder" + std::to_string(screw) : std::string("extruder"), config.extruder_rotation_volume.get_at(filament_id));
    if (config.use_active_pellet_feeding.value && ! config.active_feeder_motor_name.get_at(filament_id).empty())
        add(config.active_feeder_motor_name.get_at(filament_id), config.mixing_stepper_rotation_volume.get_at(filament_id));
    return gcode.str();
}

// Everything a change of filament sets.
inline std::string filament_change(const PrintConfig &config, unsigned int filament_id, bool first_layer)
{
    return rotation_volumes(config, filament_id) +
        zone_temperatures(config, filament_id, config.single_extruder_multi_material.value ? -1 : int(filament_id), first_layer, false, true);
}

// The settings that PelletPrintConfig.inc adds. GCode::append_full_config leaves them out of the
// settings block of every other printer, whose G-code must be the one of the engine without them.
inline bool is_pellet_setting(const std::string &key)
{
    static const std::set<std::string_view> keys {
        "active_feeder_motor_name", "adaptive_layer_min_height", "adaptive_layer_surface_step", "cooling_time_per_cross_section",
        "extruder_rotation_volume", "mixing_stepper_rotation_volume", "pellet_adaptive_layer_height", "use_active_pellet_feeding",
        "use_extruder_rotation_volume", "volume_based_cooling"
    };
    return keys.count(key) > 0 || key.rfind("multi_zone", 0) == 0 || key.rfind("pellet_ers_", 0) == 0 || key.rfind("single_path_", 0) == 0;
}

}} // namespace Slic3r::PelletGCode

#endif // slic3r_PelletGCode_hpp_
