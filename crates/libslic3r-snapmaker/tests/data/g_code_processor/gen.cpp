// Generator of the vectors of tests/g_code_processor.rs: libslic3r's GCode/GCodeProcessor.cpp at the pin
// (references/SnapmakerOrca/src/libslic3r; the override layer has no copy of it).
//
// Build, with BUILD = a built tree of the Snapmaker Orca engine (docs/building.md, -DENGINE=snapmaker) and DATA = this
// directory: compile with the compile line the build uses for a libslic3r source, then link with the build's
// libslic3r_core and the libraries it links:
//
//   c++ <the build's defines, include directories and flags> -c $DATA/gen.cpp -o gen.o
//   c++ gen.o $BUILD/libslic3r_core.a <the libraries libslic3r_core links> -o gen
//   ./gen <an empty directory> vectors.txt && gzip -9 -n < vectors.txt > $DATA/g_code_processor.txt.gz
//
// The vectors in this directory were made on macOS arm64 with Apple clang. GEN_MOVES=1 writes every move instead of the
// hash of 64, to find the move that differs.
//
// The G-code of a case is made from a fixed sequence of numbers: moves that a print could have, every command and every
// comment the processor reads, and some it must not take. The file is a list of cases:
//
//   case <name> <mode>       mode "stream": initialize(), process_buffer(), finalize(true) with a PrintConfig;
//                            mode "file": process_file() of the G-code with its settings at the end
//   cfg <key> <value>        set_deserialize_strict() over the defaults (silent_mode is set by hand)
//   bbl                      s_IsBBLPrinter is set
//   in <count>               the next <count> lines are the G-code (of mode "file" without header and settings)
//   out <count>              the next <count> lines are the G-code after finalize(true)
//   warning <text>           a warning the print was given
//   s ...                    the statistics, a float as the hexadecimal of its bits
//   m <moves> <hash>         FNV-1a of the next 64 moves, each written as in write_move()
//   end

#include "libslic3r/libslic3r.h"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <boost/log/core.hpp>

using namespace Slic3r;

typedef std::vector<std::pair<std::string, std::string>> Settings;

static std::string fmt(const char *format, ...)
{
    char buf[1024];
    va_list args;
    va_start(args, format);
    vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    return buf;
}

static std::string bits(float v)
{
    uint32_t u;
    memcpy(&u, &v, 4);
    return fmt("%08x", u);
}

static std::string bits(double v)
{
    uint64_t u;
    memcpy(&u, &v, 8);
    return fmt("%016llx", (unsigned long long) u);
}

struct Random
{
    uint64_t state;
    explicit Random(uint64_t seed) : state(seed * 2654435761u + 12345) {}
    // 0 ... n - 1
    int  below(int n) { state = state * 6364136223846793005ull + 1442695040888963407ull; return int((state >> 33) % uint64_t(n)); }
    bool one_in(int n) { return below(n) == 0; }
    double between(double a, double b) { return a + (b - a) * below(100001) / 100000.; }
};

struct Case
{
    std::string name;
    bool        file{ false };
    bool        bbl{ false };
    int         tools{ 1 };
    int         lines{ 900 };
    Settings    settings;
};

// G-code as a print could have it, with everything the processor reads in between.
static std::string make_gcode(const Case &c, uint64_t seed)
{
    Random      r(seed);
    std::string g;
    auto        tag = [&c](GCodeProcessor::ETags t) { return ";" + GCodeProcessor::reserved_tag(t); };
    typedef GCodeProcessor::ETags T;
    auto line = [&g](const std::string &s) { g += s + "\n"; };

    line(tag(T::Total_Layer_Number_Placeholder));
    if (c.bbl)
        line(tag(T::Estimated_Printing_Time_Placeholder));
    line(tag(T::First_Line_M73_Placeholder));
    line(tag(T::Role) + "Custom");
    line("PRINT_START");
    line("M140 S65");
    line("M190 S60");
    line("M104 S220 T0");
    line("G28");
    line("G29");
    line("G90");
    line("M83");
    line("G1 Z5 F600");
    line("G1 X10 Y10 F12000");
    line("G1 X60 E12.5 F1200");
    line("M400 S3");
    line("G1 X10 Y10.4 E12.5");
    line("G92 E0");

    const char *roles[] = { "Inner wall", "Outer wall", "Overhang wall", "Sparse infill", "Internal solid infill", "Top surface",
        "Bottom surface", "Ironing", "Bridge", "Internal Bridge", "Gap infill", "Skirt", "Brim", "Support", "Support interface",
        "Support transition", "Prime tower", "Custom", "Multiple", "Outer wall", "Inner wall", "Sparse infill", "No such role" };
    double x = 10, y = 10.4, z = 0.2, e = 0, dir = 0;
    bool   rel_e = true, rel_xyz = false;
    int    layer = 0, layer_left = 0;
    auto   xy = [&](double nx, double ny) {
        std::string s = rel_xyz ? fmt(" X%.3f Y%.3f", nx - x, ny - y) : fmt(" X%.3f Y%.3f", nx, ny);
        x = nx; y = ny;
        return s;
    };
    auto ext = [&](double de) { e += de; return fmt(" E%.5f", rel_e ? de : e); };
    auto feed = [&]() { return r.one_in(4) ? fmt(" F%d", 60 * (5 + r.below(400))) : std::string(); };

    for (int i = 0; i < c.lines; ++ i) {
        if (layer_left -- == 0) {
            layer_left = 60 + r.below(80);
            ++ layer;
            line(tag(T::Layer_Change));
            line(fmt(";Z:%g", z));
            line(tag(T::Height) + (r.one_in(12) ? "0.2mm" : "0.2"));
            line("G1 E-.8 F1800");
            if (! rel_xyz)
                line(fmt("G1 Z%.3f F600", z));
            line("G1 E.8 F1800");
            z += 0.2;
            line("TIMELAPSE_TAKE_FRAME");
            line(tag(T::Role) + "Outer wall");
        }
        int k = r.below(1000);
        if (k < 560) {
            // a wall or an infill line: mostly a small turn, sometimes a corner
            double len = r.one_in(5) ? r.between(5, 40) : r.between(0.02, 3);
            dir += r.one_in(6) ? r.between(-3.2, 3.2) : r.between(-0.5, 0.5);
            double nx = std::min(260., std::max(0., x + len * cos(dir))), ny = std::min(260., std::max(0., y + len * sin(dir)));
            std::string s = "G1" + xy(nx, ny);
            if (r.one_in(40))
                s += fmt(" Z%.3f", rel_xyz ? 0.01 : z - 0.2);
            s += ext(len * r.between(0.02, 0.05)) + feed();
            line(s + (r.one_in(30) ? " ; a comment" : ""));
        } else if (k < 640) {
            double nx = r.between(0, 260), ny = r.between(0, 260);
            line((r.one_in(3) ? "G0" : "G1") + xy(nx, ny) + feed());
        } else if (k < 720) {
            // an arc: the end is the start turned around the centre
            double cx = r.between(-20, 20), cy = r.between(-20, 20), a = r.between(0.05, 6.2);
            bool   ccw = r.one_in(2);
            double s0 = sin(ccw ? a : -a), c0 = cos(ccw ? a : -a);
            double nx = x + cx - cx * c0 + cy * s0, ny = y + cy - cx * s0 - cy * c0;
            std::string ij = fmt(" I%.3f J%.3f", cx, cy);
            if (r.one_in(10))
                line((ccw ? "G3" : "G2") + fmt(" Z%.3f", rel_xyz ? 0.4 : z + 0.2) + ij + (r.one_in(4) ? " P2" : " P1") + feed());
            else if (r.one_in(12))
                line((ccw ? "G3" : "G2") + xy(nx, ny));
            else
                line((ccw ? "G3" : "G2") + xy(nx, ny) + ij + (r.one_in(5) ? "" : ext(a * hypot(cx, cy) * 0.033)) + feed());
        } else if (k < 760) {
            line(tag(T::Role) + roles[r.below(sizeof(roles) / sizeof(roles[0]))]);
        } else if (k < 775) {
            line(tag(T::Width) + fmt("%g", r.one_in(4) ? 0. : r.between(0.3, 0.6)));
        } else if (k < 785) {
            line(tag(T::Height) + fmt("%g", r.one_in(4) ? 0. : r.between(0.08, 0.3)));
        } else if (k < 800) {
            line(tag(T::Wipe_Start));
            line("G1" + xy(x + 1, y + 0.5) + " E-.5 F3000");
            line(tag(T::Wipe_End));
            line("G1 E.5");
        } else if (k < 812) {
            line("G1 E-.8 F2400");
            line("G1" + xy(r.between(0, 260), r.between(0, 260)) + " F18000");
            line("G1 E.8 F2400");
        } else if (k < 820) {
            line(r.one_in(2) ? "G10" : "G11");
        } else if (k < 826) {
            line(r.one_in(2) ? "G22" : "G23");
        } else if (k < 832) {
            rel_e = ! rel_e;
            line(rel_e ? "M83" : "M82");
            line("G92 E0");
            e = 0;
        } else if (k < 836) {
            rel_xyz = ! rel_xyz;
            line(rel_xyz ? "G91" : "G90");
        } else if (k < 840) {
            line("G20");
            line("G1 X1.5 Y1.25 F100");
            line("G92 Z0.25");
            line("G21");
            line(fmt("G92 X%.3f Y%.3f", x, y));
            line(fmt("G92 Z%.3f", z));
        } else if (k < 848) {
            const char *g92[] = { "G92 E0", "G92", "G92 A0", "G92 X0 Y0 Z0.2", "G92 E1.5 X3" };
            line(g92[r.below(5)]);
            line(fmt("G92 X%.3f Y%.3f Z%.3f E%.3f", x, y, z, e));
        } else if (k < 852) {
            const char *g28[] = { "G28", "G28 X", "G28 Y Z", "G28 W" };
            line(g28[r.below(4)]);
        } else if (k < 866) {
            const char *flush[] = { " FLUSH_START", " FLUSH_END" };
            line(std::string(";") + flush[0]);
            line(fmt("G1 E%.3f F300", r.between(1, 60)));
            line(std::string(";") + flush[r.below(4) ? 1 : 0]);
        } else if (k < 872) {
            line(r.one_in(3) ? "; EXTERNAL_PURGE none" : fmt("; EXTERNAL_PURGE tool 1, %.2f mm", r.between(1, 50)));
        } else if (k < 884) {
            line(tag(T::Wipe_Tower_Start));
            line(tag(T::Role) + "Prime tower");
            line("G1" + xy(x + 20, y) + ext(0.9) + " F3600");
            line(tag(T::Wipe_Tower_End));
        } else if (k < 900) {
            const char *acc[] = { "M204 S%d", "M204 P%d R2000 T3000", "M204 S%d T900", "SET_VELOCITY_LIMIT ACCEL=%d", "M204 P%d",
                "SET_VELOCITY_LIMIT VELOCITY=%d SQUARE_CORNER_VELOCITY=7.5", "set_velocity_limit accel=%d ACCEL = %d" };
            int a = 500 + 100 * r.below(150);
            line(fmt(acc[r.below(7)], a, a));
        } else if (k < 908) {
            const char *lim[] = { "M201 X%d Y2000 Z200 E4000", "M203 X%d Y200 Z12 E60", "M203 X%d", "M566 X%d Y300 Z30 E120",
                "M205 X%d Y8 Z0.4 E2.5", "M205 S%d T10", "M205 J%d" };
            line(fmt(lim[r.below(7)], 5 + r.below(800)));
        } else if (k < 914) {
            const char *flow[] = { "M221 S95", "M221 S100", "M221 S120 T0" };
            line(flow[r.below(3)]);
        } else if (k < 926) {
            const char *fan[] = { "M106 S128", "M106 P1 S255", "M106 P2 S100", "M106", "M107", "M106 S12.5" };
            line(fan[r.below(6)]);
        } else if (k < 938) {
            const char *temp[] = { "M104 S%d", "M104 S%d T1", "M109 S%d", "M109 R%d T1", "M109 R%d", "M140 S%d", "M190 S%d", "M141 S%d",
                "M191 S%d", "M104 T0 S%d ; cooldown", "M104 S%d T1 ; cooldown" };
            line(fmt(temp[r.below(11)], 30 + r.below(90)));
        } else if (k < 944) {
            const char *stop[] = { "M1", "M400", "M400 S4", "M400 P2500", "G4 S10", "G4 P500", "M702 C", "M702", "M132 X Y Z E" };
            line(stop[r.below(9)]);
        } else if (k < 950) {
            const char *store[] = { "M401", "M402", "M402 X", "M402 X Y Z", "M402 E F3000" };
            line(store[r.below(5)]);
        } else if (k < 972) {
            int t = r.one_in(12) ? c.tools + r.below(3) : r.below(c.tools);
            if (c.tools == 1 && ! r.one_in(4))
                continue;
            const char *tool[] = { "T%d", "T%d", "T%d ; change", " T%d", "M108 T%d", "M135 T%d", "; MANUAL_TOOL_CHANGE T%d", "T%d", "T%dA" };
            if (r.one_in(2))
                line(fmt("M104 S140 T%d ; cooldown", r.below(c.tools)));
            line("M400");
            line(fmt(tool[r.below(9)], t));
            if (r.one_in(8))
                line(r.one_in(2) ? "T255" : "T1000");
        } else if (k < 978) {
            line(tag(T::Pause_Print));
            line("M601");
        } else if (k < 984) {
            const char *color[] = { "", ",T0", ",T0,#FF8000", ",T1,#00ff00", ",T0,red", ",T1,,#123456", ",Tx,#123456", ",T300,#123456", ",T7,#123456" };
            line(tag(T::Color_Change) + color[r.below(9)]);
            line("M600");
        } else if (k < 988) {
            line(tag(T::Custom_Code));
            line("M117 hello");
        } else {
            const char *rest[] = { "", ";", "; a comment", "G1", "G1 F3000", "g1 X3 Y3", "G1 X1.2.3 Y5", "G1 Z", "EXCLUDE_OBJECT_START NAME=a",
                "G1 X5 Y5 E.00001", "; filament used is a comment", "; total layers count = 5", "G2 X5 Y5", "G17\r" };
            line(rest[r.below(14)]);
        }
    }
    line(tag(T::Role) + "Custom");
    line("PRINT_END");
    line("M107");
    line("G1 X0 Y200 F12000");
    line(tag(T::Last_Line_M73_Placeholder));
    for (const char *s : { "; filament used [mm] = 0", "; filament used [cm3] = 0", "; filament used [g] = 0", "; filament cost = 0",
             "; total filament used [g] = 0", "; total filament cost = 0" })
        line(s);
    if (! c.bbl)
        line(tag(T::Estimated_Printing_Time_Placeholder));
    return g;
}

struct StartedPrint : Print
{
    StartedPrint() { this->set_started(psGCodeExport); }
};

static void write_lines(const char *name, const std::string &text)
{
    size_t count = 0;
    for (char c : text)
        count += c == '\n';
    if (! text.empty() && text.back() != '\n') {
        fprintf(stderr, "a last line without its end\n");
        exit(1);
    }
    printf("%s %zu\n", name, count);
    fwrite(text.data(), 1, text.size(), stdout);
}

// The move of an internal bridge counts as that of a bridge: the role of the Rust move does not tell them apart.
static std::string write_move(const GCodeProcessorResult::MoveVertex &m)
{
    const ExtrusionRole role = m.extrusion_role == erInternalBridgeInfill ? erBridgeInfill : m.extrusion_role;
    std::string s = fmt("%u %d %s %d %d %d", m.gcode_id, int(m.type), ExtrusionEntity::role_to_string(role).c_str(),
        int(m.extruder_id), int(m.cp_color_id), int(m.move_path_type));
    for (float v : { m.position.x(), m.position.y(), m.position.z(), m.delta_extruder, m.feedrate, m.width, m.height, m.mm3_per_mm,
             m.fan_speed, m.temperature, m.time, m.layer_duration, m.arc_center_position.x(), m.arc_center_position.y(),
             m.arc_center_position.z() })
        s += " " + bits(v);
    if (m.is_arc_move())
        for (const Vec3f &p : m.interpolation_points)
            s += " " + bits(p.x()) + bits(p.y()) + bits(p.z());
    return s;
}

static void write_result(const GCodeProcessorResult &res)
{
    const PrintEstimatedStatistics &st = res.print_statistics;
    for (const PrintEstimatedStatistics::Mode &m : st.modes) {
        printf("s time %s %s\n", bits(m.time).c_str(), bits(m.prepare_time).c_str());
        for (const auto &[type, times] : m.custom_gcode_times)
            printf("s custom %d %s %s\n", int(type), bits(times.first).c_str(), bits(times.second).c_str());
        for (const auto &[type, time] : m.moves_times)
            printf("s move %d %s\n", int(type), bits(time).c_str());
        for (const auto &[role, time] : m.roles_times)
            printf("s role %s %s\n", ExtrusionEntity::role_to_string(role).c_str(), bits(time).c_str());
        for (float time : m.layers_times)
            printf("s layer %s\n", bits(time).c_str());
    }
    for (double v : st.volumes_per_color_change)
        printf("s color %s\n", bits(v).c_str());
    auto volumes = [](const char *name, const std::map<size_t, double> &map) {
        for (const auto &[id, v] : map)
            printf("s %s %zu %s\n", name, id, bits(v).c_str());
    };
    volumes("model", st.model_volumes_per_extruder);
    volumes("tower", st.wipe_tower_volumes_per_extruder);
    volumes("support", st.support_volumes_per_extruder);
    volumes("flush", st.flush_per_filament);
    volumes("total", st.total_volumes_per_extruder);
    for (const auto &[role, f] : st.used_filaments_per_role)
        printf("s used %s %s %s\n", ExtrusionEntity::role_to_string(role).c_str(), bits(f.first).c_str(), bits(f.second).c_str());
    printf("s changes %u\n", st.total_filamentchanges);
    for (const CustomGCode::Item &i : res.custom_gcode_per_print_z)
        printf("s item %s %d %d %s|%s\n", bits(i.print_z).c_str(), int(i.type), i.extruder, i.color.c_str(), i.extra.c_str());
    for (const auto &l : res.spiral_vase_layers)
        printf("s spiral %s %zu %zu\n", bits(l.first).c_str(), l.second.first, l.second.second);
    for (const GCodeProcessorResult::SliceWarning &w : res.warnings) {
        printf("s slice_warning %d %s %s", w.level, w.msg.c_str(), w.error_code.c_str());
        for (const std::string &p : w.params)
            printf(" %s", p.c_str());
        printf("\n");
    }
    uint64_t sum = 0;
    for (size_t p : res.lines_ends)
        sum = sum * 1099511628211ull + p;
    printf("s lines_ends %zu %016llx\n", res.lines_ends.size(), (unsigned long long) sum);
    printf("s colors");
    for (const std::string &c : res.extruder_colors)
        printf(" %s", c.c_str());
    printf("\ns result %zu %d %d %d %d %s\n", res.extruders_count, int(res.backtrace_enabled), res.nozzle_hrc, int(res.nozzle_type),
        int(res.bed_type), bits(res.printable_height).c_str());
    printf("s area");
    for (const Pointfs &area : { res.printable_area, res.bed_exclude_area })
        for (const Vec2d &p : area)
            printf(" %gx%g", p.x(), p.y());
    printf("\ns ids %s|%s|%s\n", res.settings_ids.print.c_str(), boost::algorithm::join(res.settings_ids.filament, ";").c_str(),
        res.settings_ids.printer.c_str());

    const bool every = getenv("GEN_MOVES") != nullptr;
    for (size_t i = 0; i < res.moves.size(); i += 64) {
        size_t   end = std::min(res.moves.size(), i + 64);
        uint64_t h   = 14695981039346656037ull;
        for (size_t j = i; j < end; ++ j) {
            std::string s = write_move(res.moves[j]);
            if (every)
                printf("M %zu %s\n", j, s.c_str());
            for (unsigned char c : s + "\n")
                h = (h ^ c) * 1099511628211ull;
        }
        printf("m %zu %016llx\n", end - i, (unsigned long long) h);
    }
}

static std::string read_file(const std::string &path)
{
    std::ifstream     f(path, std::ios::binary);
    std::stringstream s;
    s << f.rdbuf();
    return s.str();
}

static void run(const Case &c, uint64_t seed, const std::string &dir)
{
    printf("case %s %s\n", c.name.c_str(), c.file ? "file" : "stream");
    DynamicPrintConfig dynamic = DynamicPrintConfig::full_print_config();
    for (const auto &[key, value] : c.settings) {
        printf("cfg %s %s\n", key.c_str(), value.c_str());
        // handle_legacy() drops the silent mode, whatever the profile says
        if (key == "silent_mode")
            dynamic.option<ConfigOptionBool>(key)->value = value == "1";
        else
            dynamic.set_deserialize_strict(key, value);
    }
    if (c.bbl)
        printf("bbl\n");
    GCodeProcessor::s_IsBBLPrinter = c.bbl;
    std::string gcode = make_gcode(c, seed);
    write_lines("in", gcode);

    const std::string path = dir + "/" + c.name + ".gcode";
    auto              processor = std::make_unique<GCodeProcessor>();
    StartedPrint      print;
    if (c.file) {
        std::ofstream f(path, std::ios::binary);
        f << "; HEADER_BLOCK_START\n; generated by Snapmaker Orca 2.4.1\n; HEADER_BLOCK_END\n" << gcode << "; CONFIG_BLOCK_START\n";
        // the settings of the case, and enough numbers for a file with fewer than 80 settings to be refused
        for (const std::string &key : dynamic.keys())
            if (const ConfigOptionType type = dynamic.option(key)->type(); type == coFloat || type == coInt || type == coBool)
                f << "; " << key << " = " << dynamic.opt_serialize(key) << "\n";
        for (const auto &[key, value] : c.settings)
            f << "; " << key << " = " << value << "\n";
        f << "; CONFIG_BLOCK_END\n";
        f.close();
        processor->process_file(path);
    } else {
        std::ofstream(path, std::ios::binary) << gcode;
        // GCode::do_export, _do_export and init_gcode_processor (GCode.cpp:2203, 2322-2329)
        PrintConfig config;
        config.apply(dynamic, true);
        processor->initialize(path);
        processor->set_print(&print);
        processor->reset();
        processor->apply_config(config);
        processor->enable_stealth_time_estimator(
            (config.gcode_flavor == gcfMarlinLegacy || config.gcode_flavor == gcfMarlinFirmware) && config.silent_mode);
        processor->result().filename = path;
        // in the pieces a print is written in
        for (size_t pos = 0; pos < gcode.size();) {
            size_t end = gcode.find('\n', std::min(gcode.size(), pos + 3000));
            end        = end == std::string::npos ? gcode.size() : end + 1;
            processor->process_buffer(gcode.substr(pos, end - pos));
            pos = end;
        }
        processor->finalize(true);
        write_lines("out", read_file(path));
        for (const auto &w : print.step_state_with_warnings(psGCodeExport).warnings) {
            std::string message = w.message;
            boost::algorithm::replace_all(message, "\n", "\\n");
            printf("warning %s\n", message.c_str());
        }
    }
    write_result(processor->get_result());
    printf("end\n");
}

int main(int argc, char **argv)
{
    // The library writes its log to the standard output, so the vectors go to a file.
    boost::log::core::get()->set_logging_enabled(false);
    if (argc < 3 || freopen(argv[2], "w", stdout) == nullptr)
        return 1;
    const std::string four = "1.75,1.75,2.85,1.75";
    const Settings    limits = { { "machine_max_acceleration_x", "12000,900" }, { "machine_max_acceleration_y", "11000,950" },
           { "machine_max_acceleration_z", "500,200" }, { "machine_max_acceleration_e", "5000,2000" },
           { "machine_max_acceleration_extruding", "8000,1250" }, { "machine_max_acceleration_retracting", "5000,1250" },
           { "machine_max_acceleration_travel", "9000,1000" }, { "machine_max_speed_x", "500,200" }, { "machine_max_speed_y", "480,200" },
           { "machine_max_speed_z", "20,12" }, { "machine_max_speed_e", "30,25" }, { "machine_max_jerk_x", "9,8" },
           { "machine_max_jerk_y", "9,8" }, { "machine_max_jerk_z", "0.4,0.2" }, { "machine_max_jerk_e", "2.5,1.5" },
           { "machine_min_extruding_rate", "0,3" }, { "machine_min_travel_rate", "1,2" } };
    const Settings filaments = { { "filament_diameter", four }, { "filament_density", "1.24,1.27,1.04,1.31" },
        { "filament_cost", "20,25.5,40,18" }, { "nozzle_temperature", "220,0,240,255" }, { "nozzle_temperature_initial_layer", "225,235,245,260" },
        { "extruder_offset", "0x0,1.5x-2,0x3,4x0" }, { "temperature_vitrification", "60,70,100,55" }, { "required_nozzle_HRC", "3,40,3,3" },
        { "nozzle_type", "stainless_steel" }, { "retraction_length", "0.8,1,2,0.5" }, { "retraction_speed", "30,40,25,35" },
        { "deretraction_speed", "30,0,25,20" }, { "retract_restart_extra", "0,0.1,0,0" } };
    auto with = [](std::initializer_list<Settings> parts) {
        Settings all;
        for (const Settings &part : parts)
            all.insert(all.end(), part.begin(), part.end());
        return all;
    };

    std::vector<Case> cases;
    auto add = [&cases](const char *name, int tools, const Settings &settings, bool bbl = false, bool file = false) {
        Case c;
        c.name = name; c.tools = tools; c.settings = settings; c.bbl = bbl; c.file = file;
        cases.emplace_back(c);
    };
    add("klipper", 1, with({ limits, { { "gcode_flavor", "klipper" } } }));
    add("klipper_tools", 4, with({ limits, filaments, { { "gcode_flavor", "klipper" }, { "preheat_time", "30" }, { "preheat_steps", "1" },
        { "delta_temperature", "-5" }, { "machine_load_filament_time", "12" }, { "machine_unload_filament_time", "7.5" },
        { "machine_tool_change_time", "5" }, { "single_extruder_multi_material", "0" } } }));
    add("klipper_tools_steps", 4, with({ limits, filaments, { { "gcode_flavor", "klipper" }, { "preheat_time", "150" }, { "preheat_steps", "7" },
        { "single_extruder_multi_material", "0" }, { "z_offset", "-0.03" } } }));
    add("marlin_silent", 1, with({ limits, { { "gcode_flavor", "marlin" }, { "silent_mode", "1" } } }));
    add("marlin2_silent_xl", 4, with({ limits, filaments, { { "gcode_flavor", "marlin2" }, { "silent_mode", "1" }, { "preheat_time", "40" },
        { "preheat_steps", "10" }, { "printer_notes", "PRINTER_VENDOR_PRUSA3D PRINTER_MODEL_XL" } } }));
    add("marlin2_bbl", 4, with({ limits, filaments, { { "gcode_flavor", "marlin" }, { "single_extruder_multi_material", "1" },
        { "machine_load_filament_time", "29" }, { "machine_unload_filament_time", "28" } } }), true);
    add("marlin2_spiral", 1, with({ limits, { { "gcode_flavor", "marlin2" }, { "spiral_mode", "1" }, { "initial_layer_print_height", "0.3" } } }));
    add("marlin2_no_m73", 2, with({ limits, filaments, { { "gcode_flavor", "marlin2" }, { "disable_m73", "1" }, { "silent_mode", "1" } } }));
    add("reprapfirmware", 2, with({ limits, filaments, { { "gcode_flavor", "reprapfirmware" }, { "preheat_time", "20" },
        { "single_extruder_multi_material", "0" }, { "nozzle_hrc", "10" } } }));
    add("scarf", 1, with({ limits, { { "gcode_flavor", "klipper" }, { "has_scarf_joint_seam", "1" }, { "z_offset", "0.05" } } }));
    add("manual_change", 3, with({ limits, filaments, { { "gcode_flavor", "marlin2" }, { "manual_filament_change", "1" },
        { "single_extruder_multi_material", "1" } } }));
    for (const char *flavor : { "reprap", "repetier", "teacup", "makerware", "sailfish", "mach3", "machinekit", "smoothie", "no-extrusion" })
        add(flavor, 2, with({ limits, filaments, { { "gcode_flavor", flavor } } }));
    add("file_klipper", 4, with({ limits, filaments, { { "gcode_flavor", "klipper" }, { "filament_colour", "#FF0000;;#00FF00" },
        { "printable_area", "0x0,0x270,270x270,270x0" }, { "bed_exclude_area", "0x0,10x0,10x10" }, { "printable_height", "275" },
        { "curr_bed_type", "Textured PEI Plate" }, { "print_settings_id", "a process" }, { "printer_settings_id", "a printer" },
        { "filament_settings_id", "one;two;three;four" }, { "single_extruder_multi_material", "1" } } }), false, true);
    add("file_marlin_silent", 2, with({ limits, filaments, { { "gcode_flavor", "marlin" }, { "silent_mode", "1" }, { "nozzle_volume", "107" },
        { "single_extruder_multi_material", "0" }, { "spiral_mode", "1" } } }), false, true);
    add("file_reprapfirmware", 2, with({ limits, filaments, { { "gcode_flavor", "reprapfirmware" }, { "z_offset", "0.1" } } }), false, true);

    for (size_t i = 0; i < cases.size(); ++ i) {
        fprintf(stderr, "%s\n", cases[i].name.c_str());
        run(cases[i], i + 1, argv[1]);
    }
    return 0;
}
