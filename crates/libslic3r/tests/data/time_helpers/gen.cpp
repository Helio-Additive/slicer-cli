// R1044: Time.cpp's helpers through the pin's public functions: `time2str(t, utc, fmt)` (_gmtime_r, put_time) for
// gcode, iso8601Z and datetime, and `str2time(s, utc, fmt)` (get_time / strptime, _timegm) for well-formed and
// malformed strings. Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its
// link line with this file in place of main.cpp.o, against the pinned libslic3r; `gen > vectors.txt`.
#include <cstdio>
#include <string>
#include "libslic3r/Time.hpp"
using namespace Slic3r::Utils;
int main() {
    const long long times[] = {0, 1, 59, 86399, 86400, 951782400, 951868800, 1700000000, 1709251199, 1735689599,
                               2147483647, 4102444800LL, 253402300799LL};
    for (long long t : times) {
        time_t tt = (time_t) t;
        printf("t %lld|%s|%s|%s\n", t, time2str(tt, TimeZone::utc, TimeFormat::gcode).c_str(),
               time2str(tt, TimeZone::utc, TimeFormat::iso8601Z).c_str(), time2str(tt, TimeZone::utc, TimeFormat::datetime).c_str());
    }
    const char *gcode[] = {"2024-02-29 at 12:34:56 UTC", "1970-01-01 at 00:00:00 UTC", "2000-03-01 at 23:59:59 UTC",
                           "2024-13-01 at 00:00:00 UTC", "2024-02-30 at 25:61:61 UTC", "1969-12-31 at 23:59:59 UTC",
                           "2024-02-29 12:34:56", "garbage", ""};
    for (const char *g : gcode)
        printf("g %s|%lld\n", g, (long long) str2time(g, TimeZone::utc, TimeFormat::gcode));
    const char *iso[] = {"20240229T123456Z", "19700101T000000Z", "20241301T000000Z", "2024022T123456Z", "20240229 123456Z"};
    for (const char *i : iso)
        printf("i %s|%lld\n", i, (long long) str2time(i, TimeZone::utc, TimeFormat::iso8601Z));
    return 0;
}
