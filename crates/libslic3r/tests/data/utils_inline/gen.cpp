// R1051, R1052: Utils.hpp's inline helpers against the pin: round_divide, round_up_divide (150-159),
// next_highest_power_of_2 (300-351: uint16_t, uint32_t, uint64_t, size_t), prev_idx_modulo, next_idx_modulo
// (364-390, by count and by container), get_bbl_time_dhms (546), get_timezone_utc_hm (599), get_time_dhm (617), get_time_hms (638),
// get_bbl_monitor_time_dhm (651), format_time_hm (675), get_bbl_remain_time_dhms (748), filter_characters (772)
// and convert_to_full_version (114). One line per call; strings as hex ("-" when empty), floats as %a.
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with
// this file in place of main.cpp.o, against the pinned libslic3r; run as `gen | gzip -9 -n > vectors.txt.gz`.
#include <cstdio>
#include <cstdint>
#include <ctime>
#include <string>
#include <vector>

#include "libslic3r/Utils.hpp"

using namespace Slic3r;

static std::string hex(const std::string &s)
{
    if (s.empty()) return "-";
    static const char *digits = "0123456789abcdef";
    std::string out;
    for (unsigned char c : s) { out += digits[c >> 4]; out += digits[c & 15]; }
    return out;
}

static unsigned long long seed = 0x1051c0ffeeULL;
static unsigned long long next()
{
    seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
    return seed >> 11;
}

int main()
{
    // round_divide / round_up_divide<long long>
    for (int i = 0; i < 400; ++i) {
        long long a = (long long)(next() % 2000001) - 1000000;
        long long b = (long long)(next() % 4001) - 2000;
        if (i < 40) { a = i - 20; b = (i % 7) - 3; }
        if (b == 0) b = 5;
        std::printf("RD %lld %lld %lld\n", a, b, round_divide<long long>(a, b));
        std::printf("RU %lld %lld %lld\n", a, b, round_up_divide<long long>(a, b));
    }
    // next_highest_power_of_2
    std::vector<unsigned long long> values = {0, 1, 2, 3, 4, 5, 7, 8, 9, 15, 16, 17, 255, 256, 257, 1023, 1024, 1025,
        32767, 32768, 32769, 65535, 65536, 65537, 0x7fffffffULL, 0x80000000ULL, 0x80000001ULL, 0xffffffffULL,
        0x100000000ULL, 0x100000001ULL, 0x7fffffffffffffffULL, 0x8000000000000000ULL, 0x8000000000000001ULL,
        0xffffffffffffffffULL};
    for (int i = 0; i < 300; ++i) values.push_back(next() >> (next() % 53));
    for (unsigned long long v : values) {
        std::printf("P16 %u %u\n", unsigned(uint16_t(v)), unsigned(next_highest_power_of_2(uint16_t(v))));
        std::printf("P32 %u %u\n", uint32_t(v), next_highest_power_of_2(uint32_t(v)));
        std::printf("P64 %llu %llu\n", (unsigned long long)uint64_t(v), (unsigned long long)next_highest_power_of_2(uint64_t(v)));
        std::printf("PS %zu %zu\n", size_t(v), size_t(next_highest_power_of_2(size_t(v))));
    }
    // prev_idx_modulo / next_idx_modulo<size_t>
    for (size_t count = 1; count <= 12; ++count)
        for (size_t idx = 0; idx < count; ++idx) {
            std::printf("PI %zu %zu %zu\n", idx, count, prev_idx_modulo<size_t>(idx, count));
            std::printf("NI %zu %zu %zu\n", idx, count, next_idx_modulo<size_t>(idx, count));
        }
    // prev_idx_modulo / next_idx_modulo with the container (380-390)
    for (size_t count = 1; count <= 12; ++count) {
        const std::vector<int> container(count, 0);
        for (size_t idx = 0; idx < count; ++idx) {
            std::printf("PIC %zu %zu %zu\n", idx, count, size_t(prev_idx_modulo(idx, container)));
            std::printf("NIC %zu %zu %zu\n", idx, count, size_t(next_idx_modulo(idx, container)));
        }
    }
    // the time texts
    std::vector<float> secs = {0.f, 0.4f, 0.5f, 0.6f, 1.f, 29.5f, 30.f, 59.f, 59.4f, 59.5f, 59.99f, 60.f, 61.f, 89.5f,
        119.f, 3599.f, 3599.5f, 3600.f, 3601.f, 3660.f, 7199.9f, 86399.f, 86399.5f, 86400.f, 86401.f, 90000.f, 172800.f,
        123456.7f, 1e6f, 8640000.f, 16777216.f, 33554432.f, 1e9f, 0.001f, 1e-9f, 59.9999f, 3599.9999f, 86399.99f};
    for (int i = 0; i < 700; ++i) {
        const double scale[] = {60., 3600., 86400., 864000., 1e7};
        secs.push_back(float(double(next() % 1000000) / 1000000. * scale[i % 5]));
    }
    for (float t : secs) {
        std::printf("T bbl %a %s\n", t, hex(get_bbl_time_dhms(t)).c_str());
        std::printf("T dhm %a %s\n", t, hex(get_time_dhm(t)).c_str());
        std::printf("T hms %a %s\n", t, hex(get_time_hms(t)).c_str());
        std::printf("T monitor %a %s\n", t, hex(get_bbl_monitor_time_dhm(t)).c_str());
        std::printf("T remain %a %s\n", t, hex(get_bbl_remain_time_dhms(t)).c_str());
    }
    // get_timezone_utc_hm(long)
    std::vector<long> offsets = {0, 1, 59, 60, 61, 1800, 3599, 3600, 3601, 5400, 19800, 20700, 28800, 34200, 43200, 45900,
        50400, 86399, 86400, -1, -59, -60, -61, -1800, -3599, -3600, -3601, -12600, -16200, -34200, -43200, -86400};
    for (int i = 0; i < 200; ++i) offsets.push_back(long(next() % 172801) - 86400);
    for (long s : offsets) std::printf("TZ %ld %s\n", s, hex(get_timezone_utc_hm(s)).c_str());
    // format_time_hm
    for (int hour = 0; hour < 24; ++hour)
        for (int minute : {0, 1, 9, 10, 30, 59})
            for (int twelve = 0; twelve < 2; ++twelve) {
                std::tm tm{};
                tm.tm_hour = hour;
                tm.tm_min = minute;
                std::printf("FT %d %d %d %s\n", hour, minute, twelve, hex(format_time_hm(&tm, twelve != 0)).c_str());
            }
    // filter_characters
    const std::vector<std::string> texts = {"", "a", "abc", "a b c", "hello, world", "<>:/\\|?*\"", "path/to/file.gcode",
        "aaaa", "abcabcabc", "  lead and trail  ", "tab\there", "x", "0123456789", "A-B_C.D", "\xc3\xa9t\xc3\xa9"};
    // The filter is ASCII: the pin removes bytes, and a filter holding one byte of a UTF-8 character would leave text
    // that is not UTF-8.
    const std::vector<std::string> filters = {"", "a", "abc", " ", "<>:/\\|?*\"", "xyz", "\t", ".", "aa", "0-9", "t"};
    for (const std::string &text : texts)
        for (const std::string &filter : filters)
            std::printf("FC %s %s %s\n", hex(text).c_str(), hex(filter).c_str(), hex(filter_characters(text, filter)).c_str());
    // filter_characters on bytes (R1052): texts and filters that are not ASCII. The pin removes every byte of the
    // text that occurs among the filter's bytes, so the result need not be UTF-8.
    const std::vector<std::string> byte_texts = {"\xc3\xa9t\xc3\xa9", "\xc3\xa8\xc3\xa9\xc3\xaa", "na\xc3\xafve caf\xc3\xa9",
        "\xe4\xb8\xad\xe6\x96\x87.gcode", "\xf0\x9f\x98\x80 ok", "\xff\xfe\x80 raw", "a\xc3\xa9" "b\xc3\xa8" "c", "\xc3\xc3\xa9\xa9",
        std::string("nul\0inside", 10), "plain"};
    const std::vector<std::string> byte_filters = {"\xc3\xa9", "\xc3", "\xa9", "\xc3\xa8", "\xe4\xb8\xad", "\xf0\x9f\x98\x80",
        "\xff", "\x80\xfe", "e\xc3\xa9", std::string("\0", 1), "\xe6\x96\x87."};
    for (const std::string &text : byte_texts)
        for (const std::string &filter : byte_filters)
            std::printf("FC %s %s %s\n", hex(text).c_str(), hex(filter).c_str(), hex(filter_characters(text, filter)).c_str());
    for (int i = 0; i < 400; ++i) {
        std::string text, filter;
        const int text_size = int(next() % 24), filter_size = int(next() % 6);
        // bytes from a small alphabet with high bytes, so that the filter hits
        static const unsigned char alphabet[] = {'a', 'b', 'c', ' ', '/', 0xc3, 0xa9, 0xa8, 0xe4, 0xb8, 0xad, 0x80, 0xff, 0x00, '.', 'z'};
        for (int k = 0; k < text_size; ++k) text += char(alphabet[next() % sizeof(alphabet)]);
        for (int k = 0; k < filter_size; ++k) filter += char(alphabet[next() % sizeof(alphabet)]);
        std::printf("FC %s %s %s\n", hex(text).c_str(), hex(filter).c_str(), hex(filter_characters(text, filter)).c_str());
    }
    // convert_to_full_version
    for (const char *version : {"0.1.3.4", "1.2.3.4", "01.02.03.04", "10.20.30.40", "1.2.3", "1.2.3.4.5", "", ".", "...",
                                "1..3.4", "a.b.c.d", "100.2.3.4", "1.2.3.4 ", " 1.2.3.4", "2.02.00.75", "1.10.0.1", "....",
                                "1,2,3,4", "v1.2.3.4", "1.2.3.beta"})
        std::printf("FV %s %s\n", hex(version).c_str(), hex(convert_to_full_version(version)).c_str());
    return 0;
}
