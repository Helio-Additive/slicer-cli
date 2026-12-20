// cli_orient_report.cpp — see cli_orient_report.hpp.
#include "cli_orient_report.hpp"

#include <cstring>
#include <locale>
#include <sstream>
#include <vector>

#include <boost/log/core.hpp>
#include <boost/log/trivial.hpp>
#include <boost/log/expressions.hpp>
#include <boost/log/sinks/sync_frontend.hpp>
#include <boost/log/sinks/basic_sink_backend.hpp>
#include <boost/log/attributes/value_extraction.hpp>
#include <boost/shared_ptr.hpp>
#include <boost/make_shared.hpp>

namespace slicer_cli {

namespace {

using json = nlohmann::json;

/// Keeps the message of every log record it is given.
class OrientLogBackend final
    : public boost::log::sinks::basic_sink_backend<
          boost::log::sinks::combine_requirements<
              boost::log::sinks::synchronized_feeding>::type> {
public:
    /// Called from inside the engine's log statement: nothing may leave it.
    void consume(const boost::log::record_view& rec) {
        try {
            auto message = rec[boost::log::expressions::smessage];
            if (message)
                lines.push_back(message.get());
        } catch (...) {
        }
    }

    std::vector<std::string> lines;
};

using OrientLogSink = boost::log::sinks::synchronous_sink<OrientLogBackend>;

/// Has the sink on the log core while it lives, so the sink is taken off
/// again when the orient ends by an exception too.
struct OrientLogScope {
    explicit OrientLogScope(const boost::shared_ptr<OrientLogSink>& s) : sink(s) {
        boost::log::core::get()->add_sink(sink);
    }
    ~OrientLogScope() {
        try {
            boost::log::core::get()->remove_sink(sink);
        } catch (...) {
        }
    }
    OrientLogScope(const OrientLogScope&)            = delete;
    OrientLogScope& operator=(const OrientLogScope&) = delete;

    boost::shared_ptr<OrientLogSink> sink;
};

/// Reads `count` numbers, separated by blanks, that are all of `text`. The
/// engine writes them in the classic locale, and so they are read.
bool read_numbers(const std::string& text, size_t count, std::vector<double>& numbers) {
    std::istringstream in(text);
    in.imbue(std::locale::classic());
    numbers.clear();
    for (double value = 0.; numbers.size() < count && in >> value;)
        numbers.push_back(value == 0. ? 0. : value);   // the engine's -0.0000 is 0
    if (numbers.size() != count)
        return false;
    std::string rest;
    return !(in >> rest);
}

/// One line of Auto Orient, "<key><x y z>, cost:<seven numbers>" (the pick's
/// says "costs:"), as the row the event carries. BambuStudio's log statement
/// puts "[Orient.cpp:150 process] " before it. False for any other line, and
/// for a line with a number that does not read (nan, inf): that row is left
/// out and the run goes on.
bool read_line(const std::string& message, const char* key, json& row) {
    const size_t at = message.find(key);
    if (at == std::string::npos || (at != 0 && message[at - 1] != ' '))
        return false;
    const size_t direction = at + std::strlen(key);
    const size_t cost      = message.find(", cost", direction);
    const size_t colon     = cost == std::string::npos ? cost : message.find(':', cost);
    if (colon == std::string::npos)
        return false;
    std::string costs = message.substr(colon + 1);
    for (char& c : costs)
        if (c == ',')
            c = ' ';
    std::vector<double> up, values;
    if (!read_numbers(message.substr(direction, cost - direction), 3, up) || !read_numbers(costs, 7, values))
        return false;
    // The members of CostItems, in the order field_values writes them.
    row = json{{"orientation", up},
               {"overhang", values[0]},
               {"bottom", values[1]},
               {"bottom_hull", values[2]},
               {"contour", values[3]},
               {"area_laf", values[4]},
               {"area_projected", values[5]},
               {"unprintability", values[6]}};
    return true;
}

} // namespace

nlohmann::json orientations_weighed(const std::string& object, const std::function<void()>& orient) {
    // The engine's own lines, taken where the console sink takes them. The log
    // core's filter (set_logging_level) comes before every sink, this one too.
    auto backend = boost::make_shared<OrientLogBackend>();
    {
        auto sink = boost::make_shared<OrientLogSink>(backend);
        sink->set_filter(boost::log::trivial::severity == boost::log::trivial::info);
        OrientLogScope scope(sink);
        orient();
    }
    try {
        json candidates = json::array();
        json best;
        for (const std::string& line : backend->lines) {
            json row;
            if (read_line(line, "orientation:", row))
                candidates.push_back(std::move(row));
            else if (read_line(line, "best:", row))
                best = std::move(row);
        }
        if (candidates.empty() || best.is_null())
            return nullptr;
        return json{{"event", "orientation"},
                    {"tag", "OrientationsWeighed"},
                    {"object", object},
                    {"candidates", candidates},
                    {"best", best},
                    {"message", "--orient: the engine weighed " + std::to_string(candidates.size()) +
                                    " orientations of '" + object + "'"}};
    } catch (...) {
        return nullptr;   // a report is never the reason a run fails
    }
}

} // namespace slicer_cli
