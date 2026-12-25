// cli_failure_reason.cpp — see cli_failure_reason.hpp.
#include "cli_failure_reason.hpp"

#include <boost/algorithm/string/predicate.hpp>
#include <boost/algorithm/string/trim.hpp>

namespace slicer_cli {

void add_failure_reason(std::string& reasons, const std::string& sentence) {
    if (!sentence.empty())
        reasons += (reasons.empty() ? "" : " ") + sentence;
}

std::string engine_reason_remedy(const std::string& text) {
    using boost::algorithm::icontains;
    // An object whose first layer prints nothing, or that floats: GCode.cpp
    // 1679 and 1741 at 56a57d0 ("empty initial layer ... enable supports"),
    // OrcaSlicer GCode.cpp 2413 at f92a7c0 ("empty first layer"), the
    // levitating-object check of the Snapmaker fork.
    if (icontains(text, "empty initial layer") || icontains(text, "empty first layer") ||
        icontains(text, "without supports") || icontains(text, "floating regions") ||
        icontains(text, "enable support generation"))
        return "Turn supports on (enable_support = 1, --enable-support=1), or cut the object's bottom flat.";
    // Layers with nothing to print between two heights (GCode.cpp 1747 at
    // 56a57d0, Snapmaker Orca GCode.cpp 1937 at bac6fd5): a part too thin for
    // the line width there, or one that starts in the air (a tip at 0).
    if (icontains(text, "empty layer between"))
        return "Turn supports on (enable_support = 1, --enable-support=1) for a part that starts in the air, "
               "or thicken the parts too thin to print at those heights.";
    // Nothing left to print after slicing: the model is too small, often a
    // model drawn in inches or metres read as millimetres.
    if (icontains(text, "No object can be printed") || icontains(text, "No layers were detected"))
        return "Check the model's size: scale it (--scale), or read it as inches (--convert-unit).";
    // The prime tower checks the engine makes while it slices (Print.cpp
    // 5702-5706 at f92a7c0). A tower too big for its bed has its own advice
    // (prime_tower_misfit): no other place helps it.
    if (icontains(text, "Prime tower is") && !icontains(text, "Make the tower smaller"))
        return "Move the prime tower with --wipe-tower-x and --wipe-tower-y, or turn it off with "
               "--enable-prime-tower=0.";
    return {};
}

void add_engine_reason(std::string& reasons, const char* what) {
    std::string text = boost::algorithm::trim_copy(std::string(what ? what : ""));
    if (text.empty())
        return;
    if (const std::string remedy = engine_reason_remedy(text); !remedy.empty())
        text += (text.back() == '.' ? " " : ". ") + remedy;
    reasons = text + (reasons.empty() ? "" : " " + reasons);
}

} // namespace slicer_cli
