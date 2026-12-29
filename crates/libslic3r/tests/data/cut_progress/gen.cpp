// Vectors for tests/cut_progress_native_parity.rs (R1044): CutUtils.hpp 27-61 CutProgressRange (sub, report, canceled
// and through them the private map) and Cut::was_canceled, compiled with the engine's flags. Per case a range with a
// recording progress callback and a cancel flag; then operations: S from to (sub, the range replaced; up to three
// levels), R local_percent hasmsg (report: the recorded percent and message, or none), C flag (canceled with the flag).
// Doubles as %016llx. W: Cut(nullptr, 0, identity).was_canceled() before and after set_progress.
#include "libslic3r/CutUtils.hpp"
#include "libslic3r/Model.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0xA4093822299F31D0ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main()
{
    int last_percent = -999;
    std::string last_msg;
    bool got = false;
    bool flag = false;
    CutProgressCallback cb = [&](int percent, const char *msg) { last_percent = percent; last_msg = msg ? msg : "<null>"; got = true; };
    CutCancelCallback cancel = [&]() { return flag; };
    for (int c = 0; c < 400; ++c) {
        CutProgressRange r = (c % 7 == 0) ? CutProgressRange() : CutProgressRange(cb, (c % 5 == 0) ? CutCancelCallback() : cancel);
        std::printf("N %d %d\n", (c % 7 == 0) ? 0 : 1, (c % 5 == 0) ? 0 : 1);
        int nops = 1 + int(xs() % 12);
        for (int k = 0; k < nops; ++k) {
            int op = int(xs() % 3);
            if (op == 0) {
                double from = (rd() - 0.1) * 120., to = (rd() - 0.1) * 120.;
                r = r.sub(from, to);
                std::printf("S"); pd(from); pd(to); std::printf("\n");
            } else if (op == 1) {
                double lp = (rd() - 0.15) * 140.;
                bool hasmsg = xs() % 2;
                got = false;
                r.report(lp, hasmsg ? "step" : nullptr);
                std::printf("R"); pd(lp); std::printf(" %d %d %d %s\n", int(hasmsg), int(got), got ? last_percent : 0, got ? last_msg.c_str() : "-");
            } else {
                flag = xs() % 2;
                std::printf("C %d %d\n", int(flag), int(r.canceled()));
            }
        }
    }
    Cut cut(nullptr, 0, Transform3d::Identity());
    bool w0 = cut.was_canceled();
    cut.set_progress(cb, cancel);
    std::printf("W %d %d\n", int(w0), int(cut.was_canceled()));
    return 0;
}
