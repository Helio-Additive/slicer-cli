// Native vectors for tests/libslic3r_templates_native_parity.rs: the pin's free templates of
// libslic3r.h:130-400 (append and append_reversed, both overloads; cast; remove_nulls;
// sort_remove_duplicates; lower_bound_by_predicate; binary_find; binary_find_by_predicate; contains and
// one_of, both overloads; sqr; lerp; is_approx, both overloads; range with Range's begin, end, size and
// empty; fast_round_up), instantiated in a
// translation unit compiled with slicer_cli's flags, on deterministic random inputs. Doubles and floats
// are written as their bit patterns (hex), so signed zeros and the last bit compare.
//
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: one case per line, "<tag> <inputs> -> <outputs>", tags as in the test.
#include "libslic3r/libslic3r.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <optional>
#include <vector>

using namespace Slic3r;

static uint64_t g_state = 0xBE5466CF34E90C6CULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static int ri(int span) { return int(int64_t(xs() % uint64_t(2 * span + 1)) - span); }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static uint32_t fbits(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static std::vector<int> rvec(int maxn, int span) { std::vector<int> v(xs() % uint64_t(maxn + 1)); for (int &x : v) x = ri(span); return v; }
static void pv(const std::vector<int> &v) { std::printf(" %zu", v.size()); for (int x : v) std::printf(" %d", x); }
static double rnum() {
    switch (xs() % 6) {
    case 0: return 0.;
    case 1: return -0.;
    case 2: return double(ri(5));
    case 3: return double(ri(3)) * 0.5;
    default: return (rd() - 0.5) * 1e6;
    }
}

int main() {
    for (int c = 0; c < 2000; ++c) {
        // append / append_reversed, both overloads
        std::vector<int> d = rvec(5, 50), s = rvec(5, 50);
        std::vector<int> d1 = d, d2 = d, d3 = d, d4 = d, s2 = s, s4 = s;
        append(d1, s);
        append(d2, std::move(s2));
        append_reversed(d3, s);
        append_reversed(d4, std::move(s4));
        std::printf("A"); pv(d); pv(s); std::printf(" ->"); pv(d1); pv(d2); pv(s2); pv(d3); pv(d4); pv(s4); std::printf("\n");
    }
    for (int c = 0; c < 2000; ++c) {
        // cast
        std::vector<double> v(xs() % 6);
        for (double &x : v) x = (rd() - 0.5) * ((c % 2) ? 1e9 : 10.);
        std::vector<int> ci = cast<int>(v);
        std::vector<float> cf = cast<float>(v);
        std::vector<double> cd = cast<double>(ci);
        std::printf("K %zu", v.size()); for (double x : v) std::printf(" %016" PRIx64, bits(x));
        std::printf(" ->"); pv(ci); for (float x : cf) std::printf(" %08" PRIx32, fbits(x)); for (double x : cd) std::printf(" %016" PRIx64, bits(x)); std::printf("\n");
    }
    for (int c = 0; c < 2000; ++c) {
        // remove_nulls: pointers into an array, printed as indices
        static int arr[16];
        std::vector<int *> v(xs() % 9);
        for (int *&p : v) p = (xs() % 3 == 0) ? nullptr : &arr[xs() % 16];
        std::printf("N %zu", v.size()); for (int *p : v) std::printf(" %d", p ? int(p - arr) : -1);
        remove_nulls(v);
        std::printf(" -> %zu", v.size()); for (int *p : v) std::printf(" %d", int(p - arr)); std::printf("\n");
    }
    for (int c = 0; c < 3000; ++c) {
        // sort_remove_duplicates on doubles (signed zeros, repeats) and ints
        std::vector<double> v(xs() % 40);
        for (double &x : v) x = rnum();
        std::vector<int> vi = rvec(40, 6);
        std::printf("S %zu", v.size()); for (double x : v) std::printf(" %016" PRIx64, bits(x)); pv(vi);
        sort_remove_duplicates(v);
        sort_remove_duplicates(vi);
        std::printf(" -> %zu", v.size()); for (double x : v) std::printf(" %016" PRIx64, bits(x)); pv(vi); std::printf("\n");
    }
    for (int c = 0; c < 3000; ++c) {
        // lower_bound_by_predicate, binary_find, binary_find_by_predicate on sorted ints; contains, one_of
        std::vector<int> v = rvec(12, 20);
        std::sort(v.begin(), v.end());
        int key = ri(22);
        size_t lb = lower_bound_by_predicate(v.begin(), v.end(), [key](int x) { return x < key; }) - v.begin();
        size_t bf = binary_find(v.begin(), v.end(), key) - v.begin();
        size_t bfg = binary_find(v.rbegin(), v.rend(), key, std::greater<>()) - v.rbegin();
        size_t bp = binary_find_by_predicate(v.begin(), v.end(), [key](int x) { return x < key; }, [key](int x) { return x == key; }) - v.begin();
        bool ct = contains(v, key);
        bool o1 = one_of(key, v);
        bool o2 = one_of(key, {1, 2, 3, -4});
        bool c2 = contains({5, -6, 7}, key);
        std::printf("L"); pv(v); std::printf(" %d -> %zu %zu %zu %zu %d %d %d %d\n", key, lb, bf, bfg, bp, int(ct), int(o1), int(o2), int(c2));
    }
    for (int c = 0; c < 6000; ++c) {
        // sqr, lerp, is_approx (both overloads, default and given precision), fast_round_up
        double a = rnum(), b = rnum(), t = rd();
        if (c % 7 == 0) t = double(c % 3) * 0.5;
        int ia = ri(40000);
        double p = rd() * 1e-3;
        float fa = float(a), fb = float(b);
        double r = (c % 3 == 0) ? (double(ri(8)) * 0.5 + ((c % 2) ? 0.0 : (rd() - 0.5) * 1e-9)) : (rd() - 0.5) * 2e9;
        if (c % 11 == 0) r = 0.49999999999999994;
        if (c % 13 == 0) r = -0.49999999999999994;
        double b2 = a + (rd() - 0.5) * 4e-4;
        std::optional<double> oa = (c % 4 == 0) ? std::nullopt : std::optional<double>(a);
        std::optional<double> ob = (c % 5 == 0) ? std::nullopt : std::optional<double>(b2);
        int ib = ia + ri(1);
        std::printf("M %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %d %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %d %d %d %d ->",
                    bits(a), bits(b), bits(t), ia, bits(p), bits(r), bits(b2), oa.has_value() ? 1 : 0, ob.has_value() ? 1 : 0, ib, 0);
        std::printf(" %016" PRIx64 " %lld %016" PRIx64, bits(sqr(a)), (long long)sqr((long long)ia), bits(lerp(a, b, t)));
        std::printf(" %d %d %d %d %d %d", int(is_approx(a, b2)), int(is_approx(a, b2, p)), int(is_approx(fa, float(b2))), int(is_approx(ia, ib)),
                    int(is_approx(oa, ob)), int(is_approx(fa, fb, float(p))));
        std::printf(" %d %lld\n", fast_round_up<int>(std::fmod(r, 1e9)), (long long)fast_round_up<long long>(r));
    }
    for (int c = 0; c < 500; ++c) {
        std::vector<int> v = rvec(6, 9);
        auto rg = range(v);
        std::printf("R"); pv(v); std::printf(" -> %zu %d %zu", rg.size(), int(rg.empty()), size_t(rg.end() - v.begin())); for (int x : rg) std::printf(" %d", x); std::printf("\n");
    }
    return 0;
}
