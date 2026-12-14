// Native vectors for tests/mutable_skip_heap_priority_queue_native_parity.rs: the pin's
// MutableSkipHeapPriorityQueue (MutablePriorityQueue.hpp:172-420, with SkipHeapAddressing) built by
// make_miniheap_mutable_priority_queue with block sizes 4, 8 and 16 and ResetIndexWhenRemoved true and
// false, on random operation sequences with tied keys; after every operation the size, the top element and
// the heap index the setter stored for every element are printed.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: H <block> <reset> <nops> (<op> <a> <b>)* -> per op: <size> <top id or -1> ; <pos of ids 0..15>*
#include "libslic3r/MutablePriorityQueue.hpp"
#include <array>
#include <cinttypes>
#include <cstdio>
#include <limits>
#include <vector>

static uint64_t g_state = 0x510E527FADE682D1ULL;
static uint64_t xs() { g_state ^= g_state << 13; g_state ^= g_state >> 7; g_state ^= g_state << 17; return g_state; }

struct E { int id; int key; };

template<size_t Block, bool Reset> static void run() {
    std::vector<size_t> pos(16, std::numeric_limits<size_t>::max());
    auto q = make_miniheap_mutable_priority_queue<E, Block, Reset>([&pos](E &e, size_t i) { pos[e.id] = i; }, [](E &a, E &b) { return a.key < b.key; });
    q.reserve(8);
    std::vector<bool> in(16, false);
    int nops = 1 + int(xs() % 40);
    std::vector<std::array<int, 3>> ops;
    for (int i = 0; i < nops; ++i) ops.push_back({int(xs() % 4), int(xs() % 16), int(xs() % 6)});
    std::printf("H %zu %d %d", Block, int(Reset), nops);
    for (auto &o : ops) std::printf(" %d %d %d", o[0], o[1], o[2]);
    std::printf(" ->");
    for (auto &o : ops) {
        int op = o[0], id = o[1], key = o[2];
        if (op == 0 && !in[id]) { q.push(E{id, key}); in[id] = true; }
        else if (op == 1 && !q.empty()) { in[q.top().id] = false; q.pop(); }
        else if (op == 2 && in[id]) { q[pos[id]].key = key; q.update(pos[id]); }
        else if (op == 3 && in[id]) { q.remove(pos[id]); in[id] = false; }
        std::printf(" %zu %d ;", q.size(), q.empty() ? -1 : q.top().id);
        for (int i = 0; i < 16; ++i) std::printf(" %lld", pos[i] == std::numeric_limits<size_t>::max() ? -1LL : (long long) pos[i]);
    }
    std::printf("\n");
}

int main() {
    for (int c = 0; c < 3000; ++c) {
        switch (c % 6) {
        case 0: run<4, true>(); break;
        case 1: run<4, false>(); break;
        case 2: run<8, true>(); break;
        case 3: run<8, false>(); break;
        case 4: run<16, true>(); break;
        default: run<16, false>(); break;
        }
    }
    return 0;
}
