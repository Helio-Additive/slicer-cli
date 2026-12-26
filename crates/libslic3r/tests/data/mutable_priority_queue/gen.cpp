// Native vectors for tests/mutable_priority_queue_native_parity.rs: the pin's MutablePriorityQueue
// (MutablePriorityQueue.hpp:8-165: make_mutable_priority_queue, reserve, push, pop, top, remove, update,
// size, empty, begin/end, update_heap_up / update_heap_down) with ResetIndexWhenRemoved true and false, on
// random operation sequences over elements {id, key} with tied keys; after every operation the heap order
// (ids) and the index the setter stored for every id are printed.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: Q <reset 0/1> <nops> (<op> <a> <b>)* -> per op: <size> <ids>* ; <pos of ids 0..15>*
//   op: 0 push id key | 1 pop | 2 update id key | 3 remove id
#include "libslic3r/MutablePriorityQueue.hpp"
#include <cinttypes>
#include <cstdio>
#include <limits>
#include <vector>



static uint64_t g_state = 0x3C6EF372FE94F82AULL;
static uint64_t xs() { g_state ^= g_state << 13; g_state ^= g_state >> 7; g_state ^= g_state << 17; return g_state; }

struct E { int id; int key; };

template<bool Reset> static void run(int c) {
    std::vector<size_t> pos(16, std::numeric_limits<size_t>::max());
    auto q = make_mutable_priority_queue<E, Reset>([&pos](E &e, size_t i) { pos[e.id] = i; }, [](E &a, E &b) { return a.key < b.key; });
    q.reserve(8);
    std::vector<bool> in(16, false);
    int nops = 1 + int(xs() % 30);
    std::vector<std::array<int, 3>> ops;
    for (int i = 0; i < nops; ++i) {
        int op = int(xs() % 4), id = int(xs() % 16), key = int(xs() % 6);
        ops.push_back({op, id, key});
    }
    std::printf("Q %d %d", int(Reset), nops);
    for (auto &o : ops) std::printf(" %d %d %d", o[0], o[1], o[2]);
    std::printf(" ->");
    for (auto &o : ops) {
        int op = o[0], id = o[1], key = o[2];
        if (op == 0 && !in[id]) { q.push(E{id, key}); in[id] = true; }
        else if (op == 1 && !q.empty()) { in[q.top().id] = false; q.pop(); }
        else if (op == 2 && in[id]) { q[pos[id]].key = key; q.update(pos[id]); }
        else if (op == 3 && in[id]) { q.remove(pos[id]); in[id] = false; }
        std::printf(" %zu", q.size());
        for (auto it = q.cbegin(); it != q.cend(); ++it) std::printf(" %d", it->id);
        std::printf(" ;");
        for (int i = 0; i < 16; ++i) std::printf(" %lld", pos[i] == std::numeric_limits<size_t>::max() ? -1LL : (long long) pos[i]);
    }
    std::printf("\n");
}

int main() {
    for (int c = 0; c < 3000; ++c) {
        if (c % 2) run<true>(c); else run<false>(c);
    }
    return 0;
}
