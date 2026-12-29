// Native vectors for crates/cgal-min/tests/compact_container_native_parity.rs: CGAL 5.4's
// Compact_container (the storage of Triangulation_data_structure_2's faces and vertices) under
// fixed-seed sequences of insertions and erasures; the erased element is the k-th in iteration
// order, k from the same LCG the test runs. After every operation of a run the line prints the
// iteration order of the inserted sequence numbers and the capacity.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>. Run: <binary> > vectors.txt
#include <CGAL/Compact_container.h>
#include <cstdio>
#include <cstdint>

struct Item {
    int value;
    void *p = nullptr; // Compact_container squats the pointer bits of this member
    void *for_compact_container() const { return p; }
    void for_compact_container(void *ptr) { p = ptr; }
};

static uint64_t g_state = 0x5851F42D4C957F2DULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }

int main() {
    for (int run = 0; run < 40; ++run) {
        CGAL::Compact_container<Item> cc;
        int n_ops = 20 + int(lcg() % 400);
        int seq = 0;
        std::printf("run %d\n", n_ops);
        for (int op = 0; op < n_ops; ++op) {
            bool do_insert = cc.size() == 0 || (lcg() % 100) < (run % 2 ? 60u : 75u);
            if (do_insert) {
                Item it; it.value = seq++;
                cc.insert(it);
                std::printf("i");
            } else {
                std::size_t k = lcg() % cc.size();
                auto it = cc.begin();
                for (std::size_t j = 0; j < k; ++j) ++it;
                std::printf("e%zu", k);
                cc.erase(it);
            }
            std::printf(" %zu", (std::size_t) cc.capacity());
            for (const Item &x : cc) std::printf(" %d", x.value);
            std::printf("\n");
        }
    }
    return 0;
}
