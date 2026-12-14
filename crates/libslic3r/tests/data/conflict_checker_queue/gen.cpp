// Vectors for tests/conflict_checker_queue_native_parity.rs: the pin's LinesBucketQueue (GCode/ConflictChecker.cpp
// 93-131, ConflictChecker.hpp 54-122): after every emplace_back_bucket and every getCurrBottomZ, the order of the
// std::priority_queue's underlying vector (each pointer as its index into line_buckets), so the libc++ heap
// (push_heap / pop_heap under LinesBucketPtrComp) and the queue's rebuild when line_buckets reallocates are compared,
// besides the bottom z each step returns. Buckets of 0 to 6 layers whose bottom_z lie on shared grids (ties between
// buckets and inside one), 1 to 17 buckets per queue (the vector's capacity grows 1, 2, 4, 8, 16, 32).
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line in place
// of main.cpp.o: target/parity-tools/build.sh <this file> <output binary>. Usage: gen | gzip -9n > vectors.txt.gz
// Format, one queue per line: Q <nb> { B <nl> <bottom_z as %a>*nl }*nb, then after each emplace `e <n> <index>*n`,
// then per step `g <z as %a> <n> <index>*n`, then E.
#include <cstdint>
#include <cstdio>
#include <queue>
#include <vector>
#define private public
#define protected public
#include "libslic3r/GCode/ConflictChecker.cpp"
#undef protected
#undef private

using namespace Slic3r;

static uint64_t s = 0xD1B54A32D192ED03ULL;
static uint32_t lcg() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(s >> 33); }

// The priority_queue's protected container, read through a derived class's member pointer.
using PtrQueue = std::priority_queue<LinesBucket *, std::vector<LinesBucket *>, LinesBucketPtrComp>;
struct QueueAccess : PtrQueue
{
    static const std::vector<LinesBucket *> &container(const PtrQueue &q) { return q.*(&QueueAccess::c); }
};

static void print_heap(const char *tag, const LinesBucketQueue &q)
{
    const auto &c = QueueAccess::container(q.line_bucket_ptr_queue);
    printf(" %s %zu", tag, c.size());
    for (const LinesBucket *p : c) printf(" %d", int(p - q.line_buckets.data()));
}

int main()
{
    int n_q = 0;
    for (int i = 0; i < 1500; ++i) {
        int nb = 1 + int(lcg() % 17);
        LinesBucketQueue q;
        printf("Q %d", nb);
        std::vector<std::vector<float>> zs(nb);
        for (int b = 0; b < nb; ++b) {
            int nl = int(lcg() % 7); // layers (0: an empty bucket)
            float h = (lcg() % 3 == 0) ? 0.1f : 0.2f;
            float z0 = (lcg() % 3 == 0) ? 0.3f : ((lcg() % 2) ? 0.f : 0.2f);
            ExtrusionLayers els;
            printf(" B %d", nl);
            for (int k = 0; k < nl; ++k) {
                ExtrusionLayer el;
                el.layer    = nullptr;
                el.bottom_z = (lcg() % 5 == 0 && k > 0) ? els.back().bottom_z : z0 + h * float(k);
                if (lcg() % 9 == 0) el.bottom_z += 5e-5f; // within EPSILON of the grid
                el.height = h;
                printf(" %a", el.bottom_z);
                els.push_back(el);
            }
            q.emplace_back_bucket(std::move(els), (const void *) (intptr_t) (b + 1), Point(0, 0));
            print_heap("e", q);
        }
        int steps = 0;
        while (q.valid()) {
            float z = q.getCurrBottomZ();
            printf(" g %a", z);
            print_heap("h", q);
            if (++steps > 200) break;
        }
        printf(" E\n");
        ++n_q;
    }
    fprintf(stderr, "%d queues\n", n_q);
    return 0;
}
