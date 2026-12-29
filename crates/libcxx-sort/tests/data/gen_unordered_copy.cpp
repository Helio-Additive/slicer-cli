// Writes unordered_copy.txt: `hashes = order of the map = order of a copy of it`, the elements by the number of their
// insertion. Built with Apple's libc++: clang++ -std=c++17 -O2 gen_unordered_copy.cpp && ./a.out > unordered_copy.txt
#include <cstdio>
#include <random>
#include <unordered_map>
#include <vector>

struct Key { size_t hash; int at; bool operator==(const Key& o) const { return at == o.at; } };
struct KeyHash { size_t operator()(const Key& k) const { return k.hash; } };

int main()
{
    std::mt19937 rnd(20261229);
    for (int round = 0; round < 200; ++round) {
        const int count = 1 + int(rnd() % 24), bits = 2 + int(rnd() % 15);
        std::unordered_map<Key, int, KeyHash> map;
        for (int at = 0; at < count; ++at) {
            const Key key{size_t(rnd() & ((1u << bits) - 1)), at};
            map[key] = at;
            std::printf("%zu ", key.hash);
        }
        std::unordered_map<Key, int, KeyHash> copy;
        copy = map;
        for (const auto* m : {&map, &copy}) {
            std::printf("=");
            for (const auto& [key, at] : *m) std::printf(" %d", at);
            if (m == &map) std::printf(" ");
        }
        std::printf("\n");
    }
}
