// Vectors for tests/shortest_path.rs: the orders that OrcaSlicer's ShortestPath.cpp and GCode/OrderingStrategies.cpp give to
// points and to extrusions. Lines:
//   points <x y ...>, then start <x y>, then six orders: chain_points_with_postprocessing() without and with the start,
//   snake_core(), order_points_with_strategy() with Snake and BestOfStrategies, and a random order after tsp_2opt_improve(),
//   tsp_remove_crossings() and tsp_rotate_minimize_closing(), with that random order before them.
//   paths <kind x y x y ...> with the kind 0 a path, 1 a path that keeps its direction, 2 a loop, then start <x y>, then the
//   order of chain_and_reorder_extrusion_entities(), a reversed path as -1 - index.
#include "libslic3r/ShortestPath.hpp"
#include "libslic3r/GCode/OrderingStrategies.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/PrintConfig.hpp"
#include <cstdio>
#include <numeric>
#include <random>

using namespace Slic3r;

static void order(const std::vector<size_t> &path) { for (size_t i : path) printf(" %zu", i); printf("\n"); }

int main()
{
    std::mt19937_64 rng(11);
    auto coordinate = [&rng](int kind, double size) {
        // Places on a grid, with many equal distances, and places anywhere.
        const double v = double(rng() >> 11) / double(1ull << 53) * size;
        return coord_t(kind == 0 ? std::round(v / 20.) * 20. * 1e6 : v * 1e6);
    };
    const int sizes[] = { 1, 2, 3, 4, 5, 8, 10, 11, 14, 23, 40, 70 };
    for (int i = 0; i < 36; ++ i) {
        Points points;
        for (int k = 0; k < sizes[i % 12]; ++ k) {
            const coord_t x = coordinate(i / 12, 200.), y = coordinate(i / 12, 160.);
            points.emplace_back(x, y);
        }
        printf("points");
        for (const Point &p : points) printf(" %lld %lld", (long long)p.x(), (long long)p.y());
        const coord_t x = coordinate(1, 200.), y = coordinate(1, 160.);
        const Point start(x, y);
        printf("\nstart %lld %lld\n", (long long)start.x(), (long long)start.y());
        order(chain_points_with_postprocessing(points));
        order(chain_points_with_postprocessing(points, &start));
        order(snake_core(points));
        order(order_points_with_strategy(points, PrintOrder::Snake, &start));
        order(order_points_with_strategy(points, PrintOrder::BestOfStrategies, &start));
        std::vector<size_t> path(points.size());
        std::iota(path.begin(), path.end(), coord_t(0));
        for (size_t k = path.size(); k > 1; -- k) std::swap(path[k - 1], path[rng() % k]);
        order(path);
        tsp_2opt_improve(path, points);
        tsp_remove_crossings(path, points);
        tsp_rotate_minimize_closing(path, points);
        order(path);
    }
    const int counts[] = { 1, 2, 3, 4, 5, 7, 8, 9, 12, 20, 35, 60 };
    for (int i = 0; i < 48; ++ i) {
        ExtrusionEntitiesPtr entities;
        printf("paths");
        for (int k = 0; k < counts[i % 12]; ++ k) {
            const int kind = i / 24 == 0 ? 0 : int(rng() % 3);
            ExtrusionPath path(erExternalPerimeter, 0.1, float(k), 0.2f);
            const coord_t x = coordinate(i / 12 % 2, 120.), y = coordinate(1, 120.), dx = coordinate(1, 30.), dy = coordinate(1, 30.);
            path.polyline.points.emplace_back(x, y, coord_t(0));
            path.polyline.points.emplace_back(x + dx, y + dy, coord_t(0));
            if (kind == 2)
                path.polyline.points.emplace_back(x, y, coord_t(0));
            printf(" %d %lld %lld %lld %lld", kind, (long long)x, (long long)y, (long long)(x + dx), (long long)(y + dy));
            if (kind == 1)
                path.set_reverse();
            if (kind == 2)
                entities.emplace_back(new ExtrusionLoop(path));
            else
                entities.emplace_back(new ExtrusionPath(path));
        }
        const coord_t x = coordinate(1, 120.), y = coordinate(1, 120.);
        const Point start(x, y);
        printf("\nstart %lld %lld\n", (long long)start.x(), (long long)start.y());
        std::vector<Point> first;
        for (const ExtrusionEntity *entity : entities) first.emplace_back(entity->first_point());
        chain_and_reorder_extrusion_entities(entities, start);
        for (const ExtrusionEntity *entity : entities) {
            const int id = entity->is_loop() ? int(static_cast<const ExtrusionLoop*>(entity)->paths.front().width) : int(static_cast<const ExtrusionPath*>(entity)->width);
            printf(" %d", entity->first_point() == first[id] ? id : -1 - id);
        }
        printf("\n");
    }
}
