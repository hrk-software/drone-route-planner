// Flies the same random deliveries with both planners and compares them.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <optional>
#include <string>

#include "planner.hpp"

int main(int argc, char** argv) {
    int maps = 20, per_map = 50, size = 200;
    unsigned seed = 7;
    std::string file;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        const auto value = [&]() -> const char* {
            if (i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", a.c_str()); std::exit(2); }
            return argv[++i];
        };
        if (a == "--maps") maps = std::atoi(value());
        else if (a == "--deliveries") per_map = std::atoi(value());
        else if (a == "--size") size = std::atoi(value());
        else if (a == "--seed") seed = static_cast<unsigned>(std::atoi(value()));
        else if (a == "--map") { file = value(); maps = 1; }
        else { std::fprintf(stderr, "usage: bench [--maps N] [--deliveries N] [--size N] [--seed N] [--map file.map]\n"); return 2; }
    }
    if (maps < 1 || per_map < 1 || size < 16) { std::fprintf(stderr, "maps and deliveries must be at least 1, size at least 16\n"); return 2; }

    std::mt19937 rng(seed);
    const Drone drone;
    std::map<std::string, int> outcomes;
    double expanded[2] = {0, 0}, micros[2] = {0, 0};
    int total = 0, mismatches = 0;
    for (int m = 0; m < maps; ++m) {
        std::optional<Grid> loaded;
        if (!file.empty()) {
            std::ifstream in(file);
            if (!in) { std::fprintf(stderr, "cannot open %s\n", file.c_str()); return 1; }
            try { loaded = Grid::from_movingai(in); }
            catch (const std::exception& e) { std::fprintf(stderr, "%s\n", e.what()); return 1; }
        }
        const Grid grid = loaded ? *loaded : Grid::random(size, size, 0.25, rng);
        std::uniform_int_distribution<int> rx(0, grid.width() - 1), ry(0, grid.height() - 1);
        const auto open_cell = [&] { Cell c; do c = {rx(rng), ry(rng)}; while (!grid.open(c)); return c; };
        std::uniform_real_distribution<double> kg(0.2, 5.5), deadline(6, 25);
        const Cell depot = open_cell();
        for (int k = 0; k < per_map; ++k, ++total) {
            const Delivery d{open_cell(), kg(rng), deadline(rng)};
            Mission r[2];
            for (int a = 0; a < 2; ++a) {
                const auto t0 = std::chrono::steady_clock::now();
                r[a] = fly(grid, drone, depot, d, a ? Algorithm::AStar : Algorithm::Dijkstra);
                micros[a] += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
                expanded[a] += static_cast<double>(r[a].expanded);
            }
            if (r[0].outcome != r[1].outcome || std::abs(r[0].out.cost - r[1].out.cost) > 1e-6) ++mismatches;
            ++outcomes[name(r[1].outcome)];
        }
    }
    std::printf("%d deliveries on %d map(s)\n\n", total, maps);
    std::printf("%-10s %16s %14s\n", "planner", "nodes/delivery", "us/delivery");
    for (int a = 0; a < 2; ++a) std::printf("%-10s %16.0f %14.1f\n", a ? "A*" : "Dijkstra", expanded[a] / total, micros[a] / total);
    std::printf("\nA* expanded %.1f%% fewer nodes. Route costs that differ: %d\n\n", 100.0 * (1 - expanded[1] / std::max(1.0, expanded[0])), mismatches);
    for (const auto& [what, count] : outcomes) std::printf("%-20s %5d  %5.1f%%\n", what.c_str(), count, 100.0 * count / total);
    return mismatches ? 1 : 0;
}
