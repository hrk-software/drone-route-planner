#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>
#include <string>

#include "../src/planner.hpp"

static int failures = 0, checks = 0;
#define CHECK(e) do { ++checks; if (!(e)) { ++failures; std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #e); } } while (0)
static bool near(double a, double b) { return std::abs(a - b) < 1e-6; }

int main() {
    const Algorithm both[] = {Algorithm::Dijkstra, Algorithm::AStar};
    for (auto a : both) {
        Grid g(10, 10);
        CHECK(near(plan(g, {0, 0}, {9, 0}, a).cost, 9));
        CHECK(near(plan(g, {0, 0}, {9, 9}, a).cost, 9 * std::sqrt(2.0)));
        CHECK(plan(g, {3, 3}, {3, 3}, a).cells.size() == 1);
        for (int y = 0; y < 10; ++y) g.set({5, y}, 0);  // wall across the map
        CHECK(!plan(g, {0, 0}, {9, 0}, a).found);
        CHECK(!plan(g, {0, 0}, {5, 5}, a).found);       // goal inside a no-fly zone
        g.set({5, 9}, 1);                               // one gap at the bottom
        const Path p = plan(g, {0, 0}, {9, 0}, a);
        CHECK(p.found);
        for (Cell c : p.cells) CHECK(g.open(c));
    }
    {   // Diagonal moves must not cut a blocked corner.
        Grid g(2, 2);
        g.set({1, 0}, 0);
        CHECK(near(plan(g, {0, 0}, {1, 1}, Algorithm::AStar).cost, 2));
    }
    {   // Same route cost from both planners on 200 random maps, with fewer nodes overall.
        std::mt19937 rng(11);
        std::size_t dn = 0, an = 0;
        for (int i = 0; i < 200; ++i) {
            const Grid g = Grid::random(60, 60, 0.3, rng);
            const Path d = plan(g, {0, 0}, {59, 59}, Algorithm::Dijkstra), a = plan(g, {0, 0}, {59, 59}, Algorithm::AStar);
            CHECK(d.found == a.found);
            CHECK(near(d.cost, a.cost));
            dn += d.expanded; an += a.expanded;
        }
        CHECK(an < dn);
    }
    {   // Mission limits. 40 cells of 50 m is 2 km each way.
        const Grid g(50, 50);
        Drone d;
        const Cell depot{0, 0}, to{40, 0};
        const Mission ok = fly(g, d, depot, {to, 1.0, 10}, Algorithm::AStar);
        CHECK(ok.outcome == Outcome::Delivered);
        CHECK(near(ok.minutes, 2.4));
        CHECK(near(ok.energy_wh, 2 * 13.0 + 2 * 9.0));
        CHECK(fly(g, d, depot, {to, 6.0, 10}, Algorithm::AStar).outcome == Outcome::TooHeavy);
        CHECK(fly(g, d, depot, {to, 1.0, 2.0}, Algorithm::AStar).outcome == Outcome::Late);
        d.battery_wh = 50;  // 44 Wh needed, only 40 usable after the reserve
        CHECK(fly(g, d, depot, {to, 1.0, 10}, Algorithm::AStar).outcome == Outcome::Battery);
    }
    {
        std::istringstream in("type octile\nheight 2\nwidth 3\nmap\n..@\n.T.\n");
        const Grid g = Grid::from_movingai(in);
        CHECK(g.width() == 3 && g.height() == 2);
        CHECK(g.open({0, 0}) && !g.open({2, 0}) && !g.open({1, 1}) && g.open({2, 1}));
        std::istringstream bad("type octile\nheight 2\nwidth 3\nmap\n..\n");
        bool threw = false;
        try { Grid::from_movingai(bad); } catch (const std::exception&) { threw = true; }
        CHECK(threw);
    }
    {   // A trip that is too far for one battery needs the charger in the middle.
        const Grid g(200, 5);
        Drone d;
        d.battery_wh = 100;  // 80 usable: 4.7 km loaded with 2 kg
        const Cell depot{0, 2}, goal{140, 2};
        CHECK(!plan_with_charging(g, d, depot, goal, 2, {}).found);
        const Trip t = plan_with_charging(g, d, depot, goal, 2, {{80, 2}});
        CHECK(t.found && t.stops.size() == 3 && t.legs.size() == 2);
        CHECK(near(t.minutes, 140 * 0.06 + 80 * 0.05 * 17 / 600 * 60));
        CHECK(near(t.energy_wh, 7 * 17.0));
        CHECK(!plan_with_charging(g, d, depot, goal, 6, {{80, 2}}).found);   // too heavy
        CHECK(!plan_with_charging(g, d, depot, {199, 2}, 2, {{80, 2}}).found);
        CHECK(plan_with_charging(g, d, depot, {30, 2}, 2, {{80, 2}}).stops.size() == 2);  // no needless stop
        CHECK(to_svg(g, t, {{80, 2}}).find("</svg>") != std::string::npos);
    }
    {   // Compare with trying every order of every set of chargers, on 150 random maps.
        std::mt19937 rng(5);
        const double inf = std::numeric_limits<double>::infinity();
        int reached = 0, with_stops = 0;
        for (int round = 0; round < 150; ++round) {
            const Grid g = Grid::random(60, 60, 0.25, rng);
            std::uniform_int_distribution<int> r(0, 59);
            const auto cell = [&] { Cell c; do c = {r(rng), r(rng)}; while (!g.open(c)); return c; };
            Drone d;
            d.battery_wh = 45;
            const Cell depot = cell(), goal = cell();
            const std::vector<Cell> pads{cell(), cell(), cell(), cell()};
            const double usable = 36, out = 0.05 * 17, back = 0.05 * 9;
            const auto dist = [&](Cell a, Cell b) { const Path p = plan(g, a, b, Algorithm::Dijkstra); return p.found ? p.cost : inf; };
            double home = dist(goal, depot), best = inf;
            for (Cell c : pads) home = std::min(home, dist(goal, c));
            for (int mask = 0; mask < 16; ++mask) {
                std::vector<int> order;
                for (int i = 0; i < 4; ++i) if (mask >> i & 1) order.push_back(i);
                do {
                    double t = 0;
                    Cell at = depot;
                    for (int i : order) {
                        const double wh = dist(at, pads[i]) * out;
                        t += wh <= usable ? dist(at, pads[i]) * 0.06 + wh / 10 : inf;
                        at = pads[i];
                    }
                    const double last = dist(at, goal);
                    best = std::min(best, last * out + home * back <= usable ? t + last * 0.06 : inf);
                } while (std::next_permutation(order.begin(), order.end()));
            }
            const Trip t = plan_with_charging(g, d, depot, goal, 2, pads);
            CHECK(t.found == (best < inf));
            if (t.found) { CHECK(near(t.minutes, best)); ++reached; with_stops += t.stops.size() > 2; }
        }
        CHECK(reached > 20 && with_stops > 5);
    }
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures != 0;
}
