// The command-line tool. Run it with no arguments for help.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "planner.hpp"

namespace {
const char* kHelp =
    "route plan MAP --from X,Y --to X,Y [options]   find the fastest safe flight\n"
    "  --kg N            payload (default 1)\n"
    "  --charger X,Y     a charging pad; repeat for more\n"
    "  --battery WH      battery size (default 400)\n"
    "  --cell M          size of one map cell in metres (default 50)\n"
    "  --svg FILE        draw the route\n"
    "route verify MAP SCENARIO                      check against published answers\n"
    "\nMaps use the MovingAI text format: '.' is open and '@' or 'T' is a no-fly cell.\n";

[[noreturn]] void fail(const std::string& why) { std::fprintf(stderr, "route: %s\n", why.c_str()); std::exit(2); }

double number(const std::string& text) {
    std::size_t used = 0;
    double v = 0;
    try { v = std::stod(text, &used); } catch (const std::exception&) { used = 0; }
    if (!used || used != text.size() || !std::isfinite(v) || v < 0) fail("'" + text + "' is not a valid number");
    return v;
}

Cell point(const std::string& text) {
    std::istringstream in(text);
    Cell c;
    char comma = 0, extra = 0;
    if (!(in >> c.x >> comma >> c.y) || comma != ',' || in >> extra) fail("'" + text + "' is not a point like 12,40");
    return c;
}

Grid load(const std::string& file) {
    std::ifstream in(file);
    if (!in) fail("cannot open " + file);
    try { return Grid::from_movingai(in); } catch (const std::exception& e) { fail(file + ": " + e.what()); }
}

int plan_command(int argc, char** argv) {
    if (argc < 3) fail("which map?");
    const Grid grid = load(argv[2]);
    Drone drone;
    Cell from{-1, -1}, to{-1, -1};
    std::vector<Cell> chargers;
    double kg = 1;
    std::string svg;
    for (int i = 3; i < argc; ++i) {
        const std::string a = argv[i];
        if (i + 1 >= argc) fail(a + " needs a value");
        const std::string v = argv[++i];
        if (a == "--from") from = point(v);
        else if (a == "--to") to = point(v);
        else if (a == "--charger") chargers.push_back(point(v));
        else if (a == "--kg") kg = number(v);
        else if (a == "--battery") drone.battery_wh = number(v);
        else if (a == "--cell") drone.cell_m = number(v);
        else if (a == "--svg") svg = v;
        else fail("unknown option " + a);
    }
    if (!grid.open(from)) fail("--from must be an open cell on the map");
    if (!grid.open(to)) fail("--to must be an open cell on the map");
    for (Cell c : chargers) if (!grid.open(c)) fail("every --charger must be an open cell on the map");
    if (kg > drone.max_payload_kg) fail("the drone carries at most 5 kg");
    if (drone.cell_m == 0) fail("--cell must be more than 0");
    const Trip trip = plan_with_charging(grid, drone, from, to, kg, chargers);
    if (!svg.empty()) {
        std::ofstream out(svg);
        out << to_svg(grid, trip, chargers);
        if (!out) fail("cannot write " + svg);
    }
    if (!trip.found) {
        std::puts(plan(grid, from, to, Algorithm::AStar).found ? "No safe flight: the battery can't cover it. Try a charger or a lighter load."
                                                               : "No safe flight: no-fly zones block every way there.");
        return 1;
    }
    std::printf("%.1f minutes, %.1f of them charging. %.0f Wh used.\n", trip.minutes, trip.charging_minutes, trip.energy_wh);
    for (std::size_t i = 0; i < trip.stops.size(); ++i)
        std::printf("  %s %d,%d\n", i == 0 ? "start  " : i + 1 == trip.stops.size() ? "deliver" : "charge ", trip.stops[i].x, trip.stops[i].y);
    return 0;
}

int verify_command(int argc, char** argv) {
    if (argc != 4) fail("verify needs a map and a scenario file");
    const Grid grid = load(argv[2]);
    std::ifstream in(argv[3]);
    if (!in) fail(std::string("cannot open ") + argv[3]);
    std::string line;
    int total = 0, wrong = 0;
    std::size_t expanded[2] = {0, 0};
    while (std::getline(in, line)) {
        std::istringstream row(line);
        std::string bucket, name;
        int w, h;
        Cell a, b;
        double best;
        if (!(row >> bucket >> name >> w >> h >> a.x >> a.y >> b.x >> b.y >> best)) continue;  // the version line
        if (w != grid.width() || h != grid.height()) fail("the scenario is for a different map size");
        ++total;
        bool ok = true;
        for (int k = 0; k < 2; ++k) {
            const Path p = plan(grid, a, b, k ? Algorithm::AStar : Algorithm::Dijkstra);
            expanded[k] += p.expanded;
            ok = ok && p.found && std::abs(p.length - best) < 1e-3 * std::max(1.0, best * 1e-2);
        }
        wrong += !ok;
    }
    if (!total) fail("no problems found in the scenario file");
    std::printf("%d problems, %d differ from the published length. A* expanded %.1f%% fewer nodes than Dijkstra.\n", total, wrong,
                100.0 * (1.0 - static_cast<double>(expanded[1]) / static_cast<double>(expanded[0])));
    return wrong ? 1 : 0;
}
}  // namespace

int main(int argc, char** argv) {
    const std::string command = argc > 1 ? argv[1] : "";
    if (command == "plan") return plan_command(argc, argv);
    if (command == "verify") return verify_command(argc, argv);
    std::fputs(kHelp, command.empty() || command == "--help" ? stdout : stderr);
    return command.empty() || command == "--help" ? 0 : 2;
}
