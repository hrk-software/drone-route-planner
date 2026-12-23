#include "planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <sstream>
#include <stdexcept>

namespace {
constexpr double kDiag = 1.41421356237309504880;

// Straight-line lower bound on an 8-connected grid. Cell multipliers are never
// below 1, so this never overestimates and A* stays optimal.
double octile(Cell a, Cell b) {
    const int dx = std::abs(a.x - b.x), dy = std::abs(a.y - b.y);
    return std::max(dx, dy) + (kDiag - 1.0) * std::min(dx, dy);
}

struct Node {
    double f, g;
    int id;
    // On equal f, take the deeper node first: it is closer to the goal.
    bool operator<(const Node& o) const { return f != o.f ? f > o.f : g < o.g; }
};
}  // namespace

Grid Grid::random(int width, int height, double blocked, std::mt19937& rng) {
    Grid g(width, height);
    std::uniform_real_distribution<double> u(0, 1);
    // Rectangular no-fly zones until the requested share of the map is covered.
    const auto target = static_cast<std::size_t>(blocked * width * height);
    std::size_t covered = 0;
    while (covered < target) {
        const int zw = 2 + static_cast<int>(u(rng) * width / 8), zh = 2 + static_cast<int>(u(rng) * height / 8);
        const int x0 = static_cast<int>(u(rng) * width), y0 = static_cast<int>(u(rng) * height);
        for (int y = y0; y < std::min(height, y0 + zh); ++y)
            for (int x = x0; x < std::min(width, x0 + zw); ++x)
                if (g.cost({x, y}) > 0) { g.set({x, y}, 0); ++covered; }
    }
    // A few bands of headwind.
    for (int k = 0; k < 4; ++k) {
        const int y0 = static_cast<int>(u(rng) * height);
        const float m = 1.2f + static_cast<float>(u(rng)) * 0.8f;
        for (int y = y0; y < std::min(height, y0 + height / 12); ++y)
            for (int x = 0; x < width; ++x)
                if (g.cost({x, y}) > 0) g.set({x, y}, m);
    }
    return g;
}

Grid Grid::from_movingai(std::istream& in) {
    std::string key, type;
    int h = 0, w = 0;
    if (!(in >> key >> type) || key != "type") throw std::runtime_error("map: expected a 'type' line");
    while (in >> key && key != "map") {
        if (key == "height") in >> h;
        else if (key == "width") in >> w;
        else throw std::runtime_error("map: unknown header '" + key + "'");
    }
    if (w <= 0 || h <= 0) throw std::runtime_error("map: missing width or height");
    Grid g(w, h);
    std::string row;
    for (int y = 0; y < h; ++y) {
        if (!(in >> row) || static_cast<int>(row.size()) != w) throw std::runtime_error("map: bad row " + std::to_string(y));
        for (int x = 0; x < w; ++x) g.set({x, y}, row[x] == '.' || row[x] == 'G' ? 1.0f : 0.0f);
    }
    return g;
}

Path plan(const Grid& grid, Cell start, Cell goal, Algorithm algorithm) {
    Path result;
    if (!grid.open(start) || !grid.open(goal)) return result;
    const std::size_t n = static_cast<std::size_t>(grid.width()) * grid.height();
    std::vector<double> best(n, std::numeric_limits<double>::infinity());
    std::vector<int> parent(n, -1);
    std::vector<char> closed(n, 0);
    std::priority_queue<Node> frontier;
    const auto h = [&](Cell c) { return algorithm == Algorithm::AStar ? octile(c, goal) : 0.0; };

    const int s = grid.index(start), t = grid.index(goal);
    best[s] = 0;
    frontier.push({h(start), 0, s});
    while (!frontier.empty()) {
        const Node node = frontier.top();
        frontier.pop();
        if (closed[node.id]) continue;  // a cheaper copy was already expanded
        closed[node.id] = 1;
        ++result.expanded;
        if (node.id == t) break;
        const Cell c = grid.cell(node.id);
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                const Cell next{c.x + dx, c.y + dy};
                if ((!dx && !dy) || !grid.open(next)) continue;
                // No squeezing diagonally past the corner of a no-fly zone.
                if (dx && dy && (!grid.open({c.x + dx, c.y}) || !grid.open({c.x, c.y + dy}))) continue;
                const double step = (dx && dy ? kDiag : 1.0) * 0.5 * (grid.cost(c) + grid.cost(next));
                const int id = grid.index(next);
                const double g = best[node.id] + step;
                if (g < best[id]) {
                    best[id] = g;
                    parent[id] = node.id;
                    frontier.push({g + h(next), g, id});
                }
            }
    }
    if (!closed[t]) return result;
    result.found = true;
    result.cost = best[t];
    for (int i = t; i != -1; i = parent[i]) result.cells.push_back(grid.cell(i));
    std::reverse(result.cells.begin(), result.cells.end());
    for (std::size_t i = 1; i < result.cells.size(); ++i)
        result.length += octile(result.cells[i - 1], result.cells[i]);
    return result;
}

const char* name(Outcome o) {
    switch (o) {
        case Outcome::Delivered: return "delivered";
        case Outcome::TooHeavy: return "too heavy";
        case Outcome::NoRoute: return "no route";
        case Outcome::Battery: return "not enough battery";
        case Outcome::Late: return "past deadline";
    }
    return "?";
}

Mission fly(const Grid& grid, const Drone& drone, Cell depot, const Delivery& d, Algorithm algorithm) {
    Mission m;
    if (d.payload_kg > drone.max_payload_kg) { m.outcome = Outcome::TooHeavy; return m; }
    m.out = plan(grid, depot, d.to, algorithm);
    m.expanded = m.out.expanded;
    if (!m.out.found) return m;
    // Step costs are symmetric, so the return leg costs the same distance.
    const double km = m.out.cost * drone.cell_m / 1000.0;
    m.minutes = km / drone.speed_kmh * 60.0;
    m.energy_wh = km * (drone.wh_per_km + drone.wh_per_km_per_kg * d.payload_kg) + km * drone.wh_per_km;
    if (m.energy_wh > drone.battery_wh * (1.0 - drone.reserve)) m.outcome = Outcome::Battery;
    else if (m.minutes > d.deadline_min) m.outcome = Outcome::Late;
    else m.outcome = Outcome::Delivered;
    return m;
}

std::vector<double> distances(const Grid& grid, Cell from) {
    std::vector<double> best(static_cast<std::size_t>(grid.width()) * grid.height(), std::numeric_limits<double>::infinity());
    if (!grid.open(from)) return best;
    std::priority_queue<Node> frontier;
    best[grid.index(from)] = 0;
    frontier.push({0, 0, grid.index(from)});
    while (!frontier.empty()) {
        const Node node = frontier.top();
        frontier.pop();
        if (node.g > best[node.id]) continue;
        const Cell c = grid.cell(node.id);
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                const Cell next{c.x + dx, c.y + dy};
                if ((!dx && !dy) || !grid.open(next)) continue;
                if (dx && dy && (!grid.open({c.x + dx, c.y}) || !grid.open({c.x, c.y + dy}))) continue;
                const double g = node.g + (dx && dy ? kDiag : 1.0) * 0.5 * (grid.cost(c) + grid.cost(next));
                const int id = grid.index(next);
                if (g < best[id]) { best[id] = g; frontier.push({g, g, id}); }
            }
    }
    return best;
}

Trip plan_with_charging(const Grid& grid, const Drone& drone, Cell depot, Cell goal, double payload_kg,
                        const std::vector<Cell>& chargers) {
    Trip trip;
    if (payload_kg < 0 || payload_kg > drone.max_payload_kg || !grid.open(depot) || !grid.open(goal)) return trip;
    // Search a small graph whose nodes are the depot, the chargers and the goal.
    std::vector<Cell> stops{depot};
    for (Cell c : chargers) if (grid.open(c)) stops.push_back(c);
    const std::size_t n = stops.size();
    const double inf = std::numeric_limits<double>::infinity();
    const double km = drone.cell_m / 1000.0, usable = drone.battery_wh * (1.0 - drone.reserve);
    const double loaded = km * (drone.wh_per_km + drone.wh_per_km_per_kg * payload_kg), empty = km * drone.wh_per_km;
    const double fly_min = km / drone.speed_kmh * 60.0;

    std::vector<std::vector<double>> hop(n, std::vector<double>(n + 1));  // the last column is the goal
    double home = inf;  // from the goal to the nearest place to land and charge
    for (std::size_t i = 0; i < n; ++i) {
        const auto field = distances(grid, stops[i]);
        for (std::size_t j = 0; j < n; ++j) hop[i][j] = field[grid.index(stops[j])];
        hop[i][n] = field[grid.index(goal)];
        home = std::min(home, hop[i][n]);
    }
    std::vector<double> minutes(n + 1, inf);
    std::vector<int> from(n + 1, -1);
    std::vector<char> done(n + 1, 0);
    minutes[0] = 0;
    for (std::size_t round = 0; round <= n; ++round) {
        std::size_t at = n + 1;
        for (std::size_t i = 0; i <= n; ++i) if (!done[i] && minutes[i] < inf && (at > n || minutes[i] < minutes[at])) at = i;
        if (at >= n) break;  // reached the goal, or nothing is left to reach
        done[at] = 1;
        for (std::size_t j = 0; j <= n; ++j) {
            const double wh = hop[at][j] * loaded;
            if (j == at || !(wh + (j == n ? home * empty : 0.0) <= usable + 1e-9)) continue;
            const double t = minutes[at] + hop[at][j] * fly_min + (j == n ? 0.0 : wh / drone.charge_w * 60.0);
            if (t < minutes[j]) { minutes[j] = t; from[j] = static_cast<int>(at); }
        }
    }
    if (minutes[n] == inf) return trip;
    trip.found = true;
    trip.minutes = minutes[n];
    trip.stops.push_back(goal);
    for (int i = from[n]; i != -1; i = from[i]) trip.stops.push_back(stops[i]);
    std::reverse(trip.stops.begin(), trip.stops.end());
    for (std::size_t i = 1; i < trip.stops.size(); ++i) {
        const Path leg = plan(grid, trip.stops[i - 1], trip.stops[i], Algorithm::AStar);
        trip.energy_wh += leg.cost * loaded;
        if (i + 1 < trip.stops.size()) trip.charging_minutes += leg.cost * loaded / drone.charge_w * 60.0;
        trip.legs.push_back(leg.cells);
    }
    return trip;
}

std::string to_svg(const Grid& grid, const Trip& trip, const std::vector<Cell>& chargers) {
    const double s = std::max(1.0, 900.0 / std::max(grid.width(), grid.height()));
    std::ostringstream o;
    o << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 " << grid.width() * s << ' ' << grid.height() * s
      << "\" font-family=\"system-ui,sans-serif\"><rect width=\"100%\" height=\"100%\" fill=\"#f3efe6\"/>\n";
    // Merge runs of equal cells so big maps stay small.
    for (int y = 0; y < grid.height(); ++y)
        for (int x = 0; x < grid.width();) {
            const float v = grid.cost({x, y});
            int end = x + 1;
            while (end < grid.width() && grid.cost({end, y}) == v) ++end;
            if (v != 1.0f)
                o << "<rect x=\"" << x * s << "\" y=\"" << y * s << "\" width=\"" << (end - x) * s << "\" height=\"" << s + 0.3 << "\" fill=\""
                  << (v == 0 ? "#2b3a42" : "#cfe3ea") << "\"/>";
            x = end;
        }
    const char* colors[] = {"#d1495b", "#00798c", "#8f5a00", "#6b4fa0"};
    for (std::size_t i = 0; i < trip.legs.size(); ++i) {
        o << "\n<polyline fill=\"none\" stroke-width=\"5\" stroke-linecap=\"round\" stroke-linejoin=\"round\" stroke=\"" << colors[i % 4] << "\" points=\"";
        for (Cell c : trip.legs[i]) o << (c.x + 0.5) * s << ',' << (c.y + 0.5) * s << ' ';
        o << "\"/>";
    }
    const auto mark = [&](Cell c, const char* fill, const char* label) {
        o << "\n<circle cx=\"" << (c.x + 0.5) * s << "\" cy=\"" << (c.y + 0.5) * s << "\" r=\"12\" fill=\"" << fill
          << "\" stroke=\"#fff\" stroke-width=\"3\"/><text x=\"" << (c.x + 0.5) * s << "\" y=\"" << (c.y + 0.5) * s + 5
          << "\" text-anchor=\"middle\" font-size=\"14\" font-weight=\"700\" fill=\"#fff\">" << label << "</text>";
    };
    for (Cell c : chargers) mark(c, "#2f7d4f", "C");
    if (!trip.stops.empty()) { mark(trip.stops.front(), "#1b1b1b", "S"); mark(trip.stops.back(), "#d1495b", "D"); }
    o << "\n</svg>\n";
    return o.str();
}
