#pragma once
#include <cstddef>
#include <istream>
#include <random>
#include <string>
#include <vector>

struct Cell {
    int x = 0, y = 0;
    bool operator==(const Cell& o) const { return x == o.x && y == o.y; }
};

// 8-connected grid. Each open cell has a flight cost multiplier >= 1 (headwind,
// climb over buildings). Zero marks a no-fly cell.
class Grid {
public:
    Grid(int width, int height) : w_(width), h_(height), cost_(static_cast<std::size_t>(width) * height, 1.0f) {}
    int width() const { return w_; }
    int height() const { return h_; }
    bool inside(Cell c) const { return c.x >= 0 && c.y >= 0 && c.x < w_ && c.y < h_; }
    bool open(Cell c) const { return inside(c) && cost_[index(c)] > 0; }
    float cost(Cell c) const { return cost_[index(c)]; }
    void set(Cell c, float v) { cost_[index(c)] = v; }
    int index(Cell c) const { return c.y * w_ + c.x; }
    Cell cell(int i) const { return {i % w_, i / w_}; }

    static Grid random(int width, int height, double blocked, std::mt19937& rng);
    // Reads the MovingAI .map text format used by public path-planning benchmarks.
    static Grid from_movingai(std::istream& in);

private:
    int w_, h_;
    std::vector<float> cost_;
};

enum class Algorithm { Dijkstra, AStar };

struct Path {
    bool found = false;
    double cost = 0;            // weighted distance, in cells
    double length = 0;          // geometric distance, in cells
    std::size_t expanded = 0;   // nodes taken off the open list
    std::vector<Cell> cells;
};

Path plan(const Grid& grid, Cell start, Cell goal, Algorithm algorithm);

struct Drone {
    double battery_wh = 400;
    double reserve = 0.20;          // share of the battery that must be left on landing
    double wh_per_km = 9.0;         // empty
    double wh_per_km_per_kg = 4.0;  // added by each kg of payload
    double max_payload_kg = 5.0;
    double speed_kmh = 50.0;
    double cell_m = 50.0;
    double charge_w = 600.0;        // how fast a charging pad refills the battery
};

struct Delivery {
    Cell to;
    double payload_kg = 0;
    double deadline_min = 0;
};

enum class Outcome { Delivered, TooHeavy, NoRoute, Battery, Late };
const char* name(Outcome o);

struct Mission {
    Outcome outcome = Outcome::NoRoute;
    double minutes = 0;     // depot to drop-off
    double energy_wh = 0;   // round trip: loaded out, empty back
    Path out;
    std::size_t expanded = 0;
};

Mission fly(const Grid& grid, const Drone& drone, Cell depot, const Delivery& d, Algorithm algorithm);

// Getting there with stops to recharge. Each stop charges to full.
struct Trip {
    bool found = false;
    std::vector<Cell> stops;             // start, chargers used, destination
    std::vector<std::vector<Cell>> legs; // one path per hop
    double minutes = 0;                  // flying plus charging
    double charging_minutes = 0;
    double energy_wh = 0;                // for the flight out
};

// The fastest way to carry the payload to `goal` such that every hop fits the
// battery and the empty drone can still reach a charger or the depot afterwards.
Trip plan_with_charging(const Grid& grid, const Drone& drone, Cell depot, Cell goal, double payload_kg,
                        const std::vector<Cell>& chargers);

// Weighted distance from one cell to every other; infinity where unreachable.
std::vector<double> distances(const Grid& grid, Cell from);

std::string to_svg(const Grid& grid, const Trip& trip, const std::vector<Cell>& chargers);
