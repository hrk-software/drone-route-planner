# Drone route planner

**Find the fastest delivery flight a drone can actually finish.** Most planners find the shortest path and stop there. This one also makes sure the battery can carry the load, adds charging stops when it can't, and never strands the drone after the drop-off.

![A delivery that needs one charging stop](docs/town.svg)

*S is the start, C is a charging pad, D is the delivery. Dark areas are no-fly zones. Without a charger, this flight isn't possible.*

## Quick start

Needs a C++17 compiler and make. No other dependencies.

```
git clone https://github.com/hrk-software/drone-route-planner
cd drone-route-planner
make
./route plan maps/town.map --from 4,72 --to 114,6 --kg 3 --battery 200 \
    --charger 58,34 --charger 62,60 --charger 110,60 --svg route.svg
```

```
16.4 minutes, 7.8 of them charging. 151 Wh used.
  start   4,72
  charge  58,34
  deliver 114,6
```

Your own map is a text file: `.` is open and `@` or `T` is a no-fly cell. See `maps/town.map`. Run `./route` for every option.

## Tested against published answers

The [MovingAI benchmarks](https://movingai.com/benchmarks/) list the best route length for thousands of problems. Both planners matched **all 8,170** problems on two maps:

| Map | Problems | Wrong | Nodes A* skipped, compared with Dijkstra |
| --- | ---: | ---: | ---: |
| arena | 160 | 0 | 94.0% |
| maze512-32-9 | 8,010 | 0 | 12.4% |

A maze is hard for A*, because the straight-line guess often points at a wall. On 1,000 random open-air deliveries (`./bench`), A* skipped 78.1% of the nodes.

To check it yourself, download a map and its scenario file, then run `./route verify arena.map arena.map.scen`.

`make test` runs 720 more checks with memory and undefined-behavior checking on. One group compares the charging planner with trying every possible order of chargers on 150 random maps.

## How it works

1. **Map to graph.** Each open cell connects to its 8 neighbors. Diagonal moves can't cut the corner of a no-fly zone.
2. **Distances.** One Dijkstra search from the start and from each charger gives the cost of every possible hop.
3. **Stops.** A second search over just those stops finds the fastest order. A hop is allowed only if the loaded drone can fly it and keep a 20% reserve. The last hop must also leave enough to reach a charger or home with an empty hold.
4. **Path.** A* draws each chosen hop.

Splitting it this way keeps it fast: the big map is searched once per charger, and the choice of stops is made on a tiny graph.

## Use it in your code

Add `src/planner.hpp` and `src/planner.cpp` to your project.

```cpp
Trip trip = plan_with_charging(grid, drone, depot, goal, payload_kg, chargers);
if (trip.found) std::cout << trip.minutes << " minutes\n";
```

## Limits

- The drone's figures are round examples. Replace them with measured ones.
- It is flat: no altitude, climb energy or changing wind.
- Every stop charges to full, so a partial charge might sometimes be faster.
- This is a planning tool, not flight software. It does not know real airspace rules.

MIT licensed.
