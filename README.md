*This project has been created as part of the 42 curriculum by <login>.*

# Fly-in

## Description

Fly-in routes a fleet of drones from a **start hub** to an **end hub**
through a network of zones, in as **few simulation turns** as possible, while
respecting every movement and capacity rule:

- zone types: `normal` (1 turn), `priority` (1 turn, preferred),
  `restricted` (2 turns, the drone waits on the connection in between),
  `blocked` (never entered);
- zone capacity `max_drones` (default 1, unlimited on the start/end hubs);
- connection capacity `max_link_capacity` (default 1);
- simultaneous moves: space freed by a drone leaving is usable by another
  drone in the same turn.

The program parses a map file, plans every drone, certifies the plan with an
independent rule checker and prints one line per turn
(`D<ID>-<zone>` or `D<ID>-<connection>` for drones flying toward a restricted
zone), optionally with a colored, turn-by-turn view of the network.

All 10 maps shipped with the subject, the challenger included, are solved
at their **exact optimum**:

| map | drones | optimum | Fly-in |
|---|---:|---:|---:|
| easy/01_linear_path | 2 | 4 | **4** |
| easy/02_simple_fork | 4 | 4 | **4** |
| easy/03_basic_capacity | 4 | 4 | **4** |
| medium/01_dead_end_trap | 5 | 8 | **8** |
| medium/02_circular_loop | 6 | 10 | **10** |
| medium/03_priority_puzzle | 5 | 6 | **6** |
| hard/01_maze_nightmare | 8 | 13 | **13** |
| hard/02_capacity_hell | 12 | 16 | **16** |
| hard/03_ultimate_challenge | 15 | 26 | **26** |
| challenger/01_the_impossible_dream | 25 | 43 | **43** (reference record: 45) |

## Instructions

Requirements: Python 3.10+. The program itself uses only the standard
library; `flake8`, `mypy` and `pytest` are development tools.

```bash
make install                 # pip install -r requirements.txt
make run MAP=maps/medium/02_circular_loop.txt
make visual MAP=maps/hard/02_capacity_hell.txt   # animated colored view
make debug MAP=maps/easy/01_linear_path.txt      # run under pdb
make test                    # pytest suite (131 tests)
make bench                   # compare every subject map to its optimum
make lint                    # flake8 + mypy (mandatory flags)
make lint-strict             # flake8 + mypy --strict
make clean                   # remove caches
```

Direct use:

```text
python3 fly_in.py <map> [-v|--visual] [-d|--delay SECONDS]
                        [--color auto|always|never] [-s|--stats]
```

- default: the mandatory output, colored when printed to a terminal (escape
  codes are only decoration: stripped, the text is exactly the required
  format);
- `--visual`: legend, then after every turn the movement line, a map of the
  network with occupancy, the drones in flight and a delivery progress bar;
- `--stats`: turn count and per-strategy results on stderr.

Errors are reported cleanly with exit status 1, e.g.
`Parse error: line 3: invalid zone type 'lava' (expected normal, blocked,
restricted or priority)` or `Unsolvable map: no path connects 's' to 'e'`.

## Example

Input (`maps/easy/02_simple_fork.txt`):

```text
nb_drones: 4

start_hub: start 0 0 [color=green]
hub: junction 1 0 [color=yellow max_drones=2]
hub: path_a 2 1 [color=blue]
hub: path_b 2 -1 [color=blue]
end_hub: goal 3 0 [color=red]

connection: start-junction [max_link_capacity=2]
connection: junction-path_a
connection: junction-path_b
connection: path_a-goal
connection: path_b-goal
```

Output (`python3 fly_in.py maps/easy/02_simple_fork.txt`):

```text
D1-junction D2-junction
D1-path_a D2-path_b D3-junction D4-junction
D1-goal D2-goal D3-path_a D4-path_b
D3-goal D4-goal
```

With a restricted zone (`roof1` costs 2 turns), the drone first appears on
the connection and must land on the next turn:

```text
D1-corridorA D2-hub-roof1
D1-tunnelB D2-roof1 D3-corridorA D4-hub-roof1
D1-goal D2-roof2 D3-tunnelB D4-roof1 D5-corridorA
D2-goal D3-goal D4-roof2 D5-tunnelB
D4-goal D5-goal
```

## Algorithm and implementation strategy

### Rule model

A drone's position is observed at the end of every turn. During turn `t`:

- **zone capacity** is checked on the end-of-turn state, so a drone leaving
  a zone frees its place for a drone entering during the same turn;
- **link capacity** counts the drones that *start* crossing a connection
  during the turn. A drone heading for a restricted zone starts crossing at
  `t`, is reported as `D<ID>-<connection>`, and lands at `t + 1`; landing frees
  the link, so a queued drone may start crossing at `t + 1`, exactly like the
  queueing example of the subject. The landing place in the restricted zone
  is booked in advance, so a drone never has to wait on a connection;
- the start and end hubs have no capacity limit; delivered drones disappear.

### 1. Static distances: reverse Dijkstra

`DistanceMap` runs Dijkstra from the end hub over reversed edges, where
entering a zone costs 2 turns if restricted, 1 otherwise, and blocked zones
are excluded. This gives every zone's exact travel time to the goal. It is
the admissible, consistent heuristic of the A* search below and the
reachability test (a disconnected map is reported immediately, so the
program never loops).

### 2. Space-time A* with a reservation table (cooperative A*)

Drones are planned one after another in a **time-expanded graph** whose
states are `(zone, turn)`. From a state a drone can

- **wait** (only if the zone still has room next turn; free in the start hub),
- **move** to a normal/priority neighbour, arriving next turn,
- **start a 2-turn flight** to a restricted neighbour, arriving at `turn + 2`,

each transition being checked against a `ReservationTable` that stores, for
every `(zone, turn)` and `(connection, turn)`, how many drones planned so far
use it. The search minimises the **arrival turn** first and breaks ties
with a secondary penalty: entering non-priority zones costs a little, so
priority zones are preferred, and waiting outside the start hub costs a
little, since parked drones block others. The chosen plan is then reserved
for the next drones.

The estimate is time-aware: besides the static distance, `ArrivalSlots`
knows the turns on which the end hub can still accept one more drone (a
link into it with a free slot and room in its neighbour zone). When the
exit is saturated by earlier drones, early departures get an honest
estimate instead of an optimistic one and are pruned. It never
over-estimates, so every plan is still an earliest-arrival plan, and it
keeps large fleets near-linear (1,000 drones on `ultimate_challenge`: 34 s
without it, about 2 s with it).

This one mechanism covers everything the subject asks
for: distribution over multiple paths (a later drone takes another branch
when the best one is booked), strategic waiting (waiting is a normal
transition), conflict and deadlock avoidance (a plan only uses free
capacity, and a drone can always wait in the unlimited start hub until the
network clears, so a plan always exists when the map is connected).

### 3. Several tie-breaking strategies

Different maps need different behaviour, so the fleet is planned with
several strategies (late departure, minimal waiting, strong priority
preference, plain, each also with reversed neighbour order), and the best
schedule is kept. Ranking: fewest turns, then earliest total arrival, then
fewest moves.

### 4. Large Neighbourhood Search repair

Planning one drone at a time is greedy: an early drone can take a zone that
a later drone needed more. Random testing against an exact solver found
such a map (`tests/fixtures/valid/greedy_trap.txt`: greedy 7–8 turns,
optimum 6). The `NeighborhoodImprover` repeatedly removes 2–8 plans (always
including the drones arriving last, since they set the turn count), keeps
the other reservations, and replans the removed drones in random order with
randomised tie-breaking. A result that is not worse is accepted. The search
is seeded, so results are reproducible.

### 5. Proven lower bound: early stop

`FleetScheduler.lower_bound()` combines three arguments: one drone needs at
least `d` turns; drones leave the start hub at a bounded rate (sum over
neighbours of `min(link, zone capacity)`) and the last one still needs
`d - 1` turns; drones enter the end hub at a bounded rate. As soon as a
schedule reaches the bound it is **provably optimal** and the search stops.
On 9 of the 10 subject maps the first strategy already meets the bound. The
search has a soft time budget of 1.5 s.

### 6. Independent validation

`Simulation` knows nothing about the planner. It re-reads the textual output
and enforces every rule (adjacency, blocked/restricted entry, mandatory
landing, zone and link capacities, delivery). Every schedule is replayed
through it before printing.

### Complexity

With `V` zones, `E` connections, `D` drones and makespan `T`:

- reverse Dijkstra: `O((V + E) log V)`, computed **once** and cached;
- one space-time A*: at most `V·T` states and `(V + E)·T` transitions, so
  `O((V + E)·T·log(V·T))`; reservation lookups are `O(1)` dictionary
  accesses;
- one strategy: `D` searches; memory `O((V + E)·T)` for the reservation
  table plus `O(V·T)` per search, freed after each drone;
- paths are never recomputed from scratch per turn. Each drone is planned
  once per strategy or LNS iteration, and the movement lines are then just
  read off the plans.

300 drones (`tests/fixtures/valid/many_drones.txt`) are scheduled in about
0.3 s, at the proven optimum of 78 turns. 2,000 drones on the challenger map
take under 3 s (2,018 turns, proven optimal).

### Object-oriented design

| module | role |
|---|---|
| `flyin/models.py` | `ZoneType`, `Zone`, `Connection`, `Network` (graph) |
| `flyin/parser.py` | `MapParser` (strict, line-numbered errors) |
| `flyin/pathfinding.py` | `DistanceMap`, `ArrivalSlots`, `SpaceTimePlanner`, `FlightPlan`, `Move`, `PlannerConfig` |
| `flyin/reservations.py` | `ReservationTable` |
| `flyin/scheduler.py` | `FleetScheduler` (strategies, bound), `Schedule` |
| `flyin/improver.py` | `NeighborhoodImprover` (LNS) |
| `flyin/simulation.py` | `Simulation` (rule checker, snapshots) |
| `flyin/renderer.py` | `ColorPalette`, `TerminalRenderer` |
| `flyin/app.py` | `FlyInApp` (CLI) |
| `benchmark.py` | `Benchmark` against the subject optimums |

No graph library is used: graph, Dijkstra, A* and reservation logic are
implemented from scratch.

## Visual representation

- **Colored movement lines**: each destination is printed in the color the
  map gives its zone; flights toward restricted zones are shown in
  *italics*; deliveries in bold. Known names (red, gold, maroon, crimson,
  darkred…) use hand-picked true colors, `rainbow` is drawn letter by
  letter, and any other single word gets a stable color derived from its
  name, so every map color produces feedback.
- **`--visual` mode** prints a legend (type, capacity, color of every zone),
  then for each turn the movement line, and a **map drawn at the zones'
  coordinates**. Each zone shows its occupancy `count/capacity` (`·` empty,
  `◦` empty restricted, `+` empty priority, `XX` blocked, `S:n` drones
  waiting at the start, `E:n` delivered), its abbreviated name, the drones
  currently in flight on connections, and a delivery progress bar.
  `--delay` animates it.

It shows at a glance where the bottlenecks fill up, why drones wait, how
the fleet splits over parallel branches, and the 2-turn crossings of
restricted zones.

## Testing

`make test` runs 131 pytest tests:

- **parser**: the subject example and 40+ malformed inputs, each checked for
  the exact line number and cause;
- **rule checker**: accepts valid schedules (including the subject queueing
  example) and rejects every kind of violation;
- **scheduler**: each subject map is validated and checked to be within 25%
  of the optimum and at the exact optimum; also custom edge cases (blocked
  detour, restricted end hub, priority preference, link capacity, 300
  drones, disconnected maps);
- **optimality against brute force**: `tests/exact_solver.py` runs an
  exhaustive BFS over joint fleet states on random small maps. The planner
  must never beat it (which would mean a rule was broken), must stay within
  25%, and must hit the optimum on 98% of the maps; it currently hits it on
  all of them. Over 1,800 random maps were checked during development, all
  optimal;
- **CLI**: output format, color stripping, visual mode, error messages.

## Resources

- P. E. Hart, N. J. Nilsson, B. Raphael, *A Formal Basis for the Heuristic
  Determination of Minimum Cost Paths* (1968): A* search.
- E. W. Dijkstra, *A note on two problems in connexion with graphs* (1959).
- D. Silver, *Cooperative Pathfinding* (AIIDE 2005): space-time A* with a
  reservation table.
- J. Li et al., *Anytime Multi-Agent Path Finding via Large Neighborhood
  Search* (IJCAI 2021): the LNS repair idea.
- L. R. Ford, D. R. Fulkerson, *Flows in Networks* (1962): flows over time
  and the throughput arguments behind the lower bound.
- Python documentation: `heapq`, `dataclasses`, `enum`, `argparse`, `typing`;
  mypy and flake8 documentation.

### Use of AI

An AI assistant (Claude) was used to analyse the subject, design the
architecture, write the code, tests and this README, and run the
benchmarks and random stress tests. Every rule interpretation (end-of-turn
capacity, link capacity counted on departure, restricted crossings) was
checked against the subject's examples, and the results are certified by
the independent rule checker and the exhaustive solver.
