*This project has been created as part of the 42 curriculum by <login1>[, <login2>[, <login3>]].*

# Fly-in

## Description

Fly-in routes a fleet of drones from a start zone to an end zone through a
network of connected zones, in as few simulation turns as possible.

Rules handled: zone types (`normal`, `priority` = 1 turn but preferred,
`restricted` = 2 turns, `blocked` = forbidden), zone capacity
(`max_drones`), link capacity (`max_link_capacity`), unlimited capacity on
the start and end zones, and the "must not wait on a link" rule for
restricted zones.

Files (all at the repository root, fully object-oriented, no graph library):

| File | Role |
|------|------|
| `models.py` | `ZoneType`, `Zone`, `Connection`, `Network` |
| `map_parser.py` | `MapParser` / `ParseError` (message with line and cause) |
| `planner.py` | `RoutePlanner`, `TimeExpandedSearch`, `ReservationTable` |
| `simulation.py` | `Simulation`: replays plans turn by turn and re-validates every rule |
| `display.py` | `TerminalRenderer`: ANSI colours, state view, summary |
| `main.py` | `FlyInApp` command line |
| `maps/` | Sample maps (valid and invalid) |
| `tests/` | `unittest` tests |

## Instructions

Requires Python 3.10+.

```
make install        # flake8 + mypy
make run            # runs maps/example.txt  (or: make run MAP=maps/hard_capacity.txt)
make debug          # same, under pdb
make test           # unit tests
make lint           # flake8 + mypy (mandatory flags)
make lint-strict    # flake8 + mypy --strict
make clean
```

Direct use: `python3 main.py <map_file> [--color auto|always|never]
[--verbose] [--delay SECONDS] [--attempts N] [--seed N] [--time-limit S]`

## Algorithm

**Time-expanded search with reservations.** A state is `(zone, turn)`.

1. Drones are planned one after another. For each drone a Dijkstra search
   over `(zone, turn)` finds the earliest arrival. Actions are: wait,
   or move to a neighbour (cost 1, or 2 for a restricted zone).
2. Each planned drone reserves the zone slots and link slots it uses in a
   `ReservationTable`. The next drone can only use what is still free, so
   capacities are respected by construction, and drones spread
   automatically over several routes. Waiting happens exactly when
   no free slot exists. Because every plan is a path in time, deadlocks
   cannot occur.
3. Ties between equal arrival turns are broken by a penalty that prefers
   `priority` zones and avoids idling outside the start.
4. **Improvement:** rip-up-and-reroute (each drone is re-planned against all
   the others, kept only if strictly earlier), then several randomised
   attempts (shuffled neighbour order, seeded, reproducible). The best
   attempt (fewest total turns, then smallest sum of arrivals) wins.
5. The `Simulation` engine does not trust the planner: it replays each turn
   and checks adjacency, blocked zones, costs, in-flight rules, zone and
   link capacities before accepting the result.

Complexity: one drone search explores at most `Z * T` states (`Z` zones,
`T` horizon of order `Z + drones`), each with degree `d` transitions. The
whole plan is `O(N * Z * T * d * log)` for `N` drones. For more than 200
drones only a single pass is done to stay fast.

## Visual representation

Coloured terminal output (`--color`, automatic on a TTY): zone names use
the colour declared in the map (`color=...`), each drone has its own colour,
in-flight drones show the link (`D3-hub-roof1`). `--verbose` adds a legend
(type, capacity, coordinates) and, after each turn line, a state view:
where every drone is, a progress counter `n/N delivered`, and drones on
links shown as `~a-b~`. `--delay` animates the turns. The summary (turns,
average turns per drone, moves per turn, total path cost) goes to stderr
so stdout stays in the exact required format.

## Example

Input (`maps/easy_fork.txt`, 4 drones): output (one line per turn):

```
D1-junction D2-junction
D1-path_a D2-path_b D3-junction D4-junction
D1-goal D2-goal D3-path_a D4-path_b
D3-goal D4-goal
```

Results on the provided sample maps: linear 4 turns, fork 4, medium priority
7, dead end 8, capacity 9 (targets: 6, 8, 12, 12, 35).

## Resources

- Silver, D. "Cooperative Pathfinding" (windowed hierarchical A*, reservation tables)
- Python docs: `heapq`, `dataclasses`, `typing`, `unittest`
- flake8 and mypy documentation
- Wikipedia: Dijkstra's algorithm; Multi-agent pathfinding

**Use of AI:** AI was used to help design the architecture, draft the
parser, planner and tests, and generate sample maps. All code was reviewed,
tested (`make test`, `make lint`) and must be understood and explained by
the authors before peer review.
