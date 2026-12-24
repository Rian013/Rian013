# AisleFlow
At tick five, robots A and B try to occupy the same cell. A two-step detour lets all six robots reach their destinations.

![Independent routes freeze at the first collision while coordinated robots reach all six goals](results/depot.gif)

The left replay freezes at the first conflict. The right replay runs through final parking. Squares indicate goals. Colored lines show planned paths, including overlapping segments. One frame is one synchronous tick.

[Project report](REPORT.md) · [Implementation notes](guide.pdf) · [Planner](planner.py) · [Independent verification](test_planner.py) · [Results CSV](results/scores.csv)

## Run locally

Open **AisleFlow.code-workspace** in VS Code or use a terminal at the project root. The planner and its tests use Python 3.10's standard library.

```sh
python3 -m unittest -v
```

To regenerate all GIFs, JSON traces and scores, install Pillow in an isolated environment. The renderer also uses DejaVuSans-Bold.ttf, available in the Linux fonts-dejavu-core package. The supplied GIFs play offline without installation.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python demo.py
```

## Measured results

| Replay | Robots | Independent lower bound | First conflict | Joint cost | Finish tick | CBS nodes |
|---|---:|---:|---:|---:|---:|---:|
| [Crossing](results/crossing.gif) | 2 | 8 | 2 | 9 | 5 | 2 |
| [Passing bay](results/passing-bay.gif) | 2 | 8 | 2 | 11 | 6 | 11 |
| [Head-on](results/head-on.gif) | 2 | 6 | 2 | 8 | 5 | 7 |
| [Depot](results/depot.gif) | 6 | 52 | 5 | 54 | 12 | 7 |

Cost sums the final arrival times, counting waits before parking. The lower bound ignores collisions and is infeasible in all four examples. In the depot, coordination requires two extra robot-ticks. Finish tick is the latest arrival.

## How it works

1. Space-time A* finds each robot's shortest path, including the option to wait.
2. Conflict-based search (CBS) finds the earliest shared cell or opposite-edge traversal. It branches by forbidding one participant's action in each child.
3. Only that participant replans. The next node is the one with the smallest total path cost. A completed robot stays at its goal.
4. The first conflict-free node popped minimizes summed arrival time under these rules. A 2,000-node cap raises TimeoutError if the search runs out of budget.

The core algorithm implements [Sharon et al., Conflict-based search for optimal multi-agent pathfinding](https://doi.org/10.1016/j.artint.2014.11.006). The worlds, implementation and tests are included here.

## Reproduce a scenario

```python
from cases import CASES, floor
from planner import solve, cost

rows, jobs = CASES["Passing bay"]
paths, expanded = solve(floor(rows), jobs)
print(paths, cost(paths), expanded)
```

Edit cases.py to change the grids. Coordinates are zero-based (column, row) from the upper left. Use dots for open cells and hashes for shelves. Keep starts distinct and goals distinct. The preview palette supports six robots. For custom maps use the planner directly.

## Validation and scope

A separate joint-state Dijkstra solver matched CBS costs across all 900 ordered start and goal assignments for two labeled robots on an open 3 by 2 grid. Additional checks cover all four demonstration plans, invalid endpoints, blocked routes, parked robots, swaps and timeouts. The included workflow runs when this project is installed at a repository root.

This discrete simulation assumes perfect synchronized motion, point robots, unit-time moves and known obstacles. It allows entering a cell as another robot leaves via a different edge. Physical robots would need footprint checks, timing margins, localization and an independent safety system. There is no robot command interface.
