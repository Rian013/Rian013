# AisleFlow | What does coordination cost?

**Six robots reached their goals in 12 ticks without sharing cells or swapping through each other.** Their final arrival times summed to 54 robot-ticks. The independent routes would cost 52, but two robots would collide at tick 5.

![Side by side depot replay](results/depot.gif)

## Model and objective

Each labeled robot moves one cell horizontally or vertically per tick, or waits. Robots stay parked after arrival. A move into a vacated cell is legal unless the two robots traverse the same edge in opposite directions. The planner minimizes the sum of final arrival times. The last arrival time, or makespan, is recorded separately.

Space-time A* first solves each robot's route alone. Those costs give a lower bound. Conflict-based search identifies the earliest conflict and creates two alternatives, each forbidding one participant's conflicting action. Only the affected route is recomputed. The queue explores the smallest total cost first.

Every valid solution must avoid at least one of the two actions. Therefore the two branches cover the feasible alternatives. Once the cheapest queued node has no conflict, its lower bound is attained. If the search reaches its expansion cap first, the answer is unknown.

## Measurements

| Scenario | Robots | Independent bound | Joint cost | Extra robot-ticks | Makespan | Expanded nodes |
|---|---:|---:|---:|---:|---:|---:|
| Crossing | 2 | 8 | 9 | 1 | 5 | 2 |
| Passing bay | 2 | 8 | 11 | 3 | 6 | 11 |
| Head-on | 2 | 6 | 8 | 2 | 5 | 7 |
| Depot | 6 | 52 | 54 | 2 | 12 | 7 |

The passing bay required more search nodes than the six-robot depot. In this example the bottleneck matters more than fleet size. Four hand-built scenarios are too few to infer general scaling behavior.

## Trace one decision

In the [passing bay replay](results/passing-bay.gif), both robots initially want the middle at tick two. A waits while B enters the middle. At tick three B steps into the bay as A moves into the vacated cell. A parks at tick five and B at tick six. Their sum is 11. A's last parked tick adds no cost.

## Verification

An independent joint-state Dijkstra solver tracks two positions and two parking decisions. It charges one per active robot per tick. On an open 3 by 2 grid there are 30 ordered distinct starts and 30 ordered distinct goals. **All 900 assignments matched the reference cost.** Separate checks validate endpoints, legal steps, obstacles, vertex conflicts and opposite-edge traversals in the four demonstrations.

Run the [local tests](README.md#run-locally) inside the aisleflow folder. Inspect [the CSV](results/scores.csv) and [depot waypoints](results/depot.json) to check individual timings. Node counts depend on tie breaking.

## Scope

This discrete model assumes synchronous motion and point robots. Deploying a fleet would require footprint clearance, timing margins and recovery from missed reservations. The next experiment would inject delays and count reservation violations before and after replanning.

[21-page implementation guide](guide.pdf) · [Planner](planner.py) · [Verification code](test_planner.py)
