# Robotics portfolio | Rian Fernandes

Two reproducible Python simulations explore different ways a robot can miss its goal. Driftbench measures the effect of stale camera data. AisleFlow finds routes for robots sharing warehouse aisles.

[Download both projects](https://github.com/Rian013/Rian013/archive/refs/heads/robotics-portfolio.zip) · [GitHub profile](https://github.com/Rian013)

## [Driftbench](driftbench) · Visual tracking under camera faults

[![Arm tracking a moving target](driftbench/preview.gif)](driftbench/REPORT.md)

With 160 ms of camera delay, predicting the target's current position reduced mean tracking RMSE from **28.07 to 19.88 mm** across 30 paired trials. The report also shows why waiting for two detections after a blackout helped the worst run but slightly increased average error.

[Read the report](driftbench/REPORT.md) · [23-page PDF](driftbench/guide.pdf) · [Source](driftbench/bench.py) · [Results](driftbench/scores.csv)

## [AisleFlow](aisleflow) · Multi-robot path planning

[![Warehouse routing comparison](aisleflow/results/depot.gif)](aisleflow/REPORT.md)

Six simulated robots reached their goals in **12 ticks**. Independent routes would collide at tick five. A separate solver verified minimum costs on 900 two-robot assignments.

[Read the report](aisleflow/REPORT.md) · [21-page PDF](aisleflow/guide.pdf) · [Source](aisleflow/planner.py) · [Results](aisleflow/results/scores.csv)

## Run the projects

Download and extract this branch. Open driftbench/index.html in a browser for the interactive tracking replay. Open the GIFs in aisleflow/results to inspect the warehouse scenarios.

Run both test suites from the extracted portfolio root with Python 3.10.

```sh
(cd driftbench && python3 -m unittest -v)
(cd aisleflow && python3 -m unittest -v)
```

Each project folder includes its own setup instructions and a standalone workflow template. Both studies use simulation and issue no hardware commands.
