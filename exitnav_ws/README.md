# ExitNav · Multi-exit navigation with predictive A*

**The nearest exit is 15 steps away. A moving obstacle will cross the direct route at step five. Which way should the robot go?**

![The robot diverts left and passes behind an approaching disk on a public occupancy grid](src/exitnav/results/replay.gif)

[IEEE-style project paper](src/exitnav/report/ExitNav.pdf) · [Planner](src/exitnav/exitnav/core.py) · [ROS 2 nodes](src/exitnav/exitnav/node.py) · [360 trial records](src/exitnav/results/trials.csv) · [Tests](src/exitnav/test)

In the replay, the robot starts at (16,16). It sees a disk crossing from the left. At four seconds the planner diverts one cell west, passes behind the disk, and reaches the south exit in 17 seconds. The orange rings are predicted positions, the blue line is the current plan, and the mint line is the executed path. The animation comes from the deterministic headless simulator.

## What was measured

| Planner | Arrivals / 120 | Contacts | Mean arrival on 110 shared successes |
|---|---:|---:|---:|
| Static multi-goal A* | 110 | 10 | 15.69 s |
| A* with the latest obstacle position held fixed | 112 | 8 | 16.00 s |
| A* with six seconds of motion prediction | 120 | 0 | 15.91 s |

The sweep combines three starts, two speeds and twenty starting phases on one map. All 120 scenarios are repeated for each policy. No runs timed out. The predictive policy changed its selected exit in four runs. Its smallest measured center separation was 0.8944 m. Contact occurs below 0.60 m.

**Validation status** — ROS 2 Humble built the package and discovered both executables. Eight colcon tests passed, including ROS message callbacks with mocked publishers. Static route lengths matched an independent breadth-first search from every one of the 922 free cells. Gazebo Classic and its plugins were unavailable on the build host, and DDS sockets were restricted. The world, launch file and motion adapter are supplied for integration testing. All navigation measurements above come from headless simulation.

## How it chooses an exit

1. **Sense.** A 360-beam, 10 m LiDAR model returns the nearest wall or disk along each ray. Map subtraction rejects known walls, including grazing corner hits. The detector estimates one disk center from the nearest remaining return and its known 0.30 m radius.
2. **Predict.** Successive positions give a velocity estimate capped at 1 m/s per axis. A missed detection clears the forecast. The planner receives no ground-truth actor pose.
3. **Search.** A* uses the minimum Manhattan distance to any open exit. A move or wait takes one tick. Each edge is checked for continuous closest approach against the predicted obstacle segment. Candidates closer than 0.75 m are rejected.
4. **Replan.** Execute the first action and repeat. After six forecast ticks, future occupancy is unknown and only fixed terrain constrains the remaining plan. The returned path minimizes arrival time under this model. Unexpected future motion can change the actual best route.

| Exit ID | Direction | Cell | Static steps from (16,16) when only this exit is open |
|---|---|---|---:|
| 0 | South | (16,31) | 15 |
| 1 | North | (16,0) | 16 |
| 2 | East | (31,15) | 18 |
| 3 | West | (0,17) | 17 |

## Reproduce without ROS or Gazebo

Use Python 3.10 and run from the ExitNav workspace root. Rendering expects the DejaVu Sans Bold system font. The planner itself uses the standard library.

```bash
cd src/exitnav
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
export PYTHONPATH="$PWD:$PYTHONPATH"
python3 -m unittest test.test_planner -v
python3 -m exitnav.sim
python3 tools/replay.py
python3 report/paper.py
```

The simulator writes CSV and JSON files to results/. The paper source is a fixed report for the supplied experiment. Update its narrative and charts before using different data.

## Build and test ROS 2

Use a separate shell with ROS 2 Humble and colcon. From the workspace root containing src/ run

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select exitnav
source install/setup.bash
colcon test --packages-select exitnav
colcon test-result --verbose
ros2 pkg executables exitnav
```

## Gazebo Classic integration

The supplied world targets the ROS 2 gazebo_ros plugins for **Gazebo Classic 11**. It uses a planar base, simulated ray sensor and a separately controlled crossing disk. It has no external model downloads. A Gazebo Sim / ros_gz installation uses a different plugin interface.

On an Ubuntu 22.04 ROS 2 Humble installation with the Classic packages available, install the dependencies and start the simulator in the sourced workspace.

```bash
sudo apt install ros-humble-gazebo-ros-pkgs
ros2 launch exitnav exitnav.launch.py
```

In a second sourced terminal inspect the scan, robot pose and the selected path. Close the south exit with a complete list of closed IDs. Send an empty array to reopen all four.

```bash
ros2 topic hz /scan
# Stop the rate display with Ctrl+C before the remaining checks.
ros2 topic echo --once /robot/odom
ros2 topic echo --once /exitnav/plan
ros2 topic pub --once /exitnav/closed std_msgs/msg/Int32MultiArray "{data: [0]}"
ros2 topic pub --once /exitnav/closed std_msgs/msg/Int32MultiArray "{data: []}"
```

The controller publishes /robot/cmd_vel at 20 Hz and stops on stale inputs or when all exits close. It finishes the active cell step before selecting a new path unless stopped. Only the crossing driver subscribes to /actor/odom. In RViz use world as the fixed frame and display /exitnav/plan. Grid row y corresponds to Gazebo world coordinate -y.

To rebuild the world from the map, run `PYTHONPATH=. python3 tools/world.py` from src/exitnav before rebuilding with colcon.

## Limits and sources

The simulator assumes perfect localization, one known-radius disk and synchronized cell motion. Changes of direction, occlusion and delayed actuation can invalidate the forecast. The implementation is a simulation prototype. Keep its velocity topics disconnected from real robots.

- [Moving AI Lab benchmark](https://movingai.com/benchmarks/mapf/) and [specific map mirror](https://github.com/Kei18/pibt2/blob/faab5b916649549f1cd563df8dbf6e4f6382f631/map/random-32-32-10.map). The exits, physical scale, obstacle and starts are project fixtures. [Map provenance](src/exitnav/maps/SOURCE.md).
- [Hart, Nilsson and Raphael, 1968](https://doi.org/10.1109/TSSC.1968.300136) for A*.
- [Gazebo ROS planar motion](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_planar_move.cpp) and [ray sensor](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_ray_sensor.cpp) plugin interfaces.
